#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
call_manager_node

호출벨 이벤트(/bell_event)를 FIFO 큐로 관리하며, 한 번에 한 곳씩 navi.py 에
목적지(/goal_node)를 디스패치한다. 시퀀스 중간 스텝은 도착 후 HMI "완료"
버튼(/call_complete)을 받아야 다음 스텝으로 간다. 시퀀스 마지막 스텝은 도착과
동시에 완료로 처리하고, 자동 출발 모드면 대기 큐의 다음 미션을 시작한다. 직접
선택 모드면 그 자리에서 HMI 미션 탭의 출발 선택(/call_dispatch)을 기다린다. 큐가
비면 그 자리에서 대기한다.
자동 home 복귀는 하지 않는다. 복귀가 필요하면 시퀀스 끝에 T1/T2 등을 넣는다.

상위 미션(/bus_mission, MQTT hero/robot/<amrId>/bus):
  상위 시스템이 콜이 없을 때 주기적으로 시퀀스 번호를 보낸다. 번호는 HMI 시퀀스 탭이
  local_graph.json 의 "sequence_numbers"({스테이션: 번호})로 저장한다.
  - 같은 시퀀스를 돌지만 모든 스텝을 도착 즉시 완료한다(작업완료 버튼 없음).
  - 콜 미션이 진행·대기 중이면 버린다. 콜이 끝난 뒤(마지막 home 스텝 도착 후) 받은
    번호부터 다시 수행한다.
  - 상위 미션 중 받은 다른 번호는 한 건만 대기시키고 새 번호로 덮어쓴다.
  - 상위 미션 중 호출벨이 눌리면 이동을 취소하고 콜 미션을 시작한다. 취소된 상위
    미션은 되살리지 않는다. 이때 /call_status 에 event.type=canceled,
    callId=상위 미션 번호(문자열, 예: "7") 를 한 번 보낸 뒤 호출벨 requested 를 보낸다.
  - 그 외에는 콜이 아니므로 /call_status 의 calls·event 에는 넣지 않는다.

구독:
  /bell_event        (std_msgs/String)  "call:<station>" / "clear:<station>"
  /navigation_state  (std_msgs/String)  idle|navigating|arrived|failed|canceled|estoped
  /call_complete     (std_msgs/String)  HMI 완료 버튼 (빈 문자열=현재 서빙 완료)
  /call_cancel       (std_msgs/String)  대기 호출 취소 (스테이션 이름, "all"=전체)
  /call_dispatch     (std_msgs/String)  대기 미션 출발 (스테이션 이름, 빈 문자열=맨 앞)
  /call_auto_dispatch (std_msgs/Bool)   True=미션 끝나면 다음 미션 자동 출발,
                                        False=대기 미션은 HMI 에서 골라 출발
  /bus_mission       (std_msgs/Int32)   상위 미션 시퀀스 번호
  /emergency_stop, /io/estop_engaged, /localization_ready,
  /navigation_resume_pending (std_msgs/Bool, latched), /drive_mode (std_msgs/String, latched)
                                        상위 미션을 받아도 되는 상태인지 판단

발행:
  /goal_node         (std_msgs/String)  navi.py 로 목적지 이름
  /navigation_cancel (std_msgs/Empty)   현재 이동 취소
  /call_queue        (std_msgs/String)  현재 상태/서빙/대기열 (JSON, HMI 표시용)
  /call_status       (std_msgs/String, latched) 바뀔 때마다. amr_mqtt_bridge 가
                     hero/robot/<amrId>/call 로 전달한다.
    {"event": {"type", "callId", "station"} | null,
     "calls": [{"order", "callId", "station", "steps", "stepIndex"}]}
    calls : 처리 중인 미션(order 0) + 대기열 순서. station = steps[0],
            stepIndex 는 출발 전이면 null.
    event : 항상 calls[0] 의 마지막 변화(requested|started|arrived|stepDone|held).
            completed/canceled 는 끝난 호출이라 calls 에 없고, 바로 뒤에 새 calls[0]
            의 requested 또는 null 을 한 번 더 발행한다.
"""
# 좁은 구역 설정은 HMI 목적지 편집에서 노드를 ON(진입)/OFF(해제)로 지정하고
# 정지거리·해제거리·전방각도를 입력한다. 실제 전환/유지는 navi.py 가 담당한다.
#
import json
import os
import re
import time
from datetime import datetime, timedelta, timezone

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, Empty, Int32, String

try:
    from ament_index_python.packages import get_package_share_directory
except Exception:  # pragma: no cover - ament 미존재 환경 방어
    get_package_share_directory = None

ST_IDLE = "idle"
ST_NAVIGATING = "navigating"
ST_SERVING = "serving"
ST_RETURNING = "returning"

SLOW_GOAL_PREFIX = "slow@"
# navi.py 는 로봇 작업 중이거나 취소 직후에 받은 goal 을 상태 발행 없이 버린다.
# 이 시간 안에 응답이 없으면 같은 goal 을 다시 보낸다.
GOAL_ACK_TIMEOUT_SEC = 5.0
# 이동 실패 뒤 재시도 간격. 바로 다시 보내면 위치가 튄 순간에 재시도를 다 써 버린다.
NAV_RETRY_DELAY_SEC = 1.0

SRC_CALL = "call"
SRC_BUS = "bus"
# navi 는 취소 후 0.5초(CANCEL_GOAL_GUARD_SEC) 안에 온 goal 을 버리고 canceled 를 낸다.
# 취소가 처리됐다는 idle 을 받고 이만큼 더 기다린 뒤 콜 미션을 보내야 콜이 사라지지 않는다.
PREEMPT_SETTLE_SEC = 0.8
PREEMPT_RETRY_SEC = 3.0

KST = timezone(timedelta(hours=9))
TERMINAL_EVENTS = ("completed", "canceled")


def _robot_number() -> str:
    """HERO_ROBOT_ID > 호기 이름(HERO_ROBOT_NAME 또는 ~/.hero/robot_name, 예: AMR#2)의 숫자 > 1"""
    if os.environ.get("HERO_ROBOT_ID", "").strip().isdigit():
        return str(int(os.environ["HERO_ROBOT_ID"]))
    name = os.environ.get("HERO_ROBOT_NAME", "")
    if not name:
        try:
            with open(os.path.expanduser("~/.hero/robot_name"), encoding="utf-8") as f:
                name = f.read()
        except OSError:
            name = ""
    digits = re.findall(r"\d+", name)
    return str(int(digits[0])) if digits else "1"


def _latched_qos() -> QoSProfile:
    return QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                      durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def _dispatch_settings_path() -> str:
    env = os.environ.get("HERO_CALL_DISPATCH")
    if env:
        return env
    return os.path.join(os.path.expanduser("~"), ".hero", "call_dispatch.json")


class CallManagerNode(Node):
    def __init__(self):
        super().__init__("call_manager")

        # idle_return / return_home_when_idle / start_at_home 은 예전 자동복귀용.
        # 선언만 남겨 기존 launch 인자가 오류 나지 않게 하고, 동작에는 쓰지 않는다.
        self.declare_parameter("idle_return", "home")
        self.declare_parameter("return_home_when_idle", False)
        self.declare_parameter("serve_timeout_sec", 0.0)   # 0=HMI 완료만, timeout 없음
        self.declare_parameter("nav_retry_count", 2)
        self.declare_parameter("slow_mode", False)
        self.declare_parameter("start_at_home", True)
        self.declare_parameter("auto_dispatch", True)

        self.serve_timeout = float(self.get_parameter("serve_timeout_sec").value)
        self.nav_retry_count = int(self.get_parameter("nav_retry_count").value)
        self.slow_mode = bool(self.get_parameter("slow_mode").value)
        # HMI 에서 바꾼 출발 방식은 호기별 파일에 남겨 재시작 후에도 유지한다.
        self.auto_dispatch = self._load_auto_dispatch(
            bool(self.get_parameter("auto_dispatch").value)
        )

        self.queue = []                 # 대기 스테이션(FIFO, 중복 없음)
        self.state = ST_IDLE
        self.current = None             # 현재 이동/서빙 중인 노드(스텝)
        self.retries = 0
        self._serve_started = 0.0
        self._paused = False            # 비상정지로 보류된 상태
        self._hold_after_fail = False   # 주행 실패 후 리셋 전 다음 미션 금지
        self._last_nav = ST_IDLE
        self._external_move = False     # HMI가 /goal_node 로 보낸 수동 이동
        self._last_sent_goal = ("", -1e9)  # 자기 goal 메아리 구분용 (이름, 시각)
        self._retry_at = None           # 이동 실패 뒤 다시 보낼 시각
        self._goal_acked = True         # 보낸 goal 에 navi 가 상태로 응답했는지

        # 호출벨(스테이션)별 시퀀스: {"1": ["1-1","1-2","1"], ...}
        # HMI 시퀀스 탭이 local_graph.json 의 "sequences" 키로 저장한다. 호출벨을
        # 누르면 그 스테이션의 시퀀스대로 경유점을 하나씩 방문한다. 중간 스텝은
        # 도착 후 HMI "작업완료"(call_complete)를 받아야 다음으로 간다. 마지막
        # 스텝은 도착 즉시 완료하고 큐의 다음 미션을 시작한다. 없으면 그 자리에
        # 대기한다.
        # 시퀀스가 없는 스테이션은 기존처럼 단일 목적지로 처리한다.
        self.sequences = {}             # 스테이션 -> 경유점 이름 목록
        self._mission = None            # 현재 미션(누른 호출벨=스테이션 이름)
        self._seq_steps = []            # 현재 미션의 스텝(노드 이름) 목록
        self._seq_index = -1            # 현재 스텝 인덱스

        self.sequence_numbers = {}      # 상위 미션 번호 -> 스테이션
        self._mission_source = SRC_CALL
        self._bus_number = None         # 진행 중인 상위 미션 번호
        self._bus_waiting = None        # 다음 상위 미션 번호(최신 한 건)
        self._preempt_sent_at = None    # 콜 우선: 상위 미션 취소를 보낸 시각
        self._preempt_idle_at = None    # 그 취소가 navi 에서 처리된 시각
        self._estops = {"emergency_stop": False, "io/estop_engaged": False}
        self._localization_ready = False
        self._manual_mode = False
        self._resume_pending = False
        self._load_sequences()

        self._robot_no = _robot_number()
        self._call_ids = {}             # 스테이션(미션/대기) -> callId
        self._call_event = None         # calls[0] 의 마지막 변화
        self._terminal_event = None     # 발행 대기 중인 completed/canceled
        self._call_status_sent = None

        self.goal_pub = self.create_publisher(String, "goal_node", 10)
        self.nav_cancel_pub = self.create_publisher(Empty, "navigation_cancel", 10)
        self.queue_pub = self.create_publisher(String, "call_queue", 10)
        self.call_status_pub = self.create_publisher(
            String, "call_status",
            QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
        )

        self.create_subscription(String, "bell_event", self._on_bell_event, 10)
        self.create_subscription(String, "navigation_state", self._on_nav_state, 10)
        self.create_subscription(String, "call_complete", self._on_call_complete, 10)
        self.create_subscription(String, "call_cancel", self._on_call_cancel, 10)
        self.create_subscription(String, "goal_node", self._on_goal_node, 10)
        self.create_subscription(Empty, "navigation_cancel", self._on_navigation_cancel, 10)
        self.create_subscription(String, "call_dispatch", self._on_call_dispatch, 10)
        self.create_subscription(Bool, "call_auto_dispatch", self._on_auto_dispatch, 10)

        self.create_subscription(Int32, "bus_mission", self._on_bus_mission, 10)
        for topic in self._estops:
            self.create_subscription(
                Bool, topic,
                lambda msg, t=topic: self._estops.__setitem__(t, bool(msg.data)),
                _latched_qos(),
            )
        self.create_subscription(
            Bool, "localization_ready", self._on_localization_ready, _latched_qos())
        self.create_subscription(String, "drive_mode", self._on_drive_mode, _latched_qos())
        self.create_subscription(
            Bool, "navigation_resume_pending", self._on_resume_pending, _latched_qos())

        self.create_timer(0.5, self._housekeeping)
        self.create_timer(0.1, self._preempt_tick)

        mode = "자동 출발" if self.auto_dispatch else "직접 선택 출발"
        self.get_logger().info(f"call_manager 시작 (FIFO 큐, 다음 미션: {mode}).")
        self._publish_queue()

    # ------------------------------------------------------------------
    # 입력 콜백
    # ------------------------------------------------------------------
    def _on_bell_event(self, msg: String):
        raw = (msg.data or "").strip()
        if ":" not in raw:
            self.get_logger().warn(f"잘못된 bell_event: '{raw}'")
            return
        action, station = raw.split(":", 1)
        action = action.strip().lower()
        station = station.strip()
        if not station:
            return

        if action == "call":
            self._enqueue(station)
            if self.queue and self._bus_running():
                self._preempt_bus()
        elif action == "clear":
            # 해제 버튼: 현재 서빙 중인 스텝/미션이면 완료로 진행, 아니면 대기열 제거
            if self.state == ST_SERVING and station in (self.current, self._mission):
                self._complete_current("clear 버튼")
            else:
                self._remove_from_queue(station)
        else:
            self.get_logger().warn(f"알 수 없는 action: '{action}'")

        self._try_dispatch("bell" if action == "call" else "complete")

    def _on_call_complete(self, msg: String):
        station = (msg.data or "").strip()
        if self.state == ST_SERVING and (station == "" or station == self.current):
            self._complete_current("HMI 완료")
        else:
            self.get_logger().info(f"call_complete 무시 (state={self.state}, current={self.current})")

    def _on_call_cancel(self, msg: String):
        station = (msg.data or "").strip()
        if station == "all":
            if self._mission is None and self.queue:
                self._remove_from_queue(self.queue[0])
            self.queue.clear()
            self._bus_waiting = None
            self._hold_after_fail = False
            if self.state in (ST_NAVIGATING, ST_SERVING, ST_RETURNING):
                self._cancel_current()
            else:
                self._clear_mission()
                self.current = None
                self.state = ST_IDLE
            self._external_move = False
            self.get_logger().info("전체 호출 취소")
        elif station:
            active = self.state in (ST_NAVIGATING, ST_SERVING, ST_RETURNING)
            if active and station in (self.current, self._mission):
                self._bus_waiting = None
                self._cancel_current()
            else:
                self._remove_from_queue(station)
            self.get_logger().info(f"호출 취소: {station}")
        self._publish_queue()
        # 운영자 취소 뒤에는 수동 출발을 위해 대기 큐를 바로 돌리지 않는다.

    def _on_goal_node(self, msg: String):
        name = (msg.data or "").strip()
        if name.startswith(SLOW_GOAL_PREFIX):
            name = name[len(SLOW_GOAL_PREFIX):]
        if not name:
            return
        if self.state in (ST_NAVIGATING, ST_SERVING, ST_RETURNING) and name == self.current:
            return
        sent_name, sent_at = self._last_sent_goal
        if name == sent_name and self._now() - sent_at < 2.0:
            return                              # 우리가 보낸 goal 이 취소 뒤 늦게 되돌아옴
        if self._retry_at is not None:
            self._drop_retry()                  # 재시도 대기 중 다른 곳으로 수동 이동
        # HMI 수동 목적지. 미션으로 넣지 않고, 도착할 때까지 큐를 끼워 넣지 않는다.
        self._external_move = True
        self.get_logger().info(f"수동 이동 감지 -> '{name}'")

    def _on_navigation_cancel(self, _msg: Empty):
        # navi 가 이미 failed 라 canceled 를 내지 않는다. 여기서 버리지 않으면
        # 운영자가 취소한 뒤에 재시도로 다시 출발한다.
        if self._retry_at is not None:
            self._drop_retry()

    def _drop_retry(self):
        self.get_logger().warn(f"재시도 대기 중 취소 — 미션 '{self._mission}' 폐기")
        self._mission_event("canceled")
        self._bus_waiting = None
        self._clear_mission()
        self.current = None
        self.state = ST_IDLE
        self._publish_queue()

    def _on_call_dispatch(self, msg: String):
        station = (msg.data or "").strip()
        if not self._can_dispatch():
            self.get_logger().warn(
                f"출발 요청 무시 '{station or '(맨 앞)'}' "
                f"(state={self.state}, nav={self._last_nav}, 대기열={self.queue})"
            )
            return
        if station and station not in self.queue:
            self.get_logger().warn(f"출발 요청 무시: '{station}' 은 대기열에 없음")
            return
        station = station or self.queue[0]
        self.queue.remove(station)
        self.get_logger().info(f"HMI 출발 선택 -> 미션 '{station}'")
        self._start_mission(station)

    def _on_auto_dispatch(self, msg: Bool):
        enabled = bool(msg.data)
        if enabled == self.auto_dispatch:
            return
        self.auto_dispatch = enabled
        self._save_auto_dispatch()
        self.get_logger().info(
            f"다음 미션 출발 방식: {'자동 출발' if enabled else '직접 선택 출발'}"
        )
        self._publish_queue()
        if enabled:
            self._try_dispatch("complete")

    def _on_nav_state(self, msg: String):
        nav = (msg.data or "").strip()
        self._last_nav = nav or ST_IDLE
        if self._preempt_sent_at is not None:
            # 콜 우선 취소 중: 늦게 온 arrived/failed/canceled 를 다음 콜 미션의 상태로
            # 착각하지 않게 버리고, 취소가 끝났다는 idle 만 기다린다(_preempt_tick).
            self._preempt_idle_at = self._now() if nav == "idle" else None
            return
        if nav in ("navigating", "arrived", "failed", "canceled", "estoped"):
            self._goal_acked = True
        # 우리가 디스패치한 목적지에 대한 종료 상태에만 반응
        if nav == "arrived":
            self._external_move = False
            if self.state == ST_NAVIGATING:
                if self._bus_running():
                    self._complete_current("상위 미션 자동 완료")
                elif self._is_sequence_last_step():
                    self.get_logger().info(
                        f"도착: '{self.current}' — 시퀀스 마지막, 작업완료 없이 다음으로"
                    )
                    self._complete_current("시퀀스 마지막 자동 완료")
                else:
                    self.state = ST_SERVING
                    self._serve_started = self._now()
                    self._mission_event("arrived")
                    self.get_logger().info(f"도착: '{self.current}' — 완료 대기중")
                    self._publish_queue()
            elif self.state == ST_RETURNING:
                self.get_logger().info("복귀 이동 완료")
                self.current = None
                self.state = ST_IDLE
                self._publish_queue()
            return                              # 서빙/수동 도착 중엔 큐를 끼워 넣지 않음
        elif nav == "failed":
            self._external_move = False
            if self.state in (ST_NAVIGATING, ST_RETURNING):
                self._on_nav_failed()
            return                              # 실패 중에는 다음 미션을 끼워 넣지 않음
        elif nav == "canceled":
            # 주행 취소: 현재 미션만 버린다. 대기열 전체 폐기는 /call_cancel all.
            self._external_move = False
            if self.state in (ST_NAVIGATING, ST_RETURNING, ST_SERVING):
                self.get_logger().warn(f"이동 취소 — 미션 '{self._mission}' 폐기")
                self._mission_event("canceled")
                self._bus_waiting = None
                self._clear_mission()
                self.current = None
                self.state = ST_IDLE
                self._publish_queue()
            return
        elif nav == "estoped":
            # 비상정지: 진행 중이던 미션을 큐 앞으로 되돌리고 정지 유지(해제 시 처음
            # 스텝부터 재개). 스텝 단위가 아니라 미션(호출벨) 단위로 되돌린다.
            # 상위 미션은 되돌리지 않고 버린다(다음 주기에 새로 받는다).
            self._bus_waiting = None
            if self.state in (ST_NAVIGATING, ST_SERVING) and not self._bus_running():
                m = self._mission
                if m and m not in self.queue:
                    self.queue.insert(0, m)
                self._mission_event("held")
            if self.state in (ST_NAVIGATING, ST_RETURNING, ST_SERVING):
                self.get_logger().warn("비상정지 — 미션 보류, 해제 시 재개")
                self._clear_mission()
                self.current = None
                self.state = ST_IDLE
                self._paused = True
                self._publish_queue()
            return                              # 자동 디스패치 금지
        elif nav == "idle":
            # 비상정지 해제: 보류된 호출 재개. 실패 리셋: 대기로만 두고 자동 출발하지 않음.
            if self._paused:
                self._paused = False
                self.get_logger().info("정지 해제 — 호출 재개")
            elif self._hold_after_fail:
                self._hold_after_fail = False
                self.get_logger().info("실패 리셋 — 대기, 호출은 유지")
                return
            else:
                return
        elif nav == "navigating":
            self._retry_at = None
            # HMI 수동 이동 중이면 대기 큐를 끼워 넣지 않는다.
            if self._hold_after_fail:
                self._hold_after_fail = False
            return
        self._try_dispatch("resume")

    def _on_localization_ready(self, msg: Bool):
        ready = bool(msg.data)
        if ready and not self._localization_ready and self._retry_at is not None:
            self._retry_at = self._now() + NAV_RETRY_DELAY_SEC
        self._localization_ready = ready

    def _on_drive_mode(self, msg: String):
        self._manual_mode = (msg.data or "").strip().lower() == "manual"

    def _on_resume_pending(self, msg: Bool):
        self._resume_pending = bool(msg.data)
        # 이어서 출발을 기다리느라 미뤄 둔 콜 우선 처리를 이제 한다.
        if not self._resume_pending and self.queue and self._bus_running():
            self._preempt_bus()

    # ------------------------------------------------------------------
    # 상위 미션(/bus_mission)
    # ------------------------------------------------------------------
    def _bus_running(self) -> bool:
        return self._mission is not None and self._mission_source == SRC_BUS

    def _on_bus_mission(self, msg: Int32):
        number = int(msg.data)
        if self.queue or (self._mission is not None and not self._bus_running()):
            self.get_logger().info(f"상위 미션 {number} 무시: 콜 미션 우선")
            return
        self._load_sequences()
        if number not in self.sequence_numbers:
            self.get_logger().warn(
                f"상위 미션 {number} 무시: 그 번호의 시퀀스가 없음 "
                f"(등록된 번호: {sorted(self.sequence_numbers)})"
            )
            return
        if self._bus_running():
            if number == self._bus_number:
                self.get_logger().info(f"상위 미션 {number} 무시: 이미 수행 중")
            else:
                self._bus_waiting = number
                self.get_logger().info(f"상위 미션 {number} 대기 (진행 중: {self._bus_number})")
                self._publish_queue()
            return
        self._start_bus_mission(number)

    def _start_bus_mission(self, number: int):
        station = self.sequence_numbers.get(number)
        reason = self._bus_block_reason()
        if station is None or reason:
            self.get_logger().info(f"상위 미션 {number} 무시: {reason or '시퀀스 없음'}")
            return
        self._start_mission(station, SRC_BUS, number)

    def _bus_block_reason(self) -> str:
        """로봇이 쉬고 있지 않으면 그 이유. 상위 미션은 주행 가능한 대기 상태에서만 시작한다."""
        if any(self._estops.values()):
            return "비상정지"
        if self._manual_mode or self._resume_pending:
            return "수동 운전"
        if not self._localization_ready:
            return "위치 미확정"
        if not self._ready_to_move():
            return f"출발할 수 없는 상태 (state={self.state}, nav={self._last_nav})"
        return ""

    def _preempt_bus(self):
        """진행 중인 상위 미션을 취소하고, 취소가 끝나면 대기 콜을 시작한다."""
        if self._resume_pending:
            # 여기서 취소하면 navi 의 '이어서 출발' 대기가 풀려, 사람이 확인하기 전에
            # 콜 미션으로 움직인다.
            self.get_logger().info("콜 대기: 운영자가 이어서 출발을 누르면 상위 미션을 취소")
            return
        self.get_logger().info(
            f"콜 우선 — 상위 미션 {self._bus_number} 취소, 대기열={self.queue}")
        self._report_bus_canceled()
        self._clear_mission()
        self.current = None
        self.state = ST_IDLE
        self._send_preempt_cancel()
        self._publish_queue()

    def _report_bus_canceled(self):
        """호출벨에 밀려 끊긴 상위 미션을 서버 이력용 canceled 로 알린다."""
        if self._bus_number is None:
            return
        steps = self._seq_steps
        self._terminal_event = {
            "type": "canceled",
            "callId": str(self._bus_number),
            "station": steps[0] if steps else (self._mission or ""),
        }

    def _send_preempt_cancel(self):
        self._preempt_sent_at = self._now()
        self._preempt_idle_at = None
        self.nav_cancel_pub.publish(Empty())

    def _preempt_tick(self):
        if self._preempt_sent_at is None:
            return
        now = self._now()
        if self._preempt_idle_at is None:
            if now - self._preempt_sent_at >= PREEMPT_RETRY_SEC:
                self.get_logger().warn("상위 미션 취소에 navi 응답 없음 — 다시 취소")
                self._send_preempt_cancel()
            return
        if now - self._preempt_idle_at < PREEMPT_SETTLE_SEC:
            return
        self._preempt_sent_at = None
        self._preempt_idle_at = None
        self._try_dispatch("resume")

    # ------------------------------------------------------------------
    # 시퀀스 로드
    # ------------------------------------------------------------------
    def _graph_path(self):
        env = os.environ.get("HERO_LOCAL_GRAPH")
        if env:
            return env
        if get_package_share_directory is not None:
            try:
                share = get_package_share_directory("hero")
                return os.path.join(share, "config", "local_graph.json")
            except Exception:
                return None
        return None

    def _load_sequences(self):
        """local_graph.json 의 'sequences' 키를 다시 읽는다(HMI 저장 반영)."""
        path = self._graph_path()
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            return
        except Exception as e:
            self.get_logger().warn(f"시퀀스 로드 실패: {e}")
            return
        raw = data.get("sequences", {}) if isinstance(data, dict) else {}
        result = {}
        if isinstance(raw, dict):
            for key, value in raw.items():
                if isinstance(value, list) and value:
                    result[str(key)] = [str(v) for v in value]
        self.sequences = result

        raw_numbers = data.get("sequence_numbers", {}) if isinstance(data, dict) else {}
        numbers = {}
        for station, value in (raw_numbers.items() if isinstance(raw_numbers, dict) else []):
            try:
                number = int(value)
            except (TypeError, ValueError):
                continue
            if str(station) not in result:
                continue
            if number in numbers:
                self.get_logger().warn(
                    f"상위 미션 번호 {number} 중복: '{station}' 무시, '{numbers[number]}' 사용")
                continue
            numbers[number] = str(station)
        self.sequence_numbers = numbers

    def _resolve_steps(self, station: str):
        """스테이션의 스텝 목록. 시퀀스가 있으면 그것을, 없으면 단일 목적지."""
        steps = self.sequences.get(station)
        if steps:
            return list(steps)
        return [station]

    def _is_sequence_last_step(self) -> bool:
        """정의된 시퀀스의 마지막 스텝인지. 시퀀스 없는 단일 목적지는 해당 없다."""
        if not self._mission or not self._seq_steps:
            return False
        if self._mission not in self.sequences:
            return False
        return self._seq_index >= len(self._seq_steps) - 1

    # ------------------------------------------------------------------
    # 미션(시퀀스) 실행
    # ------------------------------------------------------------------
    def _start_mission(self, station: str, source: str = SRC_CALL, number=None):
        self._load_sequences()                  # 최신 시퀀스 반영
        self._mission = station
        self._mission_source = source
        self._bus_number = number
        self._seq_steps = self._resolve_steps(station)
        self._seq_index = 0
        self.retries = 0
        self.get_logger().info(
            f"{'미션' if number is None else f'상위 미션 {number}'} 시작 "
            f"'{station}': {' -> '.join(self._seq_steps)}"
        )
        self._mission_event("started")
        self._send_step()

    def _send_step(self):
        node = self._seq_steps[self._seq_index]
        self.retries = 0
        self.get_logger().info(
            f"[미션 {self._mission}] 스텝 {self._seq_index + 1}/{len(self._seq_steps)} "
            f"이동 -> '{node}'"
        )
        self._send_goal(node)

    def _clear_mission(self):
        self._retry_at = None
        self._mission = None
        self._mission_source = SRC_CALL
        self._bus_number = None
        self._seq_steps = []
        self._seq_index = -1

    # ------------------------------------------------------------------
    # 큐/디스패치
    # ------------------------------------------------------------------
    def _enqueue(self, station: str):
        # 상위 미션이 같은 시퀀스·노드로 가는 중이어도 콜은 따로 받아야 한다.
        if not self._bus_running():
            if station == self._mission:
                return                          # 이미 진행 중인 미션
            if station == self.current and self.state in (ST_NAVIGATING, ST_SERVING):
                return                          # 이미 처리 중
        if station in self.queue:
            return                              # 이미 대기 중(중복)
        self._call_ids[station] = self._new_call_id(self._resolve_steps(station)[0])
        self.queue.append(station)
        self._bus_waiting = None
        self.get_logger().info(f"호출 추가: '{station}'  대기열={self.queue}")
        # 상위 미션을 바로 끊을 수 있으면 canceled 다음에 requested 를 보낸다.
        # 이어서 출발 대기 중이면 취소가 미뤄지므로 호출 접수만 먼저 알린다.
        if not self._bus_running() or self._resume_pending:
            self._publish_queue()

    def _remove_from_queue(self, station: str):
        if station in self.queue:
            # event 가 가리키던 calls[0](보류·출발 대기)을 지우면 그 호출의 취소로 알린다.
            ev = self._call_event
            if ev and ev["callId"] == self._call_ids.get(station):
                self._set_call_event("canceled", station, self._resolve_steps(station))
            self.queue.remove(station)
            self._publish_queue()

    def _can_dispatch(self) -> bool:
        return bool(self.queue) and self._ready_to_move()

    def _ready_to_move(self) -> bool:
        if self._preempt_sent_at is not None:
            return False                        # 상위 미션 취소가 끝나기를 기다리는 중
        if self._paused or self._hold_after_fail:
            return False                        # 비상정지/실패 보류 중
        if self._last_nav in ("failed", "estoped"):
            return False                        # 실패·비상정지 표시 중에는 출발하지 않음
        if self._external_move or self._last_nav == ST_NAVIGATING:
            return False                        # HMI 수동 이동 중이면 끼워 넣지 않음
        # 진행/서빙/복귀 중이면 새로 디스패치하지 않는다.
        return self.state not in (ST_NAVIGATING, ST_SERVING, ST_RETURNING)

    def _try_dispatch(self, reason: str):
        """reason: bell=새 호출, complete=미션 종료·운영자 조작, resume=비상정지 해제."""
        if not self.queue and self._bus_waiting is not None:
            number, self._bus_waiting = self._bus_waiting, None
            self._start_bus_mission(number)
            return
        if not self._can_dispatch():
            return
        if not self.auto_dispatch:
            # 직접 선택 모드: 비상정지로 멈춘 미션 재개와, 대기 중인 다른 미션 없이
            # 들어온 첫 호출만 바로 출발한다. 나머지는 HMI 출발 선택을 기다린다.
            if reason == "complete":
                return
            if reason == "bell" and len(self.queue) > 1:
                return
        station = self.queue.pop(0)
        self._start_mission(station)            # 시퀀스대로 실행

    def _send_goal(self, station: str):
        self.current = station
        self.state = ST_NAVIGATING
        self._external_move = False
        msg = String()
        msg.data = f"{SLOW_GOAL_PREFIX}{station}" if self.slow_mode else station
        self._last_sent_goal = (station, self._now())
        self._goal_acked = False
        self._retry_at = None
        self.goal_pub.publish(msg)
        self.get_logger().info(f"호출 처리 -> '{station}' 전송  대기열={self.queue}")
        self._publish_queue()

    def _on_nav_failed(self):
        if self._retry_at is not None:
            return                              # 같은 실패의 반복 발행
        if not self._localization_ready:
            # 위치를 잃어서 난 실패는 재시도 횟수를 쓰지 않고 복구를 기다린다.
            self.get_logger().warn(f"위치 상실 — '{self.current}' 미션 유지, 복구되면 다시 전송")
            self._retry_at = self._now() + NAV_RETRY_DELAY_SEC
            return
        self.retries += 1
        if self.retries <= self.nav_retry_count:
            self.get_logger().warn(
                f"이동 실패 '{self.current}' — 재시도 {self.retries}/{self.nav_retry_count}")
            self._retry_at = self._now() + NAV_RETRY_DELAY_SEC
            return
        self.get_logger().error(
            f"이동 실패 '{self.current}' — 미션 보류, 리셋 전까지 다음 호출 금지"
        )
        # 상위 미션은 되돌리지 않고 버린다(리셋 뒤 새로 받는다).
        failed_mission = None if self._bus_running() else self._mission
        self._bus_waiting = None
        self._mission_event("held")
        self._clear_mission()
        self.current = None
        self.state = ST_IDLE
        if failed_mission and failed_mission not in self.queue:
            self.queue.insert(0, failed_mission)
        self._hold_after_fail = True
        self._publish_queue()

    def _complete_current(self, reason: str):
        """현재 서빙 스텝 완료. 다음 스텝이 있으면 이동, 없으면 다음 미션 또는 대기."""
        self.get_logger().info(f"스텝 완료 '{self.current}' ({reason})")
        if self._mission is not None and self._seq_index + 1 < len(self._seq_steps):
            self._seq_index += 1
            self._mission_event("stepDone")
            self._send_step()                   # 다음 경유점으로 (NAVIGATING)
            return
        finished = self._mission
        self._mission_event("completed")
        self._clear_mission()
        self.current = None
        self.state = ST_IDLE
        if finished is not None:
            self.get_logger().info(f"미션 완료 '{finished}' — 시퀀스 종료")
        self._publish_queue()
        self._try_dispatch("complete")

    def _cancel_current(self):
        self.nav_cancel_pub.publish(Empty())
        self._mission_event("canceled")
        self._clear_mission()
        self.current = None
        self.state = ST_IDLE

    # ------------------------------------------------------------------
    # 주기 처리
    # ------------------------------------------------------------------
    def _housekeeping(self):
        if (self.state == ST_SERVING and self.serve_timeout > 0
                and self._now() - self._serve_started >= self.serve_timeout):
            self.get_logger().info(f"서빙 timeout({self.serve_timeout:.0f}s) — 자동 완료")
            self._complete_current("timeout")
        if (self._retry_at is not None and self._localization_ready
                and self._now() >= self._retry_at):
            # 재시도는 카운트를 보존해야 하므로 _send_goal 직접 호출
            self._send_goal(self.current)
        if (self.state in (ST_NAVIGATING, ST_RETURNING) and not self._goal_acked
                and self._now() - self._last_sent_goal[1] >= GOAL_ACK_TIMEOUT_SEC):
            self.get_logger().warn(
                f"'{self.current}' 이동 명령에 navi 응답 없음 "
                f"({GOAL_ACK_TIMEOUT_SEC:.0f}s) — 다시 전송"
            )
            self._send_goal(self.current)
        # 늦게 접속한 구독자(HMI)도 현재 상태를 받도록 주기적 재발행
        self._publish_queue()

    def _publish_queue(self):
        step_info = None
        if self._mission is not None and self._seq_steps:
            step_info = {
                "mission": self._mission,
                "index": self._seq_index,
                "total": len(self._seq_steps),
                "steps": list(self._seq_steps),
            }
        msg = String()
        msg.data = json.dumps({
            "state": self.state,
            "serving": self.current if self.state == ST_SERVING else None,
            "moving_to": self.current if self.state in (ST_NAVIGATING, ST_RETURNING) else None,
            "queue": list(self.queue),
            "mission": self._mission,
            "step": step_info,
            "auto_dispatch": self.auto_dispatch,
            "can_dispatch": self._can_dispatch(),
            "bus_number": self._bus_number,
            "bus_waiting": self._bus_waiting,
        }, ensure_ascii=False)
        self.queue_pub.publish(msg)
        self._publish_call_status()

    # ------------------------------------------------------------------
    # 호출 현황(/call_status)
    # ------------------------------------------------------------------
    def _new_call_id(self, first_step: str) -> str:
        base = f"{self._robot_no}-{datetime.now(KST):%Y%m%d%H%M%S}-{first_step}"
        call_id, n = base, 2
        while call_id in self._call_ids.values():
            call_id, n = f"{base}-{n}", n + 1
        return call_id

    def _call_id(self, station: str) -> str:
        if station not in self._call_ids:
            self._call_ids[station] = self._new_call_id(self._resolve_steps(station)[0])
        return self._call_ids[station]

    def _mission_event(self, etype: str):
        """진행 중인 콜 미션의 변화. 상위 미션은 콜이 아니므로 알리지 않는다."""
        if self._mission is not None and not self._bus_running():
            self._set_call_event(etype, self._mission, self._seq_steps)

    def _set_call_event(self, etype: str, station: str, steps):
        event = {
            "type": etype,
            "callId": self._call_id(station),
            "station": steps[0] if steps else station,
        }
        if etype in TERMINAL_EVENTS:
            self._terminal_event = event
        else:
            self._call_event = event

    def _build_calls(self):
        calls = []
        if self._mission is not None and self._seq_steps and not self._bus_running():
            calls.append({
                "callId": self._call_id(self._mission),
                "station": self._seq_steps[0],
                "steps": list(self._seq_steps),
                "stepIndex": self._seq_index,
            })
        for station in self.queue:
            steps = self._resolve_steps(station)
            calls.append({
                "callId": self._call_id(station),
                "station": steps[0],
                "steps": steps,
                "stepIndex": None,
            })
        for order, call in enumerate(calls):
            call["order"] = order
        return [
            {k: c[k] for k in ("order", "callId", "station", "steps", "stepIndex")}
            for c in calls
        ]

    def _publish_call_status(self):
        calls = self._build_calls()
        live = {self._mission, *self.queue}
        self._call_ids = {s: cid for s, cid in self._call_ids.items() if s in live}

        if self._terminal_event is not None:
            self._send_call_status(self._terminal_event, calls)
            self._terminal_event = None

        head = calls[0] if calls else None
        ev = self._call_event
        if head is None:
            ev = None
        elif ev is None or ev["callId"] != head["callId"]:
            ev = {"type": "requested", "callId": head["callId"], "station": head["station"]}
        self._call_event = ev
        self._send_call_status(ev, calls)

    def _send_call_status(self, event, calls):
        data = json.dumps({"event": event, "calls": calls}, ensure_ascii=False)
        if data == self._call_status_sent:
            return
        self._call_status_sent = data
        # stamp(벽시계): 브리지가 재시작 때 latched 이력으로 되살아난 옛 이벤트를 거른다.
        self.call_status_pub.publish(String(data=json.dumps(
            {"stamp": time.time(), "event": event, "calls": calls}, ensure_ascii=False)))

    def _load_auto_dispatch(self, default: bool) -> bool:
        try:
            with open(_dispatch_settings_path(), "r", encoding="utf-8") as f:
                return bool(json.load(f).get("auto_dispatch", default))
        except FileNotFoundError:
            return default
        except Exception as e:
            self.get_logger().warn(f"출발 방식 설정 로드 실패: {e}")
            return default

    def _save_auto_dispatch(self):
        path = _dispatch_settings_path()
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", encoding="utf-8") as f:
                json.dump({"auto_dispatch": self.auto_dispatch}, f)
        except OSError as e:
            self.get_logger().warn(f"출발 방식 설정 저장 실패: {e}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = CallManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
