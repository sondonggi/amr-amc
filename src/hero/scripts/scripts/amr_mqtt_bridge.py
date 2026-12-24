#!/usr/bin/env python3
"""AMR 그래프(노드/엣지)와 상태를 MQTT 브로커에 발행하고, 상위 미션 번호를 받는다

Subscribes:
  /navigation_state (std_msgs/String)  idle|navigating|arrived|failed|canceled
  /current_goal     (std_msgs/String)  목적지 노드 이름 (대기 중엔 빈 문자열)
  /route_nodes      (std_msgs/String, latched) 계획 경로 노드 이름 JSON 리스트
  /emergency_stop   (std_msgs/Bool, latched) HMI 비상정지
  /io/estop_engaged (std_msgs/Bool, latched) 물리 비상정지 버튼
  /localization_lost (std_msgs/Bool, latched) 위치 상실
  /call_status      (std_msgs/String, latched) call_manager 호출 현황
  TF map -> base_link                  현재 위치
  local_graph.json                     파일 변경 감시

Publishes (MQTT):
  hero/robot/<robot_id>/graph   (retain) 브로커 연결 시, 노드/엣지가 바뀔 때마다
  {"amrId": "1", "nodes": [{"id", "type", "name", "x", "y", "theta"}],
   "edges": [{"from", "to", "direction": "OneWay|TwoWay"}]}

  hero/robot/<robot_id>/status  period_sec 마다
  {"amrId": "1", "ts": "2026-12-07T09:31:00.123+09:00", "x": 0.0, "y": 0.0, "theta": 0.0,
   "state": "run", "from": "1.1", "to": "M3D-4-1", "path": ["1.1", "1.2", "M3D-4-1"]}

  ts    : 서버 시계 기준 시각(ISO 8601, KST). 시스템 시계는 건드리지 않고 time_server 에
          SNTP 로 물어 구한 offset 을 더한다(운행 중 시계 점프 시 FAST-LIO 발산 방지).
  state : error(navi 실패, 비상정지, 위치 상실) | run(주행 중) | idle(그 외)
  from  : 미션 중(주행/실패)이면 출발 노드, 아니면 마지막 도착 노드(없으면 "")
  to    : 미션 중이면 목적지, 아니면 ""
  path  : 미션 중이면 출발 시 계산한 전체 경로, 아니면 []

  hero/robot/<robot_id>/call    (retain) 호출 현황이 바뀔 때마다
  {"amrId": "1", "ts": "...", "event": {"type", "callId", "station"} | null,
   "calls": [{"order", "callId", "station", "steps", "stepIndex"}]}
  (event/calls 규칙은 bell_call/call_manager_node.py 참고)

Subscribes (MQTT):
  hero/robot/<robot_id>/bus     상위 시스템이 콜이 없을 때 주기적으로 보내는 미션
  {"amrId": "1", "calld": 7}    calld(또는 callId) = HMI 시퀀스 탭에서 지정한 번호
  -> /bus_mission (std_msgs/Int32). 수행 여부는 call_manager 가 판단한다.
  retain 메시지는 예전 지시라서 버린다(재접속·재시작하자마자 출발하는 것 방지).

Parameters:
  robot_id          (기본: HERO_ROBOT_ID > ~/.hero/robot_name 의 숫자 > 1)
  broker_host       (기본: MQTT_BROKER_HOST 또는 192.168.10.95)
  broker_port       (기본: MQTT_BROKER_PORT 또는 1883)
  period_sec        (기본: 5.0)
  time_server       (기본: HERO_TIME_SERVER 또는 broker_host, ""이면 로컬 시계 사용)
  time_server_port  (기본: 123)
  time_sync_sec     (기본: 60.0)
"""

import json
import math
import os
import socket
import struct
import threading
import time
from datetime import datetime, timedelta, timezone

import paho.mqtt.client as mqtt
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformListener

from publish_graph_mqtt import (
    build_payload, graph_topic, make_mqtt_client, resolve_graph_path, resolve_robot_id,
)

GRAPH_CHECK_SEC = 2.0
NTP_EPOCH_OFFSET = 2208988800
KST = timezone(timedelta(hours=9))
MISSION_STATES = ("navigating", "failed")
FAULT_TOPICS = ("emergency_stop", "io/estop_engaged", "/localization_lost")
# 재시작 직후 latched 이력으로 받은 옛 호출 현황은 이 시간 안에 새 소식이 없을 때 최신 것만 보낸다.
CALL_REPLAY_SETTLE_SEC = 1.0


def sntp_offset(host: str, port: int = 123, timeout: float = 2.0):
    """(서버시각 - 로컬시각, 왕복지연) 초 단위. RFC 4330 클라이언트 모드."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout)
        t1 = time.time()
        sock.sendto(b"\x1b" + 47 * b"\0", (host, port))
        data, _ = sock.recvfrom(512)
        t4 = time.time()
    if len(data) < 48 or data[1] == 0:
        raise ValueError("invalid or kiss-of-death NTP reply")

    def ntp_time(offset: int) -> float:
        sec, frac = struct.unpack("!II", data[offset:offset + 8])
        return sec - NTP_EPOCH_OFFSET + frac / 2**32

    t2, t3 = ntp_time(32), ntp_time(40)
    return ((t2 - t1) + (t3 - t4)) / 2.0, (t4 - t1) - (t3 - t2)


def parse_bus_payload(payload: bytes, robot_id: int) -> int:
    """상위 미션 메시지의 시퀀스 번호. 형식이 틀리거나 다른 호기 것이면 ValueError."""
    data = json.loads(payload)
    if not isinstance(data, dict):
        raise ValueError("JSON 객체가 아님")
    amr_id = str(data.get("amrId", "")).strip()
    if not amr_id.isdecimal() or int(amr_id) != robot_id:
        raise ValueError(f"amrId 불일치: {data.get('amrId')!r}")
    raw = data.get("calld", data.get("callId"))
    text = "" if isinstance(raw, bool) else str(raw).strip()
    if not text.isdecimal() or not 1 <= int(text) <= 2**31 - 1:
        raise ValueError(f"시퀀스 번호가 아님: {raw!r}")
    return int(text)


def _latched_qos() -> QoSProfile:
    return QoSProfile(
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


class AmrMqttBridge(Node):
    def __init__(self):
        super().__init__("amr_mqtt_bridge")
        self.declare_parameter("robot_id", resolve_robot_id())
        self.declare_parameter("broker_host", os.environ.get("MQTT_BROKER_HOST", "192.168.10.95"))
        self.declare_parameter("broker_port", int(os.environ.get("MQTT_BROKER_PORT", "1883")))
        self.declare_parameter("period_sec", 5.0)
        self.declare_parameter("time_server", os.environ.get("HERO_TIME_SERVER", ""))
        self.declare_parameter("time_server_port", 123)
        self.declare_parameter("time_sync_sec", 60.0)

        self.robot_id = int(self.get_parameter("robot_id").value)
        host = str(self.get_parameter("broker_host").value)
        port = int(self.get_parameter("broker_port").value)
        period = float(self.get_parameter("period_sec").value)
        self.time_server = str(self.get_parameter("time_server").value) or host
        self.time_server_port = int(self.get_parameter("time_server_port").value)
        self.time_sync_sec = float(self.get_parameter("time_sync_sec").value)
        self.status_topic = f"hero/robot/{self.robot_id}/status"
        self.call_topic = f"hero/robot/{self.robot_id}/call"
        self.bus_topic = f"hero/robot/{self.robot_id}/bus"
        self.graph_topic = graph_topic(self.robot_id)
        self.graph_path = resolve_graph_path()

        self._state = "idle"
        self._mission_from = ""
        self._mission_to = ""
        self._mission_path = []
        self._last_arrived = ""
        self._faults = {topic: False for topic in FAULT_TOPICS}

        self._clock_offset = 0.0
        self._clock_synced = False
        self._stop_event = threading.Event()

        self._graph_mtime = None
        self._graph_payload = None
        self._graph_sent = None

        self._started_at = time.time()
        self._call_last = None          # 마지막으로 보낸 {"event", "calls"}
        self._call_replayed = None
        self._call_live = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(String, "navigation_state", self._on_state, 10)
        self.create_subscription(String, "current_goal", self._on_goal, 10)
        self.create_subscription(String, "route_nodes", self._on_route, _latched_qos())
        for topic in FAULT_TOPICS:
            self.create_subscription(
                Bool, topic, lambda msg, t=topic: self._faults.__setitem__(t, bool(msg.data)),
                _latched_qos(),
            )
        # completed 뒤 requested·started 가 연달아 오므로 깊이를 넉넉히 둔다.
        self.create_subscription(
            String, "call_status", self._on_call_status,
            QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE,
                       durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._call_settle_timer = self.create_timer(CALL_REPLAY_SETTLE_SEC, self._flush_call_replay)

        self.bus_pub = self.create_publisher(Int32, "bus_mission", 10)

        self.mqtt = make_mqtt_client(f"hero_amr_{self.robot_id}")
        self.mqtt.on_connect = self._on_connect
        self.mqtt.on_disconnect = self._on_disconnect
        self.mqtt.message_callback_add(self.bus_topic, self._on_bus)
        self.mqtt.reconnect_delay_set(min_delay=1, max_delay=10)
        self.mqtt.connect_async(host, port, keepalive=30)
        self.mqtt.loop_start()

        self.create_timer(period, self._publish_status)
        self.create_timer(GRAPH_CHECK_SEC, self._check_graph)
        threading.Thread(target=self._time_sync_loop, daemon=True).start()
        self.get_logger().info(
            f"MQTT {host}:{port} amrid={self.robot_id} graph={self.graph_path} "
            f"topics={self.graph_topic}, {self.status_topic} (status {period:.1f}s), {self.call_topic} "
            f"수신={self.bus_topic} time_server={self.time_server}:{self.time_server_port}"
        )

    def _time_sync_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                offset, delay = sntp_offset(self.time_server, self.time_server_port)
                if not self._clock_synced or abs(offset - self._clock_offset) > 0.5:
                    self.get_logger().info(
                        f"서버 시간 동기화: offset={offset * 1000:+.1f}ms delay={delay * 1000:.1f}ms"
                    )
                self._clock_offset = offset
                self._clock_synced = True
            except (OSError, ValueError) as exc:
                self.get_logger().warn(
                    f"서버 시간 조회 실패 ({self.time_server}:{self.time_server_port}): {exc} "
                    f"-> {'마지막 offset' if self._clock_synced else '로컬 시계'} 사용",
                    throttle_duration_sec=300.0,
                )
            self._stop_event.wait(self.time_sync_sec)

    def _server_time_iso(self) -> str:
        now = datetime.fromtimestamp(time.time() + self._clock_offset, tz=KST)
        return now.isoformat(timespec="milliseconds")

    def _on_connect(self, client, userdata, flags, reason_code, properties=None):
        if reason_code == 0:
            self.get_logger().info("MQTT 연결됨")
            client.subscribe(self.bus_topic, qos=1)     # 재연결 때마다 다시 구독해야 한다
            # 브로커 재시작 등으로 retain 이 사라졌을 수 있어 연결될 때마다 다시 보낸다.
            self._graph_sent = None
            if self._call_last is not None:
                self._publish_call(self._call_last)
        else:
            self.get_logger().warn(f"MQTT 연결 실패: {reason_code}")

    def _on_disconnect(self, client, userdata, *args):
        # paho 1.x: (rc) / 2.x: (flags, reason_code, properties)
        reason_code = args[1] if len(args) > 1 else args[0]
        self.get_logger().warn(f"MQTT 연결 끊김: {reason_code} (자동 재연결)")

    def _on_bus(self, client, userdata, message) -> None:
        if message.retain:
            self.get_logger().warn(f"상위 미션 무시(retain 된 예전 지시): {message.payload!r}")
            return
        try:
            number = parse_bus_payload(message.payload, self.robot_id)
        except ValueError as exc:
            self.get_logger().warn(f"상위 미션 무시: {exc} payload={message.payload[:200]!r}")
            return
        self.get_logger().info(f"상위 미션 수신: {number}")
        self.bus_pub.publish(Int32(data=number))

    def _on_state(self, msg: String) -> None:
        state = msg.data
        if state in MISSION_STATES and self._state != "navigating":
            # 새 미션 시작, 또는 출발 전에 거부된 목적지(위치 미확정 등)는
            # 이전 미션 정보를 남기지 않는다.
            self._clear_mission()
        elif state == "arrived":
            self._last_arrived = self._mission_to or self._last_arrived
        elif state == "canceled":
            self._last_arrived = ""
        self._state = state

    def _clear_mission(self) -> None:
        self._mission_from = ""
        self._mission_to = ""
        self._mission_path = []

    def _on_goal(self, msg: String) -> None:
        if msg.data:
            self._mission_to = msg.data

    def _on_route(self, msg: String) -> None:
        try:
            route = [str(name) for name in json.loads(msg.data or "[]")]
        except (ValueError, TypeError):
            self.get_logger().warn(f"route_nodes 파싱 실패: {msg.data!r}")
            return
        # navi 는 도착/실패 시 경로를 비우므로 미션 정보는 비지 않은 경로에서만 갱신한다.
        if route:
            self._mission_path = route
            self._mission_from = route[0]
            self._mission_to = route[-1]

    def _on_call_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            core = {"event": data.get("event"), "calls": list(data.get("calls") or [])}
            stamp = float(data.get("stamp", 0.0))
        except (ValueError, TypeError, AttributeError):
            self.get_logger().warn(f"call_status 파싱 실패: {msg.data!r}")
            return
        if stamp < self._started_at and not self._call_live:
            self._call_replayed = core
            return
        self._call_live = True
        self._publish_call(core)

    def _flush_call_replay(self) -> None:
        self._call_settle_timer.cancel()
        if not self._call_live and self._call_replayed is not None:
            self._publish_call(self._call_replayed)
        self._call_replayed = None

    def _publish_call(self, core: dict) -> None:
        self._call_last = core
        if not self.mqtt.is_connected():
            self.get_logger().warn("MQTT 미연결, 호출 현황은 연결되면 보냄", throttle_duration_sec=30.0)
            return
        payload = {"amrId": str(self.robot_id), "ts": self._server_time_iso(), **core}
        self.mqtt.publish(self.call_topic, json.dumps(payload, ensure_ascii=False), qos=1, retain=True)

    def _check_graph(self) -> None:
        try:
            mtime = self.graph_path.stat().st_mtime
        except OSError as exc:
            self.get_logger().warn(f"local_graph 없음: {exc}", throttle_duration_sec=60.0)
            return
        if mtime != self._graph_mtime:
            try:
                with self.graph_path.open(encoding="utf-8") as f:
                    data = build_payload(json.load(f), self.robot_id)
            except (OSError, ValueError, KeyError) as exc:
                # HMI 가 저장하는 도중에 읽으면 깨진 JSON 일 수 있어 다음 주기에 다시 읽는다.
                self.get_logger().warn(f"local_graph 읽기 실패: {exc}")
                return
            self._graph_mtime = mtime
            self._graph_payload = json.dumps(data, ensure_ascii=False)

        # HMI 는 sequences 만 바꿔도 파일을 다시 쓰므로 노드/엣지 내용이 바뀐 경우에만 보낸다.
        if self._graph_payload == self._graph_sent or not self.mqtt.is_connected():
            return
        info = self.mqtt.publish(self.graph_topic, self._graph_payload, qos=1, retain=True)
        if info.rc == mqtt.MQTT_ERR_SUCCESS:
            self._graph_sent = self._graph_payload
            data = json.loads(self._graph_payload)
            self.get_logger().info(
                f"그래프 발행: 노드 {len(data['nodes'])}개, 엣지 {len(data['edges'])}개 -> {self.graph_topic}"
            )

    def _lookup_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, theta

    def _publish_status(self) -> None:
        pose = self._lookup_pose()
        x, y, theta = (round(v, 3) for v in pose) if pose else (None, None, None)
        in_mission = self._state in MISSION_STATES
        if self._state == "failed" or any(self._faults.values()):
            state = "error"
        elif self._state == "navigating":
            state = "run"
        else:
            state = "idle"
        if in_mission:
            src, dst, path = self._mission_from, self._mission_to, self._mission_path
        else:
            src, dst, path = self._last_arrived, "", []
        payload = {
            "amrId": str(self.robot_id),
            "ts": self._server_time_iso(),
            "x": x,
            "y": y,
            "theta": theta,
            "state": state,
            "from": src,
            "to": dst,
            "path": path,
        }
        if not self.mqtt.is_connected():
            self.get_logger().warn("MQTT 미연결, 상태 발행 건너뜀", throttle_duration_sec=30.0)
            return
        self.mqtt.publish(self.status_topic, json.dumps(payload, ensure_ascii=False), qos=1)

    def destroy_node(self):
        self._stop_event.set()
        self.mqtt.loop_stop()
        self.mqtt.disconnect()
        super().destroy_node()


def main():
    rclpy.init()
    node = AmrMqttBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # SIGTERM 으로 컨텍스트가 먼저 닫히면 spin 이 RCLError 를 낸다.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
