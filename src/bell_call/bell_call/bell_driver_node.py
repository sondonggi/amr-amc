#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
bell_driver_node

USB로 연결된 Syscall RF 벨 수신기에서 신호를 읽어, Bell ID를 스테이션 이름으로
매핑한 뒤 /bell_event (std_msgs/String) 로 발행한다.

  /bell_event payload:
    "call:<station>"   - 호출 버튼(0F/03)
    "clear:<station>"  - 해제 버튼(07)

프로토콜 유지를 위해 A501->C501, A505->C505 ACK를 자동 응답한다.
USB를 뽑았다 꽂아도 자동 재연결한다.

매핑은 bell_map.yaml 의 `bells:` 섹션(ID(hex) -> 스테이션 이름)에서 읽는다.
이 파일은 나중에 HMI에서 편집할 수 있도록 단순한 dict 구조로 둔다.
"""

import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String

from bell_call import serial_io as sio


def _default_bell_map_path() -> str:
    try:
        share = get_package_share_directory("bell_call")
        return os.path.join(share, "config", "bell_map.yaml")
    except Exception:
        return ""


class BellDriverNode(Node):
    def __init__(self):
        super().__init__("bell_driver")

        self.declare_parameter("port", "")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("rtscts", False)
        self.declare_parameter("bell_map_file", _default_bell_map_path())
        self.declare_parameter("dedup_window_sec", 5.0)
        self.declare_parameter("reconnect_period_sec", 3.0)
        self.declare_parameter("poll_hz", 25.0)

        self.port = self.get_parameter("port").value
        self.baud = int(self.get_parameter("baud").value)
        self.rtscts = bool(self.get_parameter("rtscts").value)
        self.bell_map_file = self.get_parameter("bell_map_file").value
        self.dedup_window = float(self.get_parameter("dedup_window_sec").value)
        self.reconnect_period = float(self.get_parameter("reconnect_period_sec").value)
        poll_hz = float(self.get_parameter("poll_hz").value)

        self.bell_map = self._load_bell_map(self.bell_map_file)
        self.get_logger().info(f"벨 매핑 {len(self.bell_map)}건 로드: {self.bell_map}")

        self.event_pub = self.create_publisher(String, "bell_event", 10)

        self.serial = sio.BellSerial(
            port=self.port, baud=self.baud, rtscts=self.rtscts,
            log=self.get_logger().info,
        )
        self.serial.connect()

        self._last_seen = {}      # (id, action) -> 마지막 처리 시각 (중복 제거)
        self._last_reconnect = 0.0

        self.create_timer(1.0 / max(poll_hz, 1.0), self._on_timer)
        self.get_logger().info("bell_driver 시작. /bell_event 로 호출 발행.")

    def _load_bell_map(self, path: str) -> dict:
        if not path or not os.path.exists(path):
            self.get_logger().warn(f"bell_map 파일 없음: {path} (매핑 비어있음)")
            return {}
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            bells = data.get("bells", {}) or {}
            # 키를 대문자 hex 문자열로 정규화
            return {str(k).upper().replace(" ", ""): str(v) for k, v in bells.items()}
        except Exception as e:
            self.get_logger().error(f"bell_map 로드 실패: {e}")
            return {}

    def _on_timer(self):
        now = self._now()

        if not self.serial.is_open():
            if now - self._last_reconnect >= self.reconnect_period:
                self._last_reconnect = now
                if self.serial.connect():
                    self.get_logger().info("수신기 재연결 성공")
            return

        for pkt in self.serial.poll():
            if sio.checksum(pkt[:-1]) != pkt[-1]:
                self.get_logger().warn(f"체크섬 오류 무시: {sio.hexstr(pkt)}")
                continue
            opt = sio.option_of(pkt)
            if opt == sio.OPT_A501:
                self.serial.write(sio.build_c501())     # 연결유지 응답 (미응답시 리셋)
            elif opt == sio.OPT_A505:
                self.serial.write(sio.build_ack())       # C505 ACK
                self._handle_bell(pkt, now)
            # A511 등은 무시

    def _handle_bell(self, pkt: bytes, now: float):
        info = sio.parse_a505(pkt)
        bell_id = info["id"]
        button = info["button"]

        if button in sio.BUTTON_CALL:
            action = "call"
        elif button in sio.BUTTON_CLEAR:
            action = "clear"
        else:
            self.get_logger().warn(f"알 수 없는 버튼 0x{button:02X} (ID {bell_id})")
            return

        # 버스트(같은 신호 반복) 중복 제거
        key = (bell_id, action)
        last = self._last_seen.get(key, -1e9)
        if now - last < self.dedup_window:
            return
        self._last_seen[key] = now

        station = self.bell_map.get(bell_id)
        if station is None:
            self.get_logger().warn(
                f"매핑 안 된 벨 ID: {bell_id} (bell_map.yaml 에 추가 필요)")
            return

        msg = String()
        msg.data = f"{action}:{station}"
        self.event_pub.publish(msg)
        self.get_logger().info(
            f"벨 {action.upper()} -> 스테이션 '{station}' (ID {bell_id})")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def destroy_node(self):
        try:
            self.serial.close()
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BellDriverNode()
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
