"""위치가 튀는 동안 navi 가 미션을 실패시키지 않는지 (source /opt/ros/humble/setup.bash 뒤 pytest)."""
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from action_msgs.msg import GoalStatus

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts' / 'scripts'))
import navi  # noqa: E402

CLASS = next(
    c for c in vars(navi).values()
    if isinstance(c, type) and '_follow_segment' in vars(c)
)


class Stub:
    """_follow_segment 가 쓰는 것만 갖춘 가짜 navi."""

    def __init__(self):
        self._localization_paused = False
        self._cancel_requested = False
        self._obstacle_blocked = self._operator_hold = False
        self.pose_ok = True
        self.built_while_lost = False
        self.states = []
        self._publish_zero_cmd_vel = self._publish_route_path = lambda *a: None
        self._begin_speed_ramp = lambda: None
        self.get_logger = MagicMock()

    def _set_state(self, state, message):
        self.states.append(state)

    def _build_segment_path(self, nodes, yaw):
        self.built_while_lost |= self._localization_paused
        return (SimpleNamespace(poses=[]), 'ok') if self.pose_ok else (None, 'off_edge')

    def _follow_path_once(self, *args):
        return GoalStatus.STATUS_SUCCEEDED

    def _wait_localization(self, name, deadline):
        return CLASS._wait_localization(self, name, deadline)

    def run(self):
        return CLASS._follow_segment(
            self, [SimpleNamespace(name='N')], 'N', time.time() + 60, None, 0, 1)[0]


@pytest.fixture
def stub(monkeypatch):
    monkeypatch.setattr(navi.rclpy, 'ok', lambda: True)
    return Stub()


def later(delay, **values):
    threading.Timer(delay, lambda: [setattr(*v) for v in values.pop('sets')]).start()


def test_waits_while_lost_then_continues(stub):
    stub._localization_paused, stub.pose_ok = True, False
    later(0.5, sets=[(stub, 'pose_ok', True), (stub, '_localization_paused', False)])
    assert stub.run() is True
    assert not stub.built_while_lost and 'failed' not in stub.states


def test_jump_seen_before_lost_is_reported(stub):
    stub.pose_ok = False
    later(0.5, sets=[(stub, '_localization_paused', True)])
    later(4.0, sets=[(stub, 'pose_ok', True), (stub, '_localization_paused', False)])
    assert stub.run() is True
    assert 'failed' not in stub.states


def test_really_off_path_still_fails(stub):
    stub.pose_ok = False
    started = time.time()
    assert stub.run() is None
    assert stub.states[-1] == 'failed'
    assert time.time() - started >= navi.OFF_EDGE_CONFIRM_SEC


def test_cancel_while_lost(stub):
    stub._localization_paused = True
    later(0.3, sets=[(stub, '_cancel_requested', True)])
    assert stub.run() is not True
    assert 'failed' not in stub.states
