"""상위 미션과 콜 우선 처리 (source /opt/ros/humble/setup.bash 뒤 pytest).

navi 대신 콜백을 직접 부르고, 시계는 가짜로 돌린다.
"""
import json
import sys
from pathlib import Path

import pytest
import rclpy
from std_msgs.msg import Bool, Empty, Int32, String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bell_call import call_manager_node as cm  # noqa: E402

A = ['A', 'A2', 'T1']
B = ['B', 'T2']
GRAPH = {
    'sequences': {'A': A, 'B': B, 'C': ['C', 'T1']},
    'sequence_numbers': {'A': 7, 'B': 3, 'GONE': 9},
}


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Robot:
    def __init__(self):
        self.now = 1000.0
        self.goals, self.cancels, self.calls = [], 0, []
        n = self.node = cm.CallManagerNode()
        n._now = lambda: self.now
        n.goal_pub.publish = lambda m: self.goals.append(m.data)
        n.nav_cancel_pub.publish = lambda m: setattr(self, 'cancels', self.cancels + 1)
        n.call_status_pub.publish = lambda m: self.calls.append(json.loads(m.data))
        n._on_localization_ready(Bool(data=True))

    def nav(self, *states):
        for state in states:
            self.node._on_nav_state(String(data=state))

    def arrive(self):
        self.nav('navigating', 'arrived')

    def bus(self, number):
        self.node._on_bus_mission(Int32(data=number))

    def bell(self, station):
        self.node._on_bell_event(String(data=f'call:{station}'))

    def done(self):
        self.node._on_call_complete(String(data=''))

    def tick(self, seconds):
        for i in range(round(seconds * 10)):
            self.now += 0.1
            self.node._preempt_tick()
            if i % 5 == 4:
                self.node._housekeeping()

    def canceled_by_navi(self):
        """navi 가 취소를 처리하고, 콜 미션을 시작할 때까지."""
        self.nav('canceled', 'idle')
        self.tick(1.0)

    @property
    def running(self):
        n = self.node
        return (n._mission_source, n._mission) if n._mission else None


@pytest.fixture
def robot(tmp_path, monkeypatch):
    graph = tmp_path / 'graph.json'
    graph.write_text(json.dumps(GRAPH), encoding='utf-8')
    monkeypatch.setenv('HERO_LOCAL_GRAPH', str(graph))
    monkeypatch.setenv('HERO_CALL_DISPATCH', str(tmp_path / 'dispatch.json'))
    r = Robot()
    r.graph = graph
    yield r
    r.node.destroy_node()


def test_bus_runs_whole_sequence_without_complete_button(robot):
    robot.bus(7)
    for _ in A:
        robot.arrive()
    assert robot.goals == A
    assert robot.running is None and robot.node.state == cm.ST_IDLE
    robot.bus(3)
    assert robot.running == ('bus', 'B')


def test_bus_is_not_reported_as_call(robot):
    robot.bus(7)
    robot.arrive()
    robot.tick(1)
    assert all(c['calls'] == [] and c['event'] is None for c in robot.calls)


def test_number_change_in_hmi_is_applied_without_restart(robot):
    robot.graph.write_text(json.dumps(dict(GRAPH, sequence_numbers={'C': 5})), encoding='utf-8')
    robot.bus(7)
    assert robot.running is None
    robot.bus(5)
    assert robot.running == ('bus', 'C')


@pytest.mark.parametrize('number', [1, 9])      # 없는 번호 / 시퀀스가 없는 스테이션의 번호
def test_unknown_number_ignored(robot, number):
    robot.bus(number)
    assert robot.goals == []


def test_duplicate_number_uses_first(robot):
    robot.graph.write_text(
        json.dumps(dict(GRAPH, sequence_numbers={'B': 7, 'A': 7})), encoding='utf-8')
    robot.bus(7)
    assert robot.running == ('bus', 'B')


def test_bus_during_bus_keeps_only_latest(robot):
    robot.bus(7)
    robot.bus(7)                                # 같은 번호 반복은 무시
    assert robot.node._bus_waiting is None
    robot.graph.write_text(
        json.dumps(dict(GRAPH, sequence_numbers={'A': 7, 'B': 3, 'C': 5})), encoding='utf-8')
    robot.bus(3)
    robot.bus(5)
    assert robot.goals == ['A']
    for _ in A:
        robot.arrive()
    assert robot.running == ('bus', 'C')
    robot.arrive(), robot.arrive()
    assert robot.running is None                # 3 은 덮어써서 돌지 않는다


def test_call_preempts_bus_then_bus_resumes_after_home(robot):
    robot.bus(7)
    robot.bus(3)
    robot.arrive()
    robot.nav('navigating')
    robot.bell('C')
    assert robot.cancels == 1 and robot.goals == ['A', 'A2']
    robot.canceled_by_navi()
    assert robot.running == ('call', 'C') and robot.goals[-1] == 'C'

    robot.bus(7)                                # 콜 이동 중
    robot.arrive()
    robot.bus(7)                                # 콜 작업완료 대기 중
    assert robot.node.state == cm.ST_SERVING
    robot.tick(60)
    assert robot.goals[-1] == 'C'               # 콜은 작업완료가 필요하다
    robot.done()
    robot.bus(7)                                # home 으로 가는 중
    robot.arrive()
    assert robot.running is None and robot.goals[-1] == 'T1'
    robot.bus(3)
    assert robot.running == ('bus', 'B')
    types = [c['event']['type'] for c in robot.calls if c['event']]
    assert types == ['canceled', 'requested', 'started', 'arrived', 'stepDone', 'completed']
    canceled = next(c['event'] for c in robot.calls if c['event'] and c['event']['type'] == 'canceled')
    assert canceled['callId'] == '7'


def test_bell_preempt_reports_bus_canceled_with_sequence_number(robot):
    robot.bus(7)
    robot.nav('navigating')
    robot.calls.clear()
    robot.bell('C')
    assert robot.calls[0]['event'] == {'type': 'canceled', 'callId': '7', 'station': 'A'}
    assert [c['station'] for c in robot.calls[0]['calls']] == ['C']
    assert robot.calls[1]['event']['type'] == 'requested'
    assert robot.calls[1]['event']['station'] == 'C'
    assert robot.calls[1]['calls'][0]['station'] == 'C'


def test_goal_waits_for_navi_cancel_guard(robot):
    robot.bus(7)
    robot.nav('navigating')
    robot.bell('B')
    robot.tick(2)
    assert robot.goals == ['A']                 # 취소 확인 전에는 보내지 않는다
    robot.nav('canceled', 'idle')
    robot.tick(0.6)
    assert robot.goals == ['A']                 # navi 는 취소 후 0.5초 안의 goal 을 버린다
    robot.tick(0.4)
    assert robot.goals == ['A', 'B']


def test_lost_cancel_is_sent_again(robot):
    robot.bus(7)
    robot.nav('navigating')
    robot.bell('B')
    robot.tick(3.2)
    assert robot.cancels == 2 and robot.goals == ['A']
    robot.canceled_by_navi()
    assert robot.running == ('call', 'B')


@pytest.mark.parametrize('late', ['arrived', 'failed', 'navigating'])
def test_late_bus_state_is_not_taken_as_call_state(robot, late):
    robot.bus(7)
    robot.nav('navigating')
    robot.bell('B')
    robot.nav(late, 'canceled', 'idle')
    robot.tick(1)
    assert robot.running == ('call', 'B')
    assert robot.node.state == cm.ST_NAVIGATING and robot.node._seq_index == 0


def test_call_for_same_sequence_and_node_as_bus(robot):
    robot.bus(7)
    robot.nav('navigating')
    robot.bell('A')
    robot.canceled_by_navi()
    assert robot.running == ('call', 'A')
    robot.arrive()
    assert robot.node.state == cm.ST_SERVING


def test_several_calls_during_preempt_keep_order(robot):
    robot.bus(7)
    robot.nav('navigating')
    robot.bell('B')
    robot.bell('C')
    robot.bell('B')
    assert robot.cancels == 1
    robot.canceled_by_navi()
    assert robot.running == ('call', 'B') and robot.node.queue == ['C']


def test_manual_select_mode_still_preempts(robot):
    robot.node._on_auto_dispatch(Bool(data=False))
    robot.bus(7)
    robot.nav('navigating')
    robot.bell('B')
    robot.bell('C')
    robot.canceled_by_navi()
    assert robot.running == ('call', 'B')
    robot.arrive(), robot.done(), robot.arrive()
    assert robot.running is None and robot.node.queue == ['C']
    robot.bus(7)                                # 고르기를 기다리는 콜이 있으면 시작하지 않는다
    assert robot.running is None


@pytest.mark.parametrize('cancel', ['navi', 'all', 'station'])
def test_operator_cancel_drops_waiting_bus_too(robot, cancel):
    robot.bus(7)
    robot.bus(3)
    robot.nav('navigating')
    if cancel != 'navi':
        robot.node._on_call_cancel(String(data='all' if cancel == 'all' else 'A'))
    robot.nav('canceled', 'idle')
    robot.tick(5)
    assert robot.running is None and robot.goals == ['A']
    robot.bus(3)
    assert robot.running == ('bus', 'B')


def test_cancel_all_during_preempt(robot):
    robot.bus(7)
    robot.nav('navigating')
    robot.bell('B')
    robot.node._on_call_cancel(String(data='all'))
    robot.canceled_by_navi()
    assert robot.running is None and robot.goals == ['A']


def test_bus_failure_is_dropped_until_reset(robot):
    robot.bus(7)
    for _ in range(3):
        robot.nav('navigating', 'failed')
        robot.tick(1.5)
    assert robot.goals == ['A'] * 3
    assert robot.running is None and robot.node.queue == []
    robot.bus(7)
    assert robot.running is None
    robot.nav('idle')
    robot.bus(7)
    assert robot.running == ('bus', 'A')


def lose_position(robot):
    robot.bell('A')
    robot.nav('navigating')
    robot.node._on_localization_ready(Bool(data=False))
    robot.nav('failed')
    robot.tick(30)
    assert robot.goals == ['A'] and robot.running == ('call', 'A')


def test_mission_continues_after_localization_recovers(robot):
    lose_position(robot)
    robot.nav('failed')
    robot.node._on_localization_ready(Bool(data=True))
    robot.nav('idle')
    robot.tick(2)
    assert robot.goals == ['A', 'A'] and robot.node.retries == 0
    robot.arrive()
    assert robot.node.state == cm.ST_SERVING


@pytest.mark.parametrize('how', ['navi', 'all', 'manual'])
def test_cancel_while_lost_does_not_restart(robot, how):
    lose_position(robot)
    if how == 'navi':
        robot.node._on_navigation_cancel(Empty())
        robot.nav('idle')
    elif how == 'all':
        robot.node._on_call_cancel(String(data='all'))
        robot.nav('idle')
    else:
        robot.node._on_goal_node(String(data='T2'))
    robot.node._on_localization_ready(Bool(data=True))
    robot.tick(10)
    assert robot.goals == ['A'] and robot.running is None


def test_bus_not_started_when_robot_is_not_free(robot):
    n = robot.node
    n._estops['emergency_stop'] = True
    robot.bus(7)
    n._estops['emergency_stop'] = False
    n._on_drive_mode(String(data='manual'))
    robot.bus(7)
    n._on_drive_mode(String(data='auto'))
    n._on_localization_ready(Bool(data=False))
    robot.bus(7)
    n._on_localization_ready(Bool(data=True))
    n._on_goal_node(String(data='T2'))          # HMI 수동 목적지
    robot.bus(7)
    robot.nav('navigating')
    robot.bus(7)
    assert robot.goals == []
    robot.nav('arrived')
    robot.bus(7)
    assert robot.goals == ['A']


def test_call_waits_for_operator_resume(robot):
    robot.bus(7)
    robot.nav('navigating')
    robot.node._on_resume_pending(Bool(data=True))
    robot.bell('B')
    robot.tick(10)
    assert robot.cancels == 0 and robot.running == ('bus', 'A')
    robot.node._on_resume_pending(Bool(data=False))
    assert robot.cancels == 1
    robot.canceled_by_navi()
    assert robot.running == ('call', 'B')


def test_call_flow_without_bus_is_unchanged(robot):
    robot.bell('A')
    robot.bell('B')
    for i, _ in enumerate(A):
        robot.arrive()
        if i < len(A) - 1:
            assert robot.node.state == cm.ST_SERVING
            robot.done()
    assert robot.running == ('call', 'B') and robot.cancels == 0
    assert robot.goals == A + ['B']
