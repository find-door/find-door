"""순찰 목표의 좌표 변환과 실패 응답 처리를 검사한다."""

from concurrent.futures import Future
import math
from types import SimpleNamespace as Namespace

import pytest

pytest.importorskip('nav2_msgs.action')
pytest.importorskip('rclpy')
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
import nav2_patrol


def completed(value):
    future = Future()
    future.set_result(value)
    return future


@pytest.fixture
def patrol(monkeypatch):
    class Action:
        def __init__(self, node, action_type, name):
            self.goal = None
            self.response = Namespace(accepted=False)

        def send_goal_async(self, goal):
            self.goal = goal
            return completed(self.response)

    monkeypatch.setattr(nav2_patrol, 'ActionClient', Action)
    clock = Namespace(now=lambda: Namespace(to_msg=lambda: Time(sec=9)))
    node = Namespace(get_clock=lambda: clock, create_client=lambda *_: None)
    return nav2_patrol.Nav2Patrol(node)


def test_move_goal_uses_map_from_odom_alignment(patrol):
    result = {}
    patrol.begin(dict(kind='move', x=1., y=2., yaw=0.), (0., 0., 0.),
                 (4., 7., math.pi / 2), result)

    goal = patrol.navigate.goal.pose
    assert goal.header.frame_id == 'map' and goal.header.stamp.sec == 9
    assert (goal.pose.position.x, goal.pose.position.y) == pytest.approx((2., 8.))
    assert (goal.pose.orientation.z, goal.pose.orientation.w) == pytest.approx(
        (math.sqrt(.5), math.sqrt(.5)))


def test_turn_uses_shortest_relative_angle(patrol):
    result = {}
    patrol.begin(dict(kind='turn', yaw=-3.), (0., 0., 3.), (0., 0., 0.), result)
    assert patrol.spin.goal.target_yaw == pytest.approx(2 * math.pi - 6.)
    assert patrol.navigate.goal is None


def test_action_rejection_stops_patrol(patrol):
    result = {}
    patrol.begin(dict(kind='turn', yaw=1.), (0., 0., 0.), (0., 0., 0.), result)
    with pytest.raises(RuntimeError, match='목표를 거부'):
        patrol.finished(result)


@pytest.mark.parametrize('status', [GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED])
def test_only_succeeded_action_completes_stage(patrol, status):
    result = {}
    patrol.spin.response = Namespace(
        accepted=True, get_result_async=lambda: completed(Namespace(status=status)))
    patrol.begin(dict(kind='turn', yaw=1.), (0., 0., 0.), (0., 0., 0.), result)

    if status == GoalStatus.STATUS_SUCCEEDED:
        assert patrol.finished(result)
    else:
        with pytest.raises(RuntimeError, match='Nav2 주행 실패'):
            patrol.finished(result)
    assert result['nav2_status'] == status
    assert patrol.active is None
