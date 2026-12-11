"""기존 순찰 단계의 이동과 회전을 Nav2 액션으로 실행한다."""

import math
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose, Spin
import rclpy
from rclpy.action import ActionClient
from std_srvs.srv import Trigger


class NavigationFailure(RuntimeError):
    """Nav2가 종료한 목표가 성공 상태에 도달하지 않았다."""


class Nav2Patrol:
    def __init__(self, node):
        self.node = node
        self.navigate = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.spin = ActionClient(node, Spin, '/spin')
        self.lifecycle = node.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
        self.active = None
        self.pending = None

    def wait_until_active(self, pump, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        request = None
        while time.monotonic() < deadline:
            pump(.1)
            if not (self.navigate.server_is_ready() and self.spin.server_is_ready()
                    and self.lifecycle.service_is_ready()):
                continue
            if request is None:
                request = self.lifecycle.call_async(Trigger.Request())
            elif request.done():
                if request.result().success:
                    return
                request = None
        raise TimeoutError('Nav2 액션 서버가 활성화되지 않았습니다')

    def begin(self, stage, pose, alignment, result):
        if stage['kind'] == 'turn':
            delta = stage['yaw'] - pose[2]
            goal = Spin.Goal()
            goal.target_yaw = math.atan2(math.sin(delta), math.cos(delta))
            goal.time_allowance.sec = 30
            self.pending = self.spin.send_goal_async(goal)
            result['nav2_goal'] = dict(action='spin', radians=goal.target_yaw)
        else:
            ax, ay, yaw = alignment
            x, y = stage['x'], stage['y']
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.node.get_clock().now().to_msg()
            goal.pose.pose.position.x = ax + math.cos(yaw) * x - math.sin(yaw) * y
            goal.pose.pose.position.y = ay + math.sin(yaw) * x + math.cos(yaw) * y
            heading = stage['yaw'] + yaw
            goal.pose.pose.orientation.z = math.sin(heading / 2)
            goal.pose.pose.orientation.w = math.cos(heading / 2)
            self.pending = self.navigate.send_goal_async(goal)
            result['nav2_goal'] = dict(action='navigate_to_pose', frame='map',
                                       x=goal.pose.pose.position.x, y=goal.pose.pose.position.y,
                                       yaw=heading)
        self.result = None

    def finished(self, result):
        if self.result is None:
            if not self.pending.done():
                return False
            self.active = self.pending.result()
            self.pending = None
            if not self.active.accepted:
                self.active = None
                raise NavigationFailure('Nav2가 목표를 거부했습니다')
            self.result = self.active.get_result_async()
        if not self.result.done():
            return False
        status = self.result.result().status
        self.active = None
        result['nav2_status'] = status
        if status != GoalStatus.STATUS_SUCCEEDED:
            raise NavigationFailure(f'Nav2 주행 실패 (action status={status})')
        return True

    def cancel(self):
        if self.active is None and self.pending is not None:
            rclpy.spin_until_future_complete(self.node, self.pending, timeout_sec=1.)
            if self.pending.done() and self.pending.result().accepted:
                self.active = self.pending.result()
        if self.active is not None:
            cancel = self.active.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=1.)

    def cancel_and_wait(self, pump, timeout_sec=8):
        """이전 액션의 종료를 확인한 후에만 다음 이동을 허용한다."""
        deadline = time.monotonic() + timeout_sec
        if self.pending is not None:
            while not self.pending.done() and time.monotonic() < deadline:
                pump(.05)
            if not self.pending.done():
                raise TimeoutError('Nav2 목표 접수 응답을 확인하지 못했습니다')
            self.active = self.pending.result()
            self.pending = None
            if not self.active.accepted:
                self.active = None
                return
        if self.active is None:
            return
        result = self.result if self.result is not None else self.active.get_result_async()
        self.active.cancel_goal_async()
        while not result.done() and time.monotonic() < deadline:
            pump(.05)
        if not result.done():
            raise TimeoutError('Nav2 목표 취소 후 동작 종료를 확인하지 못했습니다')
        self.active = None
