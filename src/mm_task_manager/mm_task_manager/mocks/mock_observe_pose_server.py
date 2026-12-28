"""시험용 /arm/observe_pose 서버 (project_interfaces/action/ObservePose). 팔을 움직이지 않는다.

results: 호출마다 결과 (리스트, 다 쓰면 마지막 값을 계속 사용)
  success   duration_sec(기본 0.5 s, wall time) 뒤 success true
  hang      끝나지 않음 (취소는 받아들임)
  reject    목표 거부
  그 외     duration_sec 뒤 success false, error_code = 그 문자열 (예: UNKNOWN)
pose_name이 POSE_NAMES(far, near, pre_grasp)가 아니면 항상 목표를 거부한다.
받은 목표는 goal_log_path(CSV: call, pose_name)에 남긴다.
"""

import time

from project_interfaces.action import ObservePose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from mm_task_manager.mocks.mock_align_server import _open_log
from mm_task_manager.observe_pose_client import POSE_NAMES
from mm_task_manager.run import run


class MockObservePoseServer(Node):

    def __init__(self):
        super().__init__('mock_observe_pose_server')
        self.results = list(self.declare_parameter('results', ['success']).value)
        self.duration = self.declare_parameter('duration_sec', 0.5).value
        self.goal_log = _open_log(self.declare_parameter('goal_log_path', '').value,
                                  'call,pose_name\n')
        self.calls = 0
        self.closing = False
        self.server = ActionServer(
            self, ObservePose, '/arm/observe_pose',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f'results {self.results}, duration {self.duration:.1f} s')

    def _on_goal(self, goal):
        self.calls += 1
        self.get_logger().info(f'observe_pose #{self.calls}: {goal.pose_name}')
        if self.goal_log is not None:
            self.goal_log.write(f'{self.calls},{goal.pose_name}\n')
            self.goal_log.flush()
        if goal.pose_name not in POSE_NAMES:
            self.get_logger().warn(f'unknown pose_name {goal.pose_name!r}, rejected')
            return GoalResponse.REJECT
        return GoalResponse.REJECT if self._mode() == 'reject' else GoalResponse.ACCEPT

    def _mode(self):
        return self.results[min(self.calls, len(self.results)) - 1]

    def _execute(self, goal_handle):
        mode = self._mode()
        start = time.monotonic()
        result = ObservePose.Result()
        while not self.closing and (mode == 'hang'
                                    or time.monotonic() - start < self.duration):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return result
            time.sleep(0.05)
        result.success = mode == 'success'
        result.error_code = '' if result.success else mode
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        self.get_logger().info(f'finished ({goal_handle.request.pose_name}, {mode})')
        return result


def main(args=None):
    run(MockObservePoseServer, args, multithreaded=True,
        on_exit=lambda n: setattr(n, 'closing', True))
