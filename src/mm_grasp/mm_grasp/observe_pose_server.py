"""ObservePose for a stationary Gazebo base."""

import math
import signal
import threading
import time

import rclpy
from project_interfaces.action import ObservePose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from mm_grasp.move_to_pose import MoveItTest, POSES, run_pose


class Server(Node):

    def __init__(self):
        super().__init__('observe_pose_server')

        self.busy = threading.Lock()
        self.closing = threading.Event()
        self.fault = False

        self.enabled = self.declare_parameter(
            'execute', False
        ).value

        self.timeout = self.declare_parameter(
            'goal_timeout_sec', 180.0
        ).value

        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('Invalid goal_timeout_sec')

        self.motion = MoveItTest('observe_pose_motion')
        self.action = ActionServer(
            self,
            ObservePose,
            '/arm/observe_pose',
            execute_callback=self.run,
            goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup()
        )

        self.get_logger().info(
            f'ObservePose ready, execute={self.enabled}'
        )

    def accept(self, goal):

        if (
            not self.enabled
            or not self.get_parameter('use_sim_time').value
            or self.fault
            or self.closing.is_set()
            or goal.pose_name not in ('far', 'near', 'pre_grasp')
            or not self.busy.acquire(blocking=False)
        ):
            return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def run(self, handle):

        end = time.monotonic() + self.timeout

        result = ObservePose.Result(
            success=False,
            error_code='UNKNOWN'
        )

        arm = None

        def guard():

            if handle.is_cancel_requested or self.closing.is_set():
                raise RuntimeError('ObservePose interrupted')

            if time.monotonic() >= end:
                raise TimeoutError('ObservePose timeout')

        try:
            try:
                guard()

                arm = self.motion
                arm.guard = guard
                arm._goal_future = None
                arm._goal_handle = None
                arm._result_future = None
                arm.positions = None
                arm.received_at = 0.0

                arm.target_name = handle.request.pose_name
                arm.target = list(POSES[arm.target_name])
                arm.do_execute = True

                run_pose(arm, confirm=False)

                # 추가 관절 상태 확인
                for _ in range(2):

                    q = arm.read_joints()

                    if max(
                        abs(x - y)
                        for x, y in zip(q, arm.target)
                    ) >= 0.02:
                        raise RuntimeError('Pose not stable')

                guard()

                result.success = True
                result.error_code = ''

            except Exception as exc:

                self.get_logger().error(str(exc))

                if arm is not None and not arm.cancel_pending_execution():

                    self.fault = True

                    self.get_logger().error(
                        'Pause Gazebo. Further goals blocked.'
                    )

            if handle.is_cancel_requested and not self.fault:

                result.success = False
                result.error_code = 'UNKNOWN'
                handle.canceled()

            elif result.success:
                handle.succeed()

            else:
                handle.abort()

            return result

        finally:

            self.motion.guard = lambda: None

            self.busy.release()


def main(args=None):

    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = Server()

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: node.closing.set())

    try:

        while rclpy.ok() and (
            not node.closing.is_set() or node.busy.locked()
        ):
            executor.spin_once(timeout_sec=0.1)

    finally:

        executor.shutdown()
        node.action.destroy()
        node.motion.execute_client.destroy()
        node.motion.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
