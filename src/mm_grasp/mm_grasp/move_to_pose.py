"""Manual MoveIt2/Gazebo pose test; not an ObservePose or Grasp server.

Collision checks remain position-linear samples, not continuous validation of
controller spline interpolation. Use only in a stationary supervised scene.
"""

import math
import signal
import time
import rclpy

from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from std_msgs.msg import String
from action_msgs.msg import GoalStatus
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import (
    GetMotionPlan,
    GetStateValidity,
    GetPlanningScene,
)
from moveit_msgs.msg import Constraints, JointConstraint


JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]

POSES = {
    "home": [0.0, 0.0, 0.0, 0.0, 0.0],
    "far": [0.0, 0.0, -1.1464, -0.8237, 0.0],
    "near": [
        0.0, -0.008482, -1.282087,
        -1.299052, -0.000157
    ],
    "pre_grasp": [
        0.0, -0.636802, -0.959445,
        -1.190737, -0.000157
    ],
}


class MoveItTest(Node):

    def __init__(self, name="move_to_pose", guard=None):
        super().__init__(name)
        self.guard = guard or (lambda: None)

        self.declare_parameter("pose_name", "far")
        self.declare_parameter("execute", False)
        # Wall-clock watchdogs; deliberately independent of paused /clock.
        self.declare_parameter("execution_timeout_sec", 240.0)
        self.declare_parameter("cancel_timeout_sec", 10.0)
        self._goal_future = None
        self._goal_handle = None
        self._result_future = None
        self.execution_timeout = float(
            self.get_parameter("execution_timeout_sec").value
        )
        self.cancel_timeout = float(
            self.get_parameter("cancel_timeout_sec").value
        )
        for value in (self.execution_timeout, self.cancel_timeout):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError("Timeout parameters must be finite and positive")

        self.target_name = str(
            self.get_parameter("pose_name").value
        )

        if self.target_name not in POSES:
            raise ValueError(
                f"지원하지 않는 자세: {self.target_name}. "
                f"선택 가능: {list(POSES)}"
            )

        self.target = list(POSES[self.target_name])

        self.do_execute = bool(
            self.get_parameter("execute").value
        )

        self.positions = None
        self.received_at = 0.0

        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_callback,
            qos_profile_sensor_data,
        )

        self.plan_client = self.create_client(
            GetMotionPlan, "/plan_kinematic_path"
        )

        self.valid_client = self.create_client(
            GetStateValidity, "/check_state_validity"
        )

        self.scene_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )

        self.execute_client = ActionClient(
            self,
            ExecuteTrajectory,
            "/execute_trajectory",
        )

        self.stop_event_pub = self.create_publisher(
            String, "/trajectory_execution_event", 10
        )

    def joint_callback(self, msg):
        if len(msg.name) != len(msg.position):
            return
        if len(set(msg.name)) != len(msg.name):
            return
        mapping = dict(zip(msg.name, msg.position))
        if not all(j in mapping for j in JOINTS):
            return
        positions = [float(mapping[j]) for j in JOINTS]
        if not all(math.isfinite(value) for value in positions):
            return
        self.positions = positions
        self.received_at = time.monotonic()

    def wait_response(self, future, timeout_sec):
        end = time.monotonic() + timeout_sec
        while not future.done() and not future.cancelled():
            self.guard()
            left = end - time.monotonic()
            if left <= 0:
                break
            rclpy.spin_once(self, timeout_sec=min(0.05, left))
        self.guard()

    def call(self, client, request):
        self.guard()
        future = client.call_async(request)

        self.wait_response(
            future, timeout_sec=30.0
        )

        if not future.done():
            raise RuntimeError("Service timeout")

        if future.exception() is not None:
            raise RuntimeError(str(future.exception()))

        result = future.result()

        if result is None:
            raise RuntimeError("Empty response")

        return result

    def read_joints(self):
        start = time.monotonic()

        while time.monotonic() - start < 10.0:
            self.guard()
            rclpy.spin_once(self, timeout_sec=0.05)

            if self.positions is not None and self.received_at >= start:
                return list(self.positions)

        raise RuntimeError("Fresh joint states not received")

    def check_state(self, angles):
        req = GetStateValidity.Request()

        req.group_name = "dofbot_arm"
        req.robot_state.is_diff = True
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = angles

        return self.call(self.valid_client, req)

    def check_floor(self):
        req = GetPlanningScene.Request()
        req.components.components = 16

        scene = self.call(self.scene_client, req).scene

        floor = next(
            (
                obj for obj in scene.world.collision_objects
                if obj.id == "test_floor"
            ),
            None,
        )

        if floor is None:
            raise RuntimeError("test_floor missing")

        if floor.header.frame_id != "base_footprint":
            raise RuntimeError("Unexpected floor frame")

        if not floor.primitives:
            raise RuntimeError("Floor geometry missing")

        print("FLOOR: REGISTERED")

    def plan(self, current):
        req = GetMotionPlan.Request()
        motion = req.motion_plan_request

        motion.group_name = "dofbot_arm"
        motion.pipeline_id = "ompl"

        motion.allowed_planning_time = 10.0
        motion.num_planning_attempts = 5

        motion.max_velocity_scaling_factor = 0.1
        motion.max_acceleration_scaling_factor = 0.1

        motion.start_state.is_diff = True
        motion.start_state.joint_state.name = JOINTS
        motion.start_state.joint_state.position = current

        goal = Constraints()

        for name, angle in zip(JOINTS, self.target):
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = angle
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0

            goal.joint_constraints.append(constraint)

        motion.goal_constraints = [goal]

        response = self.call(
            self.plan_client, req
        ).motion_plan_response

        if response.error_code.val != 1:
            raise RuntimeError(
                f"Planning failed: {response.error_code.val}"
            )

        trajectory = response.trajectory.joint_trajectory

        if not trajectory.points:
            raise RuntimeError("Empty trajectory")

        if set(trajectory.joint_names) != set(JOINTS):
            raise RuntimeError("Unexpected trajectory joints")

        if len(trajectory.joint_names) != len(JOINTS):
            raise RuntimeError("Duplicate trajectory joints")

        duration = trajectory.points[-1].time_from_start
        duration_sec = duration.sec + duration.nanosec * 1e-9

        if duration_sec <= 0:
            raise RuntimeError("Invalid trajectory duration")

        print("\nPLANNING SUCCESS")
        print("Trajectory points:", len(trajectory.points))
        print("Duration:", round(duration_sec, 3), "sim seconds")

        return response.trajectory

    def validate_path(self, robot_trajectory, current):
        trajectory = robot_trajectory.joint_trajectory

        names = list(trajectory.joint_names)
        indices = [names.index(j) for j in JOINTS]

        points = [current]

        for point in trajectory.points:
            if len(point.positions) != len(names):
                raise RuntimeError("Invalid trajectory positions")

            positions = [float(point.positions[i]) for i in indices]

            if not all(math.isfinite(x) for x in positions):
                raise RuntimeError("Non-finite trajectory position")

            points.append(positions)

        start_error = max(
            abs(a - b) for a, b in zip(points[0], points[1])
        )

        if start_error > 0.02:
            raise RuntimeError("Trajectory start mismatch")

        checks = 0

        for a, b in zip(points[:-1], points[1:]):
            delta = max(abs(x - y) for x, y in zip(a, b))
            steps = max(1, math.ceil(delta / 0.01))

            for k in range(1, steps + 1):
                ratio = k / steps

                q = [
                    x + ratio * (y - x)
                    for x, y in zip(a, b)
                ]

                result = self.check_state(q)
                checks += 1

                if not result.valid:
                    print("COLLISION AT:", q)

                    for contact in result.contacts[:5]:
                        print(
                            contact.contact_body_1,
                            "<->",
                            contact.contact_body_2,
                        )

                    raise RuntimeError("Invalid trajectory state")

        print("Collision checks:", checks)
        print("Invalid states: 0")
        print("RESULT: SAMPLED PATH VALID")

    def request_moveit_stop(self):
        """Request MoveIt execution stop; not proof of physical stop."""

        count = self.stop_event_pub.get_subscription_count()

        if count < 1:
            self.get_logger().error(
                "No subscriber for MoveIt stop event"
            )
            return False

        event = String()
        event.data = "stop"

        for _ in range(3):
            self.stop_event_pub.publish(event)
            time.sleep(0.05)

        self.get_logger().warn(
            "MoveIt stop event sent; "
            "awaiting terminal action result"
        )
        return True

    def cancel_pending_execution(self):
        """Best-effort cancel of THIS request and bounded terminal-state wait.

        A cancel response alone does not prove the goal reached a terminal state.
        False means the result is unknown: the operator must pause Gazebo.
        """
        if self._goal_future is None:
            return True
        deadline = time.monotonic() + self.cancel_timeout

        def wait(future):
            remaining = max(0.0, deadline - time.monotonic())
            if not future.done() and remaining > 0.0:
                rclpy.spin_until_future_complete(self, future, timeout_sec=remaining)
            if not future.done() or future.cancelled():
                return None
            if future.exception() is not None:
                return None
            return future.result()

        def terminal_result():
            if self._result_future is None or not self._result_future.done():
                return None
            if self._result_future.cancelled() or self._result_future.exception() is not None:
                return None
            result = self._result_future.result()
            if result is not None and result.status in (
                GoalStatus.STATUS_SUCCEEDED,
                GoalStatus.STATUS_ABORTED,
                GoalStatus.STATUS_CANCELED,
            ):
                return result
            return None

        try:
            if not rclpy.ok():
                raise RuntimeError("ROS context is already shut down")
            if self._goal_handle is None:
                # Covers Ctrl+C/timeout while acceptance is still pending.
                self._goal_handle = wait(self._goal_future)
            handle = self._goal_handle
            if handle is None:
                raise RuntimeError("Goal acceptance is unknown")
            if not handle.accepted:
                return True
            if self._result_future is None:
                self._result_future = handle.get_result_async()
            if terminal_result() is not None:
                return True

            self.request_moveit_stop()

            self.get_logger().warn(
                "Requesting cancellation of the active trajectory"
            )
            cancel_future = handle.cancel_goal_async()
            cancel_ack_logged = False

            # Process cancel acknowledgement and terminal result concurrently.
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)

                terminal = terminal_result()
                if terminal is not None:
                    self.get_logger().info(
                        f"Execution terminal status confirmed: {terminal.status}"
                    )
                    return True

                if cancel_future.done() and not cancel_ack_logged:
                    cancel_ack_logged = True

                    if (
                        cancel_future.cancelled()
                        or cancel_future.exception() is not None
                    ):
                        self.get_logger().error(
                            "Cancel request failed"
                        )
                    elif not cancel_future.result().goals_canceling:
                        self.get_logger().warn(
                            "Cancel not accepted (or goal ended)"
                        )
                    else:
                        self.get_logger().info(
                            "Cancel request acknowledged"
                        )

            if not cancel_ack_logged:
                self.get_logger().error(
                    "No cancellation acknowledgement received"
                )

            raise RuntimeError(
                "No terminal execution result after stop/cancel"
            )
        except Exception as exc:
            self.get_logger().error(
                f"EXECUTION STATE UNKNOWN: {exc}. Pause Gazebo; do not retry."
            )
            return False

    def execute(self, robot_trajectory):
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = robot_trajectory

        self.guard()
        self._goal_future = self.execute_client.send_goal_async(goal)
        future = self._goal_future

        self.wait_response(
            future, timeout_sec=15.0
        )

        if not future.done():
            raise RuntimeError("Execution goal timeout")

        if future.exception() is not None:
            raise RuntimeError(str(future.exception()))

        handle = future.result()
        self._goal_handle = handle

        if handle is None or not handle.accepted:
            raise RuntimeError("Execution goal rejected")

        print("\nEXECUTION GOAL ACCEPTED")

        self._result_future = handle.get_result_async()
        result_future = self._result_future

        self.wait_response(
            result_future, timeout_sec=self.execution_timeout
        )

        if not result_future.done():
            raise RuntimeError(
                "Execution result timeout. "
                "Check Gazebo and controller state before retrying."
            )

        if result_future.exception() is not None:
            raise RuntimeError(str(result_future.exception()))

        result = result_future.result()

        if result is None:
            raise RuntimeError("Empty execution result")

        print("Action status:", result.status)
        print("MoveIt error code:", result.result.error_code.val)

        final = self.read_joints()

        error = max(
            abs(a - b) for a, b in zip(final, self.target)
        )

        print("FINAL JOINTS:", final)
        print("FINAL MAX ERROR:", error)

        if (
            result.status == GoalStatus.STATUS_SUCCEEDED
            and result.result.error_code.val == 1
            and error < 0.02
        ):
            print("\nRESULT: MOVEIT GAZEBO EXECUTION SUCCESS")
        else:
            print("\nRESULT: EXECUTION VERIFICATION FAILED")
            raise RuntimeError("Execution result or final joint error failed verification")


def run_pose(node, *, confirm=True):
    """Run a supervised manual test; caller owns the ROS context."""
    for client in [
        node.plan_client,
        node.valid_client,
        node.scene_client,
    ]:
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("MoveIt service unavailable")

    if node.do_execute and not node.execute_client.wait_for_server(timeout_sec=10.0):
        raise RuntimeError("ExecuteTrajectory unavailable")

    current = node.read_joints()

    print("CURRENT JOINTS:", current)

    print("TARGET POSE:", node.target_name)
    print("TARGET JOINTS:", node.target)

    node.check_floor()

    if not node.check_state(current).valid:
        raise RuntimeError("Current state collision detected")

    if not node.check_state(node.target).valid:
        raise RuntimeError("Target pose collision detected")

    trajectory = node.plan(current)

    node.validate_path(trajectory, current)

    if not node.do_execute:
        print("\nRESULT: PLAN-ONLY SUCCESS")
        print("실제 관절 이동은 수행하지 않았습니다.")
        return

    if confirm:
        print("\n===== EXECUTION CONFIRMATION =====")
        print(f"Current -> {node.target_name}")
        print("Gazebo robot will move after confirmation.")

        with open("/dev/tty", "r") as terminal:
            print("실행하려면 E 입력: ", end="", flush=True)
            answer = terminal.readline().strip()

        if answer.upper() not in ("E", "EXECUTE"):
            print("Execution cancelled")
            return

    node.check_floor()

    actual = node.read_joints()

    difference = max(
        abs(a - b) for a, b in zip(actual, current)
    )

    if difference > 0.01:
        raise RuntimeError("Robot moved after planning")

    if not node.check_state(actual).valid:
        raise RuntimeError("Current state became invalid")

    # A human may spend time at the prompt; resample the same path before sending.
    # This is still not atomic with scene changes, and not continuous checking.
    node.validate_path(trajectory, actual)
    node.execute(trajectory)


def main(args=None):
    # Keep the context alive long enough to cancel an accepted action on SIGINT
    # or SIGTERM. SIGKILL cannot be handled and is not a safe stop mechanism.
    saved_handlers = {
        signum: signal.getsignal(signum)
        for signum in (signal.SIGINT, signal.SIGTERM)
    }
    node = None
    exit_code = 0
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    def interrupted(signum, _frame):
        raise KeyboardInterrupt(f"Received signal {signum}")

    for signum in saved_handlers:
        signal.signal(signum, interrupted)
    try:
        node = MoveItTest()
        run_pose(node)
    except KeyboardInterrupt:
        exit_code = 130
        print("\nInterrupted. Requesting trajectory cancellation if needed.")
    except Exception as exc:
        exit_code = 1
        print(f"\nERROR: {exc}")
    finally:
        # Do not let a second Ctrl+C tear down ROS in the middle of cleanup.
        for signum in saved_handlers:
            signal.signal(signum, signal.SIG_IGN)
        try:
            if node is not None:
                if not node.cancel_pending_execution():
                    exit_code = 2
                    print("STOP: Pause Gazebo and inspect controllers before retrying.")
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown(uninstall_handlers=False)
        finally:
            for signum, handler in saved_handlers.items():
                signal.signal(signum, handler)
    if exit_code:
        raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
