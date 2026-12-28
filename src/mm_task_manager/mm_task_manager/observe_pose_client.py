"""관측 자세 이동 액션 클라이언트 (/arm/observe_pose, project_interfaces/action/ObservePose).

상태머신이 OBSERVE_POSE 단계에서 쓴다 (interfaces.md 4.3, 5.6). 실제 서버는 mm_grasp observe_pose_server(B).

결과는 on_done(success, error_code, detail)로 알린다: 목표 거부는 UNKNOWN / rejected,
취소되면 detail canceled, 서버가 실패로 끝내면 detail aborted.
취소는 on_accepted(handle)로 받은 goal handle로 한다.
"""

from action_msgs.msg import GoalStatus
from project_interfaces.action import ObservePose
from rclpy.action import ActionClient

from mm_task_manager import codes

ACTION_NAME = '/arm/observe_pose'
# interfaces.md 5.6
POSE_NAMES = ('far', 'near', 'pre_grasp')

_DETAIL = {GoalStatus.STATUS_CANCELED: codes.CANCELED, GoalStatus.STATUS_ABORTED: codes.ABORTED}


class ObservePoseClient:

    def __init__(self, node, action_name=ACTION_NAME):
        self._node = node
        self._client = ActionClient(node, ObservePose, action_name)

    def server_is_ready(self):
        return self._client.server_is_ready()

    def wait_for_server(self, timeout_sec=None):
        return self._client.wait_for_server(timeout_sec=timeout_sec)

    def send(self, pose_name, on_done, on_accepted=None):
        self._node.get_logger().info(f'observe_pose goal: {pose_name}')
        future = self._client.send_goal_async(ObservePose.Goal(pose_name=pose_name))
        future.add_done_callback(lambda f: self._on_accepted(f, on_done, on_accepted))

    def _on_accepted(self, future, on_done, on_accepted):
        handle = future.result()
        if handle is None or not handle.accepted:
            on_done(False, codes.UNKNOWN, codes.REJECTED)
            return
        if on_accepted is not None:
            on_accepted(handle)
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, on_done))

    def _on_result(self, future, on_done):
        res = future.result()
        detail = _DETAIL.get(res.status, '')
        self._node.get_logger().info(
            f'observe_pose status {res.status} success {res.result.success} '
            f'code {res.result.error_code!r}')
        on_done(bool(res.result.success), res.result.error_code, detail)
