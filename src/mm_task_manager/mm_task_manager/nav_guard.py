"""주행 중 확인 (interfaces.md 5.5 v0.40, rclpy 없음).

controller_server가 받는 TF만 멈춰서(추정) 목표를 지나치는 경우에, 상태머신이 받은
map→base_link로 물체를 밀기 전에 알아챈다. 상태머신이 받는 TF도 같이 멈추면 알아채지 못한다.
"""

import math

from mm_task_manager import codes


class NavGuard:
    """이동 목표 하나 동안 쓴다. object_xy가 None(goal 모드)이면 overshoot만 본다."""

    def __init__(self, mission, goal_xy, object_xy=None):
        self.m = mission
        self.goal_xy = goal_xy
        self.object_xy = object_xy
        self.object_dist = None         # 마지막으로 본 거리
        self.goal_dist = None
        self._object_farthest = 0.0
        self._goal_nearest = math.inf

    def check(self, pose):
        """pose = map→base_link (x, y, yaw) 또는 None. 멈춰야 하면 세부 원인, 아니면 None."""
        if pose is None:
            return None
        if self.object_xy is not None:
            self.object_dist = math.dist(self.object_xy, pose[:2])
            self._object_farthest = max(self._object_farthest, self.object_dist)
            # 뒤쪽 값: 이전 실행이 끝난 자리(물체에서 약 0.36 m)에서 출발할 때 바로 걸리지 않게
            limit = min(self.m.object_stop_distance_m,
                        self._object_farthest - self.m.object_stop_slack_m)
            if self.object_dist < limit:
                return codes.OBJECT_TOO_CLOSE
        self.goal_dist = math.dist(self.goal_xy, pose[:2])
        self._goal_nearest = min(self._goal_nearest, self.goal_dist)
        if (self._goal_nearest <= self.m.overshoot_near_m
                and self.goal_dist > self.m.overshoot_far_m):
            return codes.OVERSHOOT
        return None
