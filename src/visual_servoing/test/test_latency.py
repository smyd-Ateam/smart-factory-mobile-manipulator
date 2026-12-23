"""지연 보정: 촬영 시점 base_link 좌표를 지금 base_link 좌표로 옮기기."""
import math

import pytest

from visual_servoing.geometry import carry_point, yaw_from_quaternion


def test_same_pose_keeps_point():
    assert carry_point(0.5, 0.1, (1.0, 2.0, 0.3), (1.0, 2.0, 0.3)) == pytest.approx((0.5, 0.1))


def test_forward_motion_brings_object_closer():
    # 촬영 뒤 차체가 앞으로 0.1 m 갔으면 물체는 0.1 m 가까워진다
    assert carry_point(0.5, 0.0, (0.0, 0.0, 0.0), (0.1, 0.0, 0.0)) == pytest.approx((0.4, 0.0))


def test_left_turn_moves_object_to_the_right():
    # 반시계로 90° 돌면 앞에 있던 물체는 오른쪽(-y)에 있다
    assert carry_point(1.0, 0.0, (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2)) == \
        pytest.approx((0.0, -1.0))


def test_motion_in_rotated_fixed_frame():
    # 고정 좌표에서 yaw 90° 방향을 보며 그 방향(+y)으로 0.2 m 전진
    then = (0.0, 0.0, math.pi / 2)
    now = (0.0, 0.2, math.pi / 2)
    assert carry_point(0.5, 0.05, then, now) == pytest.approx((0.3, 0.05))


def test_yaw_from_quaternion():
    half = 0.4 / 2
    assert yaw_from_quaternion(0.0, 0.0, math.sin(half), math.cos(half)) == pytest.approx(0.4)
    assert yaw_from_quaternion(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0)
