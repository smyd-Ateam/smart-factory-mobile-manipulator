import pytest

from mm_task_manager import codes
from mm_task_manager.mission import Mission
from mm_task_manager.nav_guard import NavGuard

OBJECT = (1.40, 0.0)
GOAL = (0.93, 0.0)


def guard(object_xy=OBJECT, goal_xy=GOAL):
    return NavGuard(Mission(target_class='block'), goal_xy, object_xy)


def run(g, xs):
    """x를 차례로 넣고 결과 목록을 돌려준다 (y = 0)."""
    return [g.check((x, 0.0, 0.0)) for x in xs]


def test_normal_arrival_passes():
    # 정상 범위 끝: 목표보다 0.05 m(Nav2 허용 오차) 더 간 0.98 = 물체까지 0.42 m
    assert run(guard(), [0.0, 0.5, 0.88, 0.93, 0.98]) == [None] * 5


@pytest.mark.parametrize('dist, detail', [(0.381, None), (0.379, codes.OBJECT_TOO_CLOSE)])
def test_object_limit(dist, detail):
    assert run(guard(), [0.0, OBJECT[0] - dist]) == [None, detail]


def test_object_limit_from_any_side():
    g = guard()
    assert g.check((0.0, 0.0, 0.0)) is None
    assert g.check((1.40, 0.37, 0.0)) == codes.OBJECT_TOO_CLOSE


def test_start_close_to_object_does_not_trip_at_once():
    # 이전 align_only가 끝난 자리(물체에서 0.36 m)에서 다시 출발. 위치 흔들림 0.02 m는 통과
    assert run(guard(), [1.04, 1.06, 1.02, 0.93]) == [None] * 4


def test_start_close_then_closer_trips():
    # 출발 0.36 m → 기준 0.33 m
    assert run(guard(), [1.04, 1.065, 1.075]) == [None, None, codes.OBJECT_TOO_CLOSE]


def test_limit_rises_after_backing_away():
    # 0.36 m에서 0.45 m로 물러난 뒤에는 기준이 0.38 m로 돌아온다
    assert run(guard(), [1.04, 0.95, 1.03]) == [None, None, codes.OBJECT_TOO_CLOSE]


@pytest.mark.parametrize('nearest, far, detail', [
    (0.14, 0.31, codes.OVERSHOOT),
    (0.14, 0.29, None),
    (0.16, 0.31, None),             # 목표 근처에 온 적 없음 (돌아가는 경로 등)
])
def test_overshoot(nearest, far, detail):
    g = guard(object_xy=None, goal_xy=(0.0, 0.0))
    assert run(g, [-2.0, -nearest, far]) == [None, None, detail]


def test_overshoot_sideways_in_object_mode():
    g = guard()
    assert run(g, [0.0, 0.93]) == [None, None]
    assert g.check((0.93, 0.31, 0.0)) == codes.OVERSHOOT


def test_missing_pose_keeps_history():
    g = guard()
    assert g.check((0.0, 0.0, 0.0)) is None
    assert g.check(None) is None
    assert g.check((1.03, 0.0, 0.0)) == codes.OBJECT_TOO_CLOSE
