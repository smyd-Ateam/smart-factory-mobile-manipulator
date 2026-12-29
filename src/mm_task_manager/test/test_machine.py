import math

import pytest

from mm_task_manager import codes
from mm_task_manager.machine import (NAV_ABORTED, NAV_CANCELED, NAV_REJECTED, NAV_SUCCEEDED,
                                     AlignResult, CancelDone, CancelGoal, ClockStopped,
                                     GraspResult, NavResult, ObservePoseResult, PoseSample,
                                     PublishTargetClass, ReadyStatus, SendAlignGoal,
                                     SendGraspGoal, SendNavGoal, SendObservePose, Start,
                                     TaskMachine, Tick, WriteRecord)
from mm_task_manager.mission import Mission
from mm_task_manager.states import State

GOAL = (1.0, 2.0, 0.5)


def make(**overrides):
    params = dict(goal_x=GOAL[0], goal_y=GOAL[1], goal_yaw=GOAL[2], target_class='block',
                  ready_timeout_sec=30.0, tf_max_age_sec=0.5, nav_timeout_sec=90.0,
                  cancel_timeout_sec=5.0, settle_sec=0.5, align_timeout_sec=30.0,
                  align_margin_sec=5.0, grasp_timeout_sec=60.0)
    params.update(overrides)
    return TaskMachine(Mission(**params), run_id='run-1')


def of_type(cmds, cls):
    return [c for c in cmds if isinstance(c, cls)]


def ready(now, **overrides):
    kw = dict(localization_active=True, navigation_active=True, nav_server_ready=True,
              map_odom_stamp=now, align_server_ready=True, observe_pose_server_ready=True)
    kw.update(overrides)
    return ReadyStatus(now=now, **kw)


def record_of(cmds):
    records = of_type(cmds, WriteRecord)
    assert len(records) == 1
    return records[0].record


# ---- 상태까지 진행시키는 도우미 ----

def finish_poses(m, cmds, now):
    """보낸 관측 자세를 모두 바로 성공시키고 그다음 명령을 돌려준다."""
    while of_type(cmds, SendObservePose):
        assert m.state == State.OBSERVE_POSE
        token = of_type(cmds, SendObservePose)[0].token
        cmds = m.handle(ObservePoseResult(now=now, token=token, success=True))
    return cmds


def to_navigate(m, now=0.0):
    m.handle(Start(now=now))
    cmds = finish_poses(m, m.handle(ready(now + 1.0)), now + 1.0)
    assert m.state == State.NAVIGATE
    return of_type(cmds, SendNavGoal)[0].token


def to_verify(m):
    token = to_navigate(m)
    m.handle(NavResult(now=10.0, token=token, status=NAV_SUCCEEDED))
    assert m.state == State.VERIFY_ARRIVAL


def to_align(m):
    to_verify(m)
    cmds = finish_poses(m, m.handle(PoseSample(now=10.5, pose=GOAL, map_odom_stamp=10.5)), 10.5)
    assert m.state == State.ALIGN
    return of_type(cmds, SendAlignGoal)[0]          # near 1차 정렬


def to_final_align(m):
    near = to_align(m)
    cmds = finish_poses(m, m.handle(AlignResult(now=15.0, token=near.token, success=True)), 15.0)
    assert m.state == State.ALIGN
    return of_type(cmds, SendAlignGoal)[0]          # pre_grasp 2차 정렬


def to_grasp(m):
    goal = to_final_align(m)
    cmds = m.handle(AlignResult(now=20.0, token=goal.token, success=True))
    assert m.state == State.GRASP
    return of_type(cmds, SendGraspGoal)[0]


# ---- 시작 ----

def test_initial_state_idle():
    assert make().state == State.IDLE


def test_events_before_start_are_ignored():
    m = make()
    assert m.handle(ready(1.0)) == []
    assert m.handle(Tick(now=100.0)) == []
    assert m.state == State.IDLE


def test_start_publishes_target_class():
    m = make()
    cmds = m.handle(Start(now=0.0))
    assert m.state == State.WAIT_READY
    assert of_type(cmds, PublishTargetClass) == [PublishTargetClass(target_class='block')]


def test_ready_sends_nav_goal():
    m = make()
    m.handle(Start(now=0.0))
    cmds = m.handle(ready(1.0))
    assert m.state == State.NAVIGATE
    goal = of_type(cmds, SendNavGoal)[0]
    assert (goal.x, goal.y, goal.yaw) == GOAL


@pytest.mark.parametrize('overrides, detail', [
    (dict(localization_active=False), codes.LIFECYCLE_INACTIVE),
    (dict(navigation_active=None), codes.LIFECYCLE_INACTIVE),      # 응답 아직 없음
    (dict(nav_server_ready=False), codes.NAV_SERVER_UNAVAILABLE),
    (dict(map_odom_stamp=None), codes.TF_STALE),
    (dict(map_odom_stamp=0.0), codes.TF_STALE),                   # now=1.0, 1 s 지남
    (dict(cmd_vel_other_publishers=1), codes.CMD_VEL_CONFLICT),   # 이전 실행 노드가 남아 있음
    # 다른 문제와 겹치면 충돌을 먼저 보고 (남은 노드 확인이 가장 중요)
    (dict(cmd_vel_other_publishers=2, nav_server_ready=False), codes.CMD_VEL_CONFLICT),
])
def test_not_ready_then_timeout(overrides, detail):
    m = make()
    m.handle(Start(now=0.0))
    assert m.handle(ready(1.0, **overrides)) == []
    assert m.state == State.WAIT_READY
    assert m.handle(Tick(now=30.0)) == []                          # 경계값은 아직 아님
    cmds = m.handle(Tick(now=30.1))
    assert m.state == State.FAILED
    rec = record_of(cmds)
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.NAV_NOT_READY, detail, 'WAIT_READY')
    assert of_type(cmds, SendNavGoal) == []


def test_conflict_cleared_before_timeout_starts():
    # 이전 노드가 종료 중이었다가 사라지면 시작한다
    m = make()
    m.handle(Start(now=0.0))
    assert m.handle(ready(1.0, cmd_vel_other_publishers=1)) == []
    cmds = m.handle(ready(2.0, cmd_vel_other_publishers=0))
    assert m.state == State.NAVIGATE
    assert len(of_type(cmds, SendNavGoal)) == 1


def test_ready_needs_min_wait_for_discovery():
    # DDS discovery 전에 다른 /cmd_vel 발행자를 못 보고 시작하지 않도록 최소 1 s 대기
    m = make()
    m.handle(Start(now=0.0))
    assert m.handle(ready(0.9)) == []
    assert m.state == State.WAIT_READY
    m.handle(ready(1.0))
    assert m.state == State.NAVIGATE


def test_ready_timeout_without_any_status():
    m = make()
    m.handle(Start(now=0.0))
    rec = record_of(m.handle(Tick(now=31.0)))
    assert (rec['error_code'], rec['detail']) == (codes.NAV_NOT_READY, codes.NO_READY_STATUS)


# ---- 이동 ----

@pytest.mark.parametrize('status, detail', [
    (NAV_ABORTED, codes.ABORTED),
    (NAV_REJECTED, codes.REJECTED),
    (NAV_CANCELED, codes.CANCELED),
])
def test_nav_failure_no_retry(status, detail):
    m = make()
    token = to_navigate(m)
    cmds = m.handle(NavResult(now=5.0, token=token, status=status))
    assert m.state == State.FAILED
    rec = record_of(cmds)
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.NAV_FAILED, detail, 'NAVIGATE')
    assert of_type(cmds, SendNavGoal) == []                        # 재시도 0회


def test_result_with_old_token_is_ignored():
    m = make()
    token = to_navigate(m)
    assert m.handle(NavResult(now=5.0, token=token + 100, status=NAV_ABORTED)) == []
    assert m.state == State.NAVIGATE


def test_nav_timeout_cancels_then_fails():
    m = make()
    token = to_navigate(m)                       # 목표 보낸 시각 1.0 → 마감 91.0
    assert m.handle(Tick(now=91.0)) == []
    cmds = m.handle(Tick(now=91.1))
    assert m.state == State.CANCELING
    assert of_type(cmds, CancelGoal) == [CancelGoal(token=token)]
    cmds = m.handle(CancelDone(now=92.0, token=token))
    assert m.state == State.FAILED
    rec = record_of(cmds)
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.NAV_FAILED, codes.TIMEOUT, 'NAVIGATE')
    assert rec['aborted'] is False
    assert rec['cancel_no_response'] is False


def test_cancel_no_response_aborts_run():
    m = make()
    to_navigate(m)
    m.handle(Tick(now=91.1))
    assert m.handle(Tick(now=96.1)) == []        # 취소 마감 96.1, 경계값은 아직 아님
    cmds = m.handle(Tick(now=96.2))
    assert m.state == State.FAILED
    rec = record_of(cmds)
    assert (rec['error_code'], rec['detail']) == (codes.NAV_FAILED, codes.TIMEOUT)
    assert rec['aborted'] is True
    assert rec['cancel_no_response'] is True


def test_result_of_canceled_goal_also_ends_canceling():
    m = make()
    token = to_navigate(m)
    m.handle(Tick(now=91.1))
    cmds = m.handle(NavResult(now=92.0, token=token, status=NAV_CANCELED))
    assert m.state == State.FAILED
    rec = record_of(cmds)
    assert (rec['detail'], rec['aborted']) == (codes.TIMEOUT, False)


def test_late_result_after_failure_is_ignored():
    m = make()
    token = to_navigate(m)
    m.handle(Tick(now=91.1))
    m.handle(Tick(now=96.2))                     # 중단
    assert m.handle(NavResult(now=100.0, token=token, status=NAV_SUCCEEDED)) == []
    assert m.state == State.FAILED


# ---- 도착 확인 ----

def test_pose_before_settle_is_ignored():
    m = make()
    to_verify(m)                                 # SUCCEEDED 시각 10.0 → 10.5부터 확인
    assert m.handle(PoseSample(now=10.4, pose=(5.0, 5.0, 0.0), map_odom_stamp=10.4)) == []
    assert m.state == State.VERIFY_ARRIVAL


def test_arrival_ok_nav_only_succeeds():
    m = make(nav_only=True)
    to_verify(m)
    pose = (GOAL[0] + 0.1, GOAL[1], GOAL[2] - 0.3)
    cmds = m.handle(PoseSample(now=10.5, pose=pose, map_odom_stamp=10.5))
    assert m.state == State.SUCCEEDED
    rec = record_of(cmds)
    assert rec['error_code'] == ''
    assert rec['arrival']['dist'] == pytest.approx(0.1)
    assert rec['arrival']['yaw_err'] == pytest.approx(-0.3)
    assert rec['arrival']['pose'] == pytest.approx(list(pose))   # Gazebo 실제 위치와 비교용


def test_fake_success_caught_by_arrival_check():
    # S2: Nav2는 SUCCEEDED, TF는 신선한데 위치가 목표 밖
    m = make()
    to_verify(m)
    cmds = m.handle(PoseSample(now=10.5, pose=(0.0, 0.0, 0.0), map_odom_stamp=10.5))
    assert m.state == State.FAILED
    rec = record_of(cmds)
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.NAV_FAILED, codes.ARRIVAL_CHECK, 'VERIFY_ARRIVAL')
    assert rec['arrival']['dist'] == pytest.approx(math.hypot(1.0, 2.0))


def test_yaw_out_of_range_fails_arrival():
    m = make()
    to_verify(m)
    cmds = m.handle(PoseSample(now=10.5, pose=(GOAL[0], GOAL[1], GOAL[2] + 0.4),
                               map_odom_stamp=10.5))
    assert record_of(cmds)['detail'] == codes.ARRIVAL_CHECK


@pytest.mark.parametrize('pose, stamp', [
    (GOAL, 9.9),         # map→odom 0.6 s 지남
    (GOAL, None),
    (None, 10.5),        # map→base_link 조회 실패
])
def test_stale_tf_fails(pose, stamp):
    m = make()
    to_verify(m)
    cmds = m.handle(PoseSample(now=10.5, pose=pose, map_odom_stamp=stamp))
    assert m.state == State.FAILED
    assert (record_of(cmds)['error_code'], record_of(cmds)['detail']) == \
        (codes.NAV_FAILED, codes.TF_STALE)


def test_future_map_odom_stamp_is_fresh():
    m = make()
    to_verify(m)
    m.handle(PoseSample(now=10.5, pose=GOAL, map_odom_stamp=11.5))
    assert m.state == State.SUCCEEDED


# ---- 정렬 ----

def test_two_stage_align_near_then_pre_grasp():
    m = make(nav_only=False)
    near = to_align(m)
    assert (near.target_class, near.standoff_m, near.timeout_sec) == ('block', 0.40, 30.0)
    m = make(nav_only=False)
    final = to_final_align(m)
    assert (final.target_class, final.standoff_m, final.timeout_sec) == ('block', 0.35, 30.0)


@pytest.mark.parametrize('code, expected', [
    (codes.OBJECT_NOT_FOUND, codes.OBJECT_NOT_FOUND),
    (codes.ALIGN_TIMEOUT, codes.ALIGN_TIMEOUT),
    (codes.TF_ERROR, codes.TF_ERROR),
    ('', codes.UNKNOWN),
])
def test_align_failure(code, expected):
    m = make(nav_only=False)
    goal = to_align(m)
    cmds = m.handle(AlignResult(now=15.0, token=goal.token, success=False, error_code=code))
    assert m.state == State.FAILED
    rec = record_of(cmds)
    assert (rec['error_code'], rec['failed_stage']) == (expected, 'ALIGN')


def test_align_timeout_uses_parameter_code():
    m = make(nav_only=False)
    goal = to_align(m)                           # 시각 10.5 + 30 + 5 = 45.5
    assert m.handle(Tick(now=45.5)) == []
    cmds = m.handle(Tick(now=45.6))
    assert m.state == State.CANCELING
    assert of_type(cmds, CancelGoal) == [CancelGoal(token=goal.token)]
    rec = record_of(m.handle(CancelDone(now=46.0, token=goal.token)))
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.ALIGN_TIMEOUT, codes.TIMEOUT, 'ALIGN')


# ---- 파지 · 재정렬 ----

def test_grasp_success():
    m = make(nav_only=False)
    goal = to_grasp(m)
    assert (goal.target_class, goal.max_pose_age_sec) == ('block', 1.0)
    cmds = m.handle(GraspResult(now=30.0, token=goal.token, success=True))
    assert m.state == State.SUCCEEDED
    rec = record_of(cmds)
    assert rec['realign_count'] == 0
    assert rec['standoffs_used'] == [0.40, 0.35]


def test_realign_twice_then_success():
    m = make(nav_only=False)
    grasp = to_grasp(m)
    standoffs = []
    now = 30.0
    for _ in range(2):
        cmds = m.handle(GraspResult(now=now, token=grasp.token, success=False,
                                    error_code=codes.IK_FAILED))
        assert m.state == State.ALIGN
        align = of_type(cmds, SendAlignGoal)[0]
        standoffs.append(align.standoff_m)
        cmds = m.handle(AlignResult(now=now + 5, token=align.token, success=True))
        grasp = of_type(cmds, SendGraspGoal)[0]
        now += 10
    assert standoffs == [0.32, 0.335]
    rec = record_of(m.handle(GraspResult(now=now, token=grasp.token, success=True)))
    assert m.state == State.SUCCEEDED
    assert rec['realign_count'] == 2
    assert rec['standoffs_used'] == [0.40, 0.35, 0.32, 0.335]
    assert rec['observe_poses'] == ['near', 'far', 'near', 'pre_grasp']   # 재정렬은 자세를 안 바꿈


def test_ik_failed_three_times_fails():
    m = make(nav_only=False)
    grasp = to_grasp(m)
    now = 30.0
    for _ in range(2):
        cmds = m.handle(GraspResult(now=now, token=grasp.token, success=False,
                                    error_code=codes.IK_FAILED))
        align = of_type(cmds, SendAlignGoal)[0]
        cmds = m.handle(AlignResult(now=now + 5, token=align.token, success=True))
        grasp = of_type(cmds, SendGraspGoal)[0]
        now += 10
    cmds = m.handle(GraspResult(now=now, token=grasp.token, success=False,
                                error_code=codes.IK_FAILED))
    assert m.state == State.FAILED
    rec = record_of(cmds)
    assert (rec['error_code'], rec['failed_stage'], rec['realign_count']) == \
        (codes.IK_FAILED, 'GRASP', 2)
    assert of_type(cmds, SendAlignGoal) == []


@pytest.mark.parametrize('code', [codes.GRASP_MISS, codes.GRASP_SLIP])
def test_other_grasp_failure_no_realign(code):
    m = make(nav_only=False)
    grasp = to_grasp(m)
    cmds = m.handle(GraspResult(now=30.0, token=grasp.token, success=False, error_code=code))
    assert m.state == State.FAILED
    assert record_of(cmds)['error_code'] == code


def test_grasp_failure_detail_is_recorded():
    m = make(nav_only=False)
    grasp = to_grasp(m)
    cmds = m.handle(GraspResult(now=30.0, token=grasp.token, success=False,
                                error_code=codes.UNKNOWN, detail='target_pose_stale'))
    assert record_of(cmds)['detail'] == 'target_pose_stale'


def test_grasp_timeout_uses_parameter_code():
    m = make(nav_only=False)
    grasp = to_grasp(m)                          # 시각 20.0 + 60 = 80.0
    m.handle(Tick(now=80.1))
    assert m.state == State.CANCELING
    rec = record_of(m.handle(CancelDone(now=81.0, token=grasp.token)))
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.UNKNOWN, codes.TIMEOUT, 'GRASP')


# ---- /clock 정지 ----

def test_clock_stopped_cancels_active_goal_and_aborts():
    m = make()
    token = to_navigate(m)
    cmds = m.handle(ClockStopped(now=5.0))
    assert m.state == State.FAILED
    assert of_type(cmds, CancelGoal) == [CancelGoal(token=token)]
    rec = record_of(cmds)
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.UNKNOWN, codes.CLOCK_STOPPED, 'NAVIGATE')
    assert rec['aborted'] is True


def test_clock_stopped_while_waiting_ready():
    m = make()
    m.handle(Start(now=0.0))
    cmds = m.handle(ClockStopped(now=1.0))
    assert of_type(cmds, CancelGoal) == []
    assert record_of(cmds)['failed_stage'] == 'WAIT_READY'


def test_clock_stopped_while_canceling_keeps_stage_and_no_second_cancel():
    m = make()
    to_navigate(m)
    m.handle(Tick(now=91.1))                     # 시간 초과 → CANCELING
    cmds = m.handle(ClockStopped(now=92.0))
    assert of_type(cmds, CancelGoal) == []
    rec = record_of(cmds)
    assert (rec['detail'], rec['failed_stage'], rec['aborted']) == \
        (codes.CLOCK_STOPPED, 'NAVIGATE', True)


def test_clock_stopped_ignored_in_idle_and_terminal():
    m = make()
    assert m.handle(ClockStopped(now=0.0)) == []
    to_verify(m)
    m.handle(PoseSample(now=10.5, pose=GOAL, map_odom_stamp=10.5))
    assert m.handle(ClockStopped(now=20.0)) == []


# ---- 결과 기록 ----

def test_record_contents():
    m = make()
    to_verify(m)
    rec = record_of(m.handle(PoseSample(now=10.5, pose=GOAL, map_odom_stamp=10.5)))
    assert rec['run_id'] == 'run-1'
    assert rec['target_class'] == 'block'
    assert rec['goal'] == list(GOAL)
    assert rec['nav_only'] is True
    assert rec['final_state'] == 'SUCCEEDED'
    assert rec['failed_stage'] == ''
    assert (rec['start_time'], rec['end_time']) == (0.0, 10.5)
    assert rec['stage_durations'] == pytest.approx(
        {'WAIT_READY': 1.0, 'NAVIGATE': 9.0, 'VERIFY_ARRIVAL': 0.5})
    assert rec['nav_goal_mode'] == 'goal'
    assert rec['object'] is None
    assert rec['approach_distance'] is None
    assert rec['arrival']['object_dist'] is None


def test_stage_durations_accumulate_over_realign():
    m = make(nav_only=False)
    grasp = to_grasp(m)                          # ALIGN 10.5~20.0 (두 번, 자세 전환은 0 s)
    cmds = m.handle(GraspResult(now=25.0, token=grasp.token, success=False,
                                error_code=codes.IK_FAILED))
    align = of_type(cmds, SendAlignGoal)[0]
    cmds = m.handle(AlignResult(now=28.0, token=align.token, success=True))
    grasp = of_type(cmds, SendGraspGoal)[0]
    rec = record_of(m.handle(GraspResult(now=30.0, token=grasp.token, success=True)))
    assert rec['stage_durations']['ALIGN'] == pytest.approx(9.5 + 3.0)
    assert rec['stage_durations']['GRASP'] == pytest.approx(5.0 + 2.0)


def test_record_written_once_and_terminal_ignores_events():
    m = make()
    to_navigate(m)
    m.handle(Tick(now=91.1))
    m.handle(Tick(now=96.2))
    assert m.handle(Tick(now=200.0)) == []
    assert m.handle(Start(now=201.0)) == []


def test_tokens_are_unique_per_goal():
    m = make(nav_only=False)
    tokens, handle = [], m.handle

    def recording(ev):
        cmds = handle(ev)
        tokens.extend(c.token for c in cmds
                      if isinstance(c, (SendObservePose, SendNavGoal, SendAlignGoal, SendGraspGoal)))
        return cmds

    m.handle = recording
    to_grasp(m)
    assert len(tokens) == len(set(tokens)) == 8         # 자세 4, 이동 1, 정렬 2, 파지 1


# ---- object 모드: 물체 위치로 이동 목표 계산 (interfaces.md 5.5) ----

OBJECT = (2.0, 1.0)
START = (1.0, 0.0, 0.3)          # 출발 위치 (map→base_link), yaw는 계산에 안 씀
D = 0.40 + 0.07                  # near_standoff_m + nav_standoff_margin_m
# 기본 approach_yaw = 0.0 (interfaces.md 5.5, 2026-11-23): 물체의 -x 쪽에서 +x 방향으로 바라봄, 출발 위치와 무관
EXPECTED_GOAL = (OBJECT[0] - D, OBJECT[1], 0.0)
# approach_yaw를 출발→물체 방향(pi/4)으로 직접 주면 예전(출발 방향 접근)과 같은 목표
U = (1 / math.sqrt(2), 1 / math.sqrt(2))
EXPECTED_GOAL_DIAG = (OBJECT[0] - D * U[0], OBJECT[1] - D * U[1], math.pi / 4)


def make_object(**overrides):
    params = dict(object_x=OBJECT[0], object_y=OBJECT[1], target_class='block',
                  ready_timeout_sec=30.0, tf_max_age_sec=0.5, nav_timeout_sec=90.0,
                  settle_sec=0.5)
    params.update(overrides)
    return TaskMachine(Mission(**params), run_id='run-obj')


def object_to_verify(m):
    m.handle(Start(now=0.0))
    cmds = m.handle(ready(1.0, robot_pose=START))
    goal = of_type(cmds, SendNavGoal)[0]
    m.handle(NavResult(now=10.0, token=goal.token, status=NAV_SUCCEEDED))
    assert m.state == State.VERIFY_ARRIVAL
    return goal


def test_object_mode_sends_computed_goal():
    m = make_object()
    m.handle(Start(now=0.0))
    cmds = m.handle(ready(1.0, robot_pose=START))
    assert m.state == State.NAVIGATE
    goal = of_type(cmds, SendNavGoal)[0]
    assert (goal.x, goal.y, goal.yaw) == pytest.approx(EXPECTED_GOAL)
    assert math.hypot(OBJECT[0] - goal.x, OBJECT[1] - goal.y) == pytest.approx(D)


def test_object_mode_default_approach_yaw_ignores_start_position():
    # approach_yaw 0이면 출발 위치가 달라도 목표가 같다
    goals = []
    for pose in (START, (0.0, 1.0, 0.0), (3.0, 2.0, -2.0)):
        m = make_object()
        m.handle(Start(now=0.0))
        goals.append(of_type(m.handle(ready(1.0, robot_pose=pose)), SendNavGoal)[0])
    for g in goals:
        assert (g.x, g.y, g.yaw) == pytest.approx(EXPECTED_GOAL)


@pytest.mark.parametrize('yaw, expected', [
    (math.pi / 4, EXPECTED_GOAL_DIAG),
    (math.pi, (OBJECT[0] + D, OBJECT[1], -math.pi)),                      # wrap_angle 범위 [-pi, pi)
    (-math.pi / 2, (OBJECT[0], OBJECT[1] + D, -math.pi / 2)),
    (2 * math.pi + 0.1, (OBJECT[0] - D * math.cos(0.1), OBJECT[1] - D * math.sin(0.1), 0.1)),   # wrap_angle
])
def test_object_mode_explicit_approach_yaw(yaw, expected):
    m = make_object(approach_yaw=yaw)
    m.handle(Start(now=0.0))
    goal = of_type(m.handle(ready(1.0, robot_pose=START)), SendNavGoal)[0]
    assert (goal.x, goal.y, goal.yaw) == pytest.approx(expected)
    assert math.hypot(OBJECT[0] - goal.x, OBJECT[1] - goal.y) == pytest.approx(D)


def test_object_mode_uses_near_standoff_and_margin():
    m = make_object(near_standoff_m=0.30, nav_standoff_margin_m=0.20)
    m.handle(Start(now=0.0))
    goal = of_type(m.handle(ready(1.0, robot_pose=(0.0, 1.0, 0.0))), SendNavGoal)[0]
    assert (goal.x, goal.y, goal.yaw) == pytest.approx((2.0 - 0.50, 1.0, 0.0))


def test_object_mode_without_robot_pose_waits_then_tf_stale():
    # 시작할 때 map→base_link를 못 읽으면 준비 안 됨 (tf_stale), 목표 안 보냄
    m = make_object()
    m.handle(Start(now=0.0))
    assert m.handle(ready(1.0, robot_pose=None)) == []
    assert m.state == State.WAIT_READY
    rec = record_of(m.handle(Tick(now=30.1)))
    assert (rec['error_code'], rec['detail']) == (codes.NAV_NOT_READY, codes.TF_STALE)


def test_goal_mode_ignores_robot_pose():
    m = make()
    m.handle(Start(now=0.0))
    goal = of_type(m.handle(ready(1.0, robot_pose=None)), SendNavGoal)[0]
    assert (goal.x, goal.y, goal.yaw) == GOAL


def test_object_mode_arrival_checked_against_computed_goal():
    m = make_object()
    object_to_verify(m)
    cmds = m.handle(PoseSample(now=10.5, pose=EXPECTED_GOAL, map_odom_stamp=10.5))
    assert m.state == State.SUCCEEDED
    rec = record_of(cmds)
    assert rec['goal'] == pytest.approx(list(EXPECTED_GOAL))
    assert rec['nav_goal_mode'] == 'object'
    assert rec['object'] == [2.0, 1.0]
    assert rec['approach_distance'] == pytest.approx(D)
    assert rec['arrival']['dist'] == pytest.approx(0.0)
    assert rec['arrival']['object_dist'] == pytest.approx(D)


def test_object_mode_standing_at_start_fails_arrival():
    m = make_object()
    object_to_verify(m)
    cmds = m.handle(PoseSample(now=10.5, pose=START, map_odom_stamp=10.5))
    rec = record_of(cmds)
    assert (rec['error_code'], rec['detail']) == (codes.NAV_FAILED, codes.ARRIVAL_CHECK)
    assert rec['arrival']['object_dist'] == pytest.approx(math.hypot(1.0, 1.0))


def test_object_mode_failure_before_goal_records_no_goal():
    m = make_object()
    m.handle(Start(now=0.0))
    rec = record_of(m.handle(Tick(now=30.1)))
    assert rec['goal'] is None
    assert rec['nav_goal_mode'] == 'object'


# ---- 관측 자세 전환 (interfaces.md 5.0, 5.6 v0.37) ----

def test_full_run_command_order():
    m = make(nav_only=False)
    sent, handle = [], m.handle

    def recording(ev):
        cmds = handle(ev)
        for c in cmds:
            if isinstance(c, SendObservePose):
                sent.append(c.pose_name)
            elif isinstance(c, SendNavGoal):
                sent.append('nav')
            elif isinstance(c, SendAlignGoal):
                sent.append(c.standoff_m)
            elif isinstance(c, SendGraspGoal):
                sent.append('grasp')
        return cmds

    m.handle = recording
    to_grasp(m)
    # far로는 항상 near를 거쳐서 간다
    assert sent == ['near', 'far', 'nav', 'near', 0.40, 'pre_grasp', 0.35, 'grasp']


def test_nav_only_never_moves_arm():
    m = make(nav_only=True)
    m.handle(Start(now=0.0))
    # 정렬 · 관측 자세 서버가 없어도 출발한다
    cmds = m.handle(ready(1.0, align_server_ready=False, observe_pose_server_ready=False))
    assert m.state == State.NAVIGATE and of_type(cmds, SendObservePose) == []
    m.handle(NavResult(now=10.0, token=of_type(cmds, SendNavGoal)[0].token, status=NAV_SUCCEEDED))
    rec = record_of(m.handle(PoseSample(now=10.5, pose=GOAL, map_odom_stamp=10.5)))
    assert (rec['final_state'], rec['observe_poses'], rec['standoffs_used']) == ('SUCCEEDED', [], [])


@pytest.mark.parametrize('overrides, detail', [
    (dict(align_server_ready=False), codes.ALIGN_SERVER_UNAVAILABLE),
    (dict(observe_pose_server_ready=False), codes.OBSERVE_POSE_SERVER_UNAVAILABLE),
])
def test_missing_servers_not_ready(overrides, detail):
    m = make(nav_only=False)
    m.handle(Start(now=0.0))
    assert m.handle(ready(1.0, **overrides)) == []
    rec = record_of(m.handle(Tick(now=30.1)))
    assert (rec['error_code'], rec['detail']) == (codes.NAV_NOT_READY, detail)


def test_align_only_succeeds_after_second_align():
    m = make(nav_only=False, align_only=True)
    goal = to_final_align(m)
    cmds = m.handle(AlignResult(now=20.0, token=goal.token, success=True))
    assert m.state == State.SUCCEEDED and of_type(cmds, SendGraspGoal) == []
    rec = record_of(cmds)
    assert (rec['align_only'], rec['standoffs_used'], rec['observe_poses']) == \
        (True, [0.40, 0.35], ['near', 'far', 'near', 'pre_grasp'])


@pytest.mark.parametrize('code, detail, expected', [
    (codes.UNKNOWN, codes.REJECTED, codes.REJECTED),
    (codes.UNKNOWN, codes.ABORTED, codes.ABORTED),
    ('', '', codes.ABORTED),                         # 서버가 이유 없이 success false
])
def test_observe_pose_failure(code, detail, expected):
    m = make(nav_only=False)
    m.handle(Start(now=0.0))
    pose = of_type(m.handle(ready(1.0)), SendObservePose)[0]
    cmds = m.handle(ObservePoseResult(now=5.0, token=pose.token, success=False,
                                      error_code=code, detail=detail))
    assert m.state == State.FAILED
    assert of_type(cmds, SendNavGoal) == of_type(cmds, SendObservePose) == []
    rec = record_of(cmds)
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.UNKNOWN, expected, 'OBSERVE_POSE')


def test_observe_pose_timeout_is_per_pose_and_cancels():
    m = make(nav_only=False)
    m.handle(Start(now=0.0))
    near = of_type(m.handle(ready(1.0)), SendObservePose)[0]
    far = of_type(m.handle(ObservePoseResult(now=50.0, token=near.token, success=True)),
                  SendObservePose)[0]
    assert m.handle(Tick(now=110.0)) == []           # 두 번째 자세의 마감 50 + 60, 경계값은 아직 아님
    cmds = m.handle(Tick(now=110.1))
    assert m.state == State.CANCELING
    assert of_type(cmds, CancelGoal) == [CancelGoal(token=far.token)]
    rec = record_of(m.handle(ObservePoseResult(now=111.0, token=far.token, success=False,
                                               detail=codes.CANCELED)))
    assert (rec['error_code'], rec['detail'], rec['failed_stage'], rec['aborted']) == \
        (codes.UNKNOWN, codes.TIMEOUT, 'OBSERVE_POSE', False)


def test_old_pose_result_is_ignored():
    m = make(nav_only=False)
    m.handle(Start(now=0.0))
    near = of_type(m.handle(ready(1.0)), SendObservePose)[0]
    m.handle(ObservePoseResult(now=5.0, token=near.token, success=True))
    assert m.handle(ObservePoseResult(now=5.1, token=near.token, success=True)) == []
    assert m.state == State.OBSERVE_POSE             # far 결과를 계속 기다림


def test_clock_stopped_while_observe_pose_cancels():
    m = make(nav_only=False)
    m.handle(Start(now=0.0))
    pose = of_type(m.handle(ready(1.0)), SendObservePose)[0]
    cmds = m.handle(ClockStopped(now=3.0))
    assert of_type(cmds, CancelGoal) == [CancelGoal(token=pose.token)]
    assert record_of(cmds)['failed_stage'] == 'OBSERVE_POSE'


# ---- expected_position (interfaces.md 4.1) ----

def _all_aligns(m, goal_pose):
    """재정렬 한 번까지 보낸 Align 목표 모두."""
    aligns, handle = [], m.handle

    def recording(ev):
        cmds = handle(ev)
        aligns.extend(of_type(cmds, SendAlignGoal))
        return cmds

    m.handle = recording
    m.handle(Start(now=0.0))
    cmds = finish_poses(m, m.handle(ready(1.0, robot_pose=START)), 1.0)
    m.handle(NavResult(now=10.0, token=of_type(cmds, SendNavGoal)[0].token, status=NAV_SUCCEEDED))
    finish_poses(m, m.handle(PoseSample(now=10.5, pose=goal_pose, map_odom_stamp=10.5)), 10.5)
    finish_poses(m, m.handle(AlignResult(now=15.0, token=aligns[-1].token, success=True)), 15.0)
    cmds = m.handle(AlignResult(now=20.0, token=aligns[-1].token, success=True))
    m.handle(GraspResult(now=25.0, token=of_type(cmds, SendGraspGoal)[0].token, success=False,
                         error_code=codes.IK_FAILED))
    return aligns


def test_object_mode_every_align_has_expected_position():
    aligns = _all_aligns(make_object(nav_only=False), EXPECTED_GOAL)
    assert [a.standoff_m for a in aligns] == [0.40, 0.35, 0.32]
    assert [(a.expected_xy, a.expected_radius_m) for a in aligns] == [(OBJECT, 0.08)] * 3


def test_goal_mode_align_has_no_expected_position():
    aligns = _all_aligns(make(nav_only=False), GOAL)
    assert [(a.expected_xy, a.expected_radius_m) for a in aligns] == [(None, 0.0)] * 3


# ---- 주행 중 확인 (interfaces.md 5.5 v0.40) ----

def navigating_object(**overrides):
    """물체 (1.40, 0), 목표 (0.93, 0)으로 주행 중인 상태머신."""
    m = make(goal_x=None, goal_y=None, goal_yaw=None, object_x=1.4, object_y=0.0, **overrides)
    m.handle(Start(now=0.0))
    cmds = m.handle(ready(1.0, robot_pose=(0.0, 0.0, 0.0)))
    assert m.state == State.NAVIGATE
    return m, of_type(cmds, SendNavGoal)[0].token


def drive(m, x, now=5.0):
    return m.handle(PoseSample(now=now, pose=None if x is None else (x, 0.0, 0.0), map_odom_stamp=now))


def test_object_too_close_cancels_then_fails():
    m, token = navigating_object()
    assert drive(m, 0.0) == []
    assert drive(m, 1.01) == []                                    # 0.39 m
    assert drive(m, 1.03) == [CancelGoal(token=token)]             # 0.37 m
    assert m.state == State.CANCELING
    assert m.nav_guard.object_dist == pytest.approx(0.37)
    rec = record_of(m.handle(CancelDone(now=5.2, token=token)))
    assert m.state == State.FAILED
    assert (rec['error_code'], rec['detail'], rec['failed_stage']) == \
        (codes.NAV_FAILED, codes.OBJECT_TOO_CLOSE, 'NAVIGATE')


def test_guard_stop_wins_over_late_nav_success():
    # 취소와 도착 결과가 겹쳐도 실패로 남긴다
    m, token = navigating_object()
    drive(m, 0.0)
    drive(m, 1.03)
    rec = record_of(m.handle(NavResult(now=5.1, token=token, status=NAV_SUCCEEDED)))
    assert (rec['final_state'], rec['detail']) == ('FAILED', codes.OBJECT_TOO_CLOSE)


def test_guard_cancel_without_response_aborts():
    m, _ = navigating_object()
    drive(m, 0.0)
    drive(m, 1.03, now=5.0)
    assert m.handle(Tick(now=10.0)) == []
    rec = record_of(m.handle(Tick(now=10.1)))
    assert (rec['detail'], rec['cancel_no_response']) == (codes.OBJECT_TOO_CLOSE, True)


def test_pose_missing_while_navigating_is_ignored():
    m, _ = navigating_object()
    assert drive(m, None) == []
    assert m.state == State.NAVIGATE


def test_goal_mode_overshoot():
    m = make()
    token = to_navigate(m)
    for x in (0.0, 0.9, 1.29):
        assert m.handle(PoseSample(now=5.0, pose=(x, GOAL[1], 0.0), map_odom_stamp=5.0)) == []
    cmds = m.handle(PoseSample(now=6.0, pose=(1.31, GOAL[1], 0.0), map_odom_stamp=6.0))
    assert cmds == [CancelGoal(token=token)]
    rec = record_of(m.handle(CancelDone(now=6.2, token=token)))
    assert (rec['error_code'], rec['detail']) == (codes.NAV_FAILED, codes.OVERSHOOT)
