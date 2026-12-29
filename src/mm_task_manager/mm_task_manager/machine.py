"""작업 상태머신 로직 (rclpy 없음).

노드가 이벤트(결과, 시각, TF 샘플)를 handle()에 넣으면, 해야 할 명령 목록을 돌려준다.
시각은 모두 sim time 초(float). /cmd_vel 선택은 cmd_select.source_for(machine.state)로 정한다.
"""

import math
from dataclasses import dataclass, field
from typing import Optional, Tuple

from mm_task_manager import codes
from mm_task_manager.geometry import approach_goal, arrival_error, arrival_ok, tf_fresh
from mm_task_manager.nav_guard import NavGuard
from mm_task_manager.retry import REALIGN, after_grasp_failure, standoff_for
from mm_task_manager.states import TERMINAL_STATES, State

# NavResult.status
NAV_SUCCEEDED = 'succeeded'
NAV_ABORTED = 'aborted'
NAV_CANCELED = 'canceled'
NAV_REJECTED = 'rejected'

_NAV_FAIL_DETAIL = {
    NAV_ABORTED: codes.ABORTED,
    NAV_CANCELED: codes.CANCELED,
    NAV_REJECTED: codes.REJECTED,
}

# 관측 자세 이름 (interfaces.md 5.6)
FAR = 'far'
NEAR = 'near'
PRE_GRASP = 'pre_grasp'

# 목표가 진행 중인 상태 (/clock 정지 시 취소 대상). CANCELING은 이미 취소를 보냈으므로 제외
_GOAL_STATES = (State.OBSERVE_POSE, State.NAVIGATE, State.ALIGN, State.GRASP)


# ---- 이벤트 ----

@dataclass(frozen=True)
class Start:
    now: float


@dataclass(frozen=True)
class Tick:
    now: float


@dataclass(frozen=True)
class ReadyStatus:
    now: float
    localization_active: Optional[bool]     # None = 아직 응답 없음
    navigation_active: Optional[bool]
    nav_server_ready: bool
    map_odom_stamp: Optional[float]         # None = 조회 실패
    cmd_vel_other_publishers: int = 0       # 자기 말고 /cmd_vel 발행자 수
    robot_pose: Optional[Tuple[float, float, float]] = None   # map→base_link, object 모드 출발 위치
    align_server_ready: bool = False            # 아래 둘은 nav_only면 보지 않음
    observe_pose_server_ready: bool = False


@dataclass(frozen=True)
class NavResult:
    now: float
    token: int
    status: str


@dataclass(frozen=True)
class PoseSample:
    now: float
    pose: Optional[Tuple[float, float, float]]   # map→base_link (x, y, yaw), None = 조회 실패
    map_odom_stamp: Optional[float]


@dataclass(frozen=True)
class AlignResult:
    now: float
    token: int
    success: bool
    error_code: str = ''
    detail: str = ''


@dataclass(frozen=True)
class GraspResult:
    now: float
    token: int
    success: bool
    error_code: str = ''
    detail: str = ''


@dataclass(frozen=True)
class ObservePoseResult:
    now: float
    token: int
    success: bool
    error_code: str = ''
    detail: str = ''        # rejected, aborted, canceled


@dataclass(frozen=True)
class CancelDone:
    now: float
    token: int


@dataclass(frozen=True)
class ClockStopped:
    now: float      # 마지막으로 받은 sim time


# ---- 명령 ----

@dataclass(frozen=True)
class PublishTargetClass:
    target_class: str


@dataclass(frozen=True)
class SendNavGoal:
    token: int
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class SendAlignGoal:
    token: int
    target_class: str
    standoff_m: float
    timeout_sec: float
    expected_xy: Optional[Tuple[float, float]] = None   # map 기준 물체 위치, None = 안 보냄 (4.1)
    expected_radius_m: float = 0.0


@dataclass(frozen=True)
class SendGraspGoal:
    token: int
    target_class: str
    max_pose_age_sec: float     # 노드가 /perception/target_pose 신선도 확인에 사용


@dataclass(frozen=True)
class SendObservePose:
    token: int
    pose_name: str


@dataclass(frozen=True)
class CancelGoal:
    token: int


@dataclass(frozen=True)
class WriteRecord:
    record: dict = field(hash=False)


@dataclass
class _PendingFailure:
    error_code: str
    detail: str
    stage: State


class TaskMachine:

    def __init__(self, mission, run_id):
        self.m = mission
        self.run_id = run_id
        self.state = State.IDLE

        self._token = 0
        self._active_token = None
        self._deadline = None
        self._settle_until = None
        self._pending = None
        self._ready_reason = codes.NO_READY_STATUS

        self._realign_count = 0
        self._pose_queue = []               # 이어서 보낼 관측 자세
        self._after_poses = None            # 자세 전환이 다 끝나면 부를 함수(now) → 명령 목록
        self._near_aligned = False          # near 1차 정렬을 마쳤는지
        self._poses_requested = []
        self._standoffs_used = []           # near 1차 정렬 포함, 보낸 순서대로
        self._arrival = None
        self._start_time = None
        # 이동 목표 (x, y, yaw): goal 모드는 미션 값, object 모드는 출발할 때 계산 (5.5)
        self._object_mode = mission.nav_goal_mode == 'object'
        self._nav_goal = None if self._object_mode else (
            mission.goal_x, mission.goal_y, mission.goal_yaw)
        self.nav_guard = None               # 주행 중 확인 (5.5), 이동 목표를 보낼 때 만듦
        self._state_entered = None
        self._durations = {}

    # ---- 진입점 ----

    def handle(self, event):
        if self.state in TERMINAL_STATES:
            return []
        if self.state == State.IDLE:
            return self._on_start(event) if isinstance(event, Start) else []
        if isinstance(event, ClockStopped):
            return self._on_clock_stopped(event)

        handler = {
            State.WAIT_READY: self._wait_ready,
            State.OBSERVE_POSE: self._observe_pose,
            State.NAVIGATE: self._navigate,
            State.VERIFY_ARRIVAL: self._verify_arrival,
            State.ALIGN: self._align,
            State.GRASP: self._grasp,
            State.CANCELING: self._canceling,
        }[self.state]
        return handler(event)

    # ---- 상태별 처리 ----

    def _on_start(self, ev):
        self._start_time = ev.now
        self._enter(State.WAIT_READY, ev.now)
        self._deadline = ev.now + self.m.ready_timeout_sec
        return [PublishTargetClass(target_class=self.m.target_class)]

    def _wait_ready(self, ev):
        if isinstance(ev, ReadyStatus):
            if ev.now - self._start_time < self.m.ready_min_wait_sec:
                return []                   # discovery 대기
            reason = self._not_ready_reason(ev)
            if reason is None:
                self._set_nav_goal(ev.robot_pose)
                if self.m.nav_only:
                    return self._send_nav(ev.now)
                # 이전 실행의 팔 자세를 모르므로 near를 거쳐 far로 (라이다 앞을 지나지 않게, 5.6)
                return self._start_poses(ev.now, [NEAR, FAR], self._send_nav)
            self._ready_reason = reason
            return []
        if isinstance(ev, Tick) and ev.now > self._deadline:
            return self._finish(State.FAILED, ev.now, codes.NAV_NOT_READY, self._ready_reason,
                                failed_stage=State.WAIT_READY)
        return []

    def _observe_pose(self, ev):
        if isinstance(ev, ObservePoseResult) and ev.token == self._active_token:
            if not ev.success:
                return self._finish(State.FAILED, ev.now, codes.UNKNOWN, ev.detail or codes.ABORTED,
                                    failed_stage=State.OBSERVE_POSE)
            if self._pose_queue:
                return self._send_next_pose(ev.now)
            return self._after_poses(ev.now)
        if isinstance(ev, Tick) and ev.now > self._deadline:
            return self._start_cancel(ev.now, codes.UNKNOWN, State.OBSERVE_POSE)
        return []

    def _navigate(self, ev):
        if isinstance(ev, NavResult) and ev.token == self._active_token:
            if ev.status == NAV_SUCCEEDED:
                self._enter(State.VERIFY_ARRIVAL, ev.now)
                self._active_token = None
                self._settle_until = ev.now + self.m.settle_sec
                return []
            detail = _NAV_FAIL_DETAIL.get(ev.status, codes.UNKNOWN)
            return self._finish(State.FAILED, ev.now, codes.NAV_FAILED, detail,
                                failed_stage=State.NAVIGATE)
        if isinstance(ev, PoseSample):
            detail = self.nav_guard.check(ev.pose)
            if detail is not None:
                return self._start_cancel(ev.now, codes.NAV_FAILED, State.NAVIGATE, detail)
            return []
        if isinstance(ev, Tick) and ev.now > self._deadline:
            return self._start_cancel(ev.now, codes.NAV_FAILED, State.NAVIGATE)
        return []

    def _verify_arrival(self, ev):
        if not isinstance(ev, PoseSample) or ev.now < self._settle_until:
            return []
        if ev.pose is None or not tf_fresh(ev.map_odom_stamp, ev.now, self.m.tf_max_age_sec):
            return self._finish(State.FAILED, ev.now, codes.NAV_FAILED, codes.TF_STALE,
                                failed_stage=State.VERIFY_ARRIVAL)
        dist, yaw_err = arrival_error(self._nav_goal, ev.pose)
        object_dist = (math.hypot(self.m.object_x - ev.pose[0], self.m.object_y - ev.pose[1])
                       if self._object_mode else None)
        self._arrival = {'dist': dist, 'yaw_err': yaw_err, 'pose': list(ev.pose),
                         'object_dist': object_dist}
        if not arrival_ok(dist, yaw_err, self.m.arrival_xy_tol, self.m.arrival_yaw_tol):
            return self._finish(State.FAILED, ev.now, codes.NAV_FAILED, codes.ARRIVAL_CHECK,
                                failed_stage=State.VERIFY_ARRIVAL)
        if self.m.nav_only:
            return self._finish(State.SUCCEEDED, ev.now)
        return self._start_poses(ev.now, [NEAR], self._send_align)

    def _align(self, ev):
        if isinstance(ev, AlignResult) and ev.token == self._active_token:
            if ev.success:
                if not self._near_aligned:
                    self._near_aligned = True
                    return self._start_poses(ev.now, [PRE_GRASP], self._send_align)
                if self.m.align_only:
                    return self._finish(State.SUCCEEDED, ev.now)
                return self._send_grasp(ev.now)
            return self._finish(State.FAILED, ev.now, ev.error_code or codes.UNKNOWN, ev.detail,
                                failed_stage=State.ALIGN)
        if isinstance(ev, Tick) and ev.now > self._deadline:
            return self._start_cancel(ev.now, self.m.align_sm_timeout_code, State.ALIGN)
        return []

    def _grasp(self, ev):
        if isinstance(ev, GraspResult) and ev.token == self._active_token:
            if ev.success:
                return self._finish(State.SUCCEEDED, ev.now)
            code = ev.error_code or codes.UNKNOWN
            if after_grasp_failure(code, self._realign_count, self.m.max_realign) == REALIGN:
                self._realign_count += 1
                return self._send_align(ev.now)
            return self._finish(State.FAILED, ev.now, code, ev.detail, failed_stage=State.GRASP)
        if isinstance(ev, Tick) and ev.now > self._deadline:
            return self._start_cancel(ev.now, self.m.grasp_timeout_code, State.GRASP)
        return []

    def _canceling(self, ev):
        p = self._pending
        token_done = (isinstance(ev, CancelDone)
                      or isinstance(ev, (ObservePoseResult, NavResult, AlignResult,
                                          GraspResult)))
        if token_done and ev.token == self._active_token:
            return self._finish(State.FAILED, ev.now, p.error_code, p.detail,
                                failed_stage=p.stage)
        if isinstance(ev, Tick) and ev.now > self._deadline:
            return self._finish(State.FAILED, ev.now, p.error_code, p.detail,
                                failed_stage=p.stage, aborted=True, cancel_no_response=True)
        return []

    def _on_clock_stopped(self, ev):
        cmds = []
        if self.state in _GOAL_STATES and self._active_token is not None:
            cmds.append(CancelGoal(token=self._active_token))
        stage = self._pending.stage if self.state == State.CANCELING else self.state
        cmds += self._finish(State.FAILED, ev.now, codes.UNKNOWN, codes.CLOCK_STOPPED,
                             failed_stage=stage, aborted=True)
        return cmds

    # ---- 도우미 ----

    def _not_ready_reason(self, ev):
        if ev.cmd_vel_other_publishers > 0:
            return codes.CMD_VEL_CONFLICT
        if ev.localization_active is not True or ev.navigation_active is not True:
            return codes.LIFECYCLE_INACTIVE
        if not ev.nav_server_ready:
            return codes.NAV_SERVER_UNAVAILABLE
        if not self.m.nav_only:
            if not ev.align_server_ready:
                return codes.ALIGN_SERVER_UNAVAILABLE
            if not ev.observe_pose_server_ready:
                return codes.OBSERVE_POSE_SERVER_UNAVAILABLE
        if not tf_fresh(ev.map_odom_stamp, ev.now, self.m.tf_max_age_sec):
            return codes.TF_STALE
        if self._object_mode and ev.robot_pose is None:
            return codes.TF_STALE               # 출발 위치(map→base_link)를 못 읽음
        return None

    def _new_token(self):
        self._token += 1
        self._active_token = self._token
        return self._token

    def _start_poses(self, now, poses, then):
        """poses를 차례로 보내고 모두 성공하면 then(now). 연달아 바꿔도 상태는 OBSERVE_POSE 한 번."""
        self._enter(State.OBSERVE_POSE, now)
        self._pose_queue = list(poses)
        self._after_poses = then
        return self._send_next_pose(now)

    def _send_next_pose(self, now):
        pose = self._pose_queue.pop(0)
        self._poses_requested.append(pose)
        self._deadline = now + self.m.observe_pose_timeout_sec      # 자세 하나당
        return [SendObservePose(token=self._new_token(), pose_name=pose)]

    def _set_nav_goal(self, robot_pose):
        if self._object_mode:
            self._nav_goal = approach_goal((self.m.object_x, self.m.object_y), robot_pose,
                                           self.m.approach_distance, approach_yaw=self.m.approach_yaw)

    def _send_nav(self, now):
        self._enter(State.NAVIGATE, now)
        self._deadline = now + self.m.nav_timeout_sec
        x, y, yaw = self._nav_goal
        self.nav_guard = NavGuard(
            self.m, (x, y), (self.m.object_x, self.m.object_y) if self._object_mode else None)
        return [SendNavGoal(token=self._new_token(), x=x, y=y, yaw=yaw)]

    def _send_align(self, now):
        self._enter(State.ALIGN, now)
        self._deadline = now + self.m.align_timeout_sec + self.m.align_margin_sec
        # near 1차 정렬 → pre_grasp 2차 정렬 · 재정렬 (5.6, 5.2)
        standoff = (standoff_for(self._realign_count, self.m.standoff_list) if self._near_aligned
                    else self.m.near_standoff_m)
        self._standoffs_used.append(standoff)
        return [SendAlignGoal(token=self._new_token(), target_class=self.m.target_class,
                              standoff_m=standoff, timeout_sec=self.m.align_timeout_sec,
                              expected_xy=((self.m.object_x, self.m.object_y)
                                           if self._object_mode else None),
                              expected_radius_m=(self.m.expected_radius_m
                                                 if self._object_mode else 0.0))]

    def _send_grasp(self, now):
        self._enter(State.GRASP, now)
        self._deadline = now + self.m.grasp_timeout_sec
        return [SendGraspGoal(token=self._new_token(), target_class=self.m.target_class,
                              max_pose_age_sec=self.m.target_pose_max_age_sec)]

    def _start_cancel(self, now, error_code, stage, detail=codes.TIMEOUT):
        self._pending = _PendingFailure(error_code, detail, stage)
        self._enter(State.CANCELING, now)
        self._deadline = now + self.m.cancel_timeout_sec
        return [CancelGoal(token=self._active_token)]

    def _enter(self, state, now):
        if self._state_entered is not None:
            name = self.state.value
            self._durations[name] = self._durations.get(name, 0.0) + now - self._state_entered
        self.state = state
        self._state_entered = now

    def _finish(self, final_state, now, error_code='', detail='', failed_stage=None,
                aborted=False, cancel_no_response=False):
        self._enter(final_state, now)
        self._active_token = None
        record = {
            'run_id': self.run_id,
            'target_class': self.m.target_class,
            'goal': list(self._nav_goal) if self._nav_goal is not None else None,
            'nav_goal_mode': self.m.nav_goal_mode,
            'object': [self.m.object_x, self.m.object_y] if self._object_mode else None,
            'approach_distance': self.m.approach_distance if self._object_mode else None,
            'nav_only': self.m.nav_only,
            'align_only': self.m.align_only,
            'final_state': final_state.value,
            'error_code': error_code,
            'detail': detail,
            'failed_stage': failed_stage.value if failed_stage else '',
            'aborted': aborted,
            'cancel_no_response': cancel_no_response,
            'realign_count': self._realign_count,
            'observe_poses': list(self._poses_requested),
            'standoffs_used': list(self._standoffs_used),
            'arrival': self._arrival,
            'stage_durations': dict(self._durations),
            'start_time': self._start_time,
            'end_time': now,
        }
        return [WriteRecord(record=record)]
