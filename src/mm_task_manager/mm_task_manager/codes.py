"""실패 코드 (docs/interfaces.md 5.3 + 임시 추가 코드)와 세부 원인."""

# interfaces.md 5.3
NAV_FAILED = 'NAV_FAILED'
OBJECT_NOT_FOUND = 'OBJECT_NOT_FOUND'
ALIGN_TIMEOUT = 'ALIGN_TIMEOUT'
TF_ERROR = 'TF_ERROR'                # 정렬 서버가 expected_position을 변환하지 못함 (재정렬 대상 아님)
IK_FAILED = 'IK_FAILED'
GRASP_MISS = 'GRASP_MISS'
GRASP_SLIP = 'GRASP_SLIP'
UNKNOWN = 'UNKNOWN'

# 임시 추가 (나중에 interfaces.md 5장에 반영)
NAV_NOT_READY = 'NAV_NOT_READY'

ALL_CODES = frozenset({
    NAV_FAILED, OBJECT_NOT_FOUND, ALIGN_TIMEOUT, TF_ERROR, IK_FAILED, GRASP_MISS,
    GRASP_SLIP, UNKNOWN, NAV_NOT_READY,
})

# 결과 기록의 detail (세부 원인)
ARRIVAL_CHECK = 'arrival_check'      # SUCCEEDED인데 위치가 목표 범위 밖 (가짜 성공을 잡는 주 확인)
TF_STALE = 'tf_stale'                # 상태머신이 받은 map→odom이 오래됨 (보조 확인)
OBJECT_TOO_CLOSE = 'object_too_close'   # 주행 중 물체에 너무 가까워짐 (5.5, nav_guard.py)
OVERSHOOT = 'overshoot'              # 주행 중 목표를 지나침 (5.5, nav_guard.py)
TIMEOUT = 'timeout'                  # 상태머신 쪽 제한 시간 초과
ABORTED = 'aborted'                  # Nav2 또는 관측 자세 서버가 실패로 끝냄
REJECTED = 'rejected'                # 목표 거부
CANCELED = 'canceled'                # 상태머신이 요청하지 않은 취소
CLOCK_STOPPED = 'clock_stopped'      # /clock 정지 (wall time 감시)
TARGET_POSE_STALE = 'target_pose_stale'   # 정렬 뒤 쓸 /perception/target_pose가 1 s 안에 없음 (OBJECT_NOT_FOUND, 3.3)

# NAV_NOT_READY의 detail: 마지막으로 확인된 준비 안 된 이유
LIFECYCLE_INACTIVE = 'lifecycle_inactive'
NAV_SERVER_UNAVAILABLE = 'nav_server_unavailable'
ALIGN_SERVER_UNAVAILABLE = 'align_server_unavailable'
OBSERVE_POSE_SERVER_UNAVAILABLE = 'observe_pose_server_unavailable'
NO_READY_STATUS = 'no_ready_status'
CMD_VEL_CONFLICT = 'cmd_vel_conflict'   # 자기 말고 /cmd_vel 발행자가 있음 (이전 실행 노드 등)
