# mm_task_manager

작업 상태머신: Nav2 이동 → 도착 확인 → 관측 자세(B) · 정렬(D) → 파지(B), 단계별 `/cmd_vel` 선택 (`docs/interfaces.md` 5.0)

> 작성 중. 실제 파지 서버(`/grasp/execute`)는 아직 없어서 파지는 mock으로만 확인했다.

## 작업 흐름 (interfaces.md 5.0, 5.6 v0.37)

```
WAIT_READY → 관측 자세 near → far → NAVIGATE(물체 앞 0.47 m) → VERIFY_ARRIVAL
  → 관측 자세 near → ALIGN 0.40 m → 관측 자세 pre_grasp → ALIGN 0.35 m → GRASP
```

| `nav_only` | `align_only` | 범위 |
|---|---|---|
| true (기본) | false | 도착 확인까지. 팔을 움직이지 않는다 |
| false | true | pre_grasp 정렬까지. 끝나면 팔은 pre_grasp 자세로 남는다 |
| false | false | 파지까지 |
| true | true | 시작할 때 오류 |

- 자세 전환 중 상태는 `OBSERVE_POSE`이고 `/cmd_vel`은 0이다. 자세를 연달아 바꿔도(near → far) 상태는 한 번만 발행한다
- far로 갈 때는 항상 near를 거친다 (pre_grasp ↔ far 직행은 그리퍼 끝이 라이다 앞을 지남)
- `nav_only: false`면 `/arm/observe_pose`와 `/servoing/align` 서버가 떠 있어야 출발한다. 관측 자세 서버는 `mm_bringup integration.launch.py`가 `execute:=true`로 띄우고, MoveIt2(`dofbot_moveit_config gazebo_moveit.launch.py`)는 따로 띄운다. MoveIt2가 없으면 서버는 떠 있어도 자세 전환이 실패한다 (`UNKNOWN` / `aborted`)

## 빌드

```bash
PYTHONNOUSERSITE=1 colcon build --packages-select mm_task_manager
```

`~/.local`에 setuptools를 따로 설치한 환경(예: ultralytics 설치)에서는 시스템 packaging과 충돌해 빌드가 실패하므로 `PYTHONNOUSERSITE=1`을 붙인다.

colcon test 실행 시에도 PYTHONNOUSERSITE=1 필요 (안 붙이면 테스트가 0개 실행되고도 이전 결과로 통과처럼 보일 수 있음)

## 실행

```bash
# 실제 Nav2와 함께 (Nav2는 standalone:=false로 따로 실행)
ros2 launch mm_task_manager task_manager.launch.py mission:=<미션 YAML>

# mock 시나리오 (Gazebo · Nav2 없이)
ros2 launch mm_task_manager mock_nav_only.launch.py scenario:=s1_normal out_dir:=<결과 폴더>
```

S12(goal 모드)는 `mission:=$(ros2 pkg prefix mm_task_manager)/share/mm_task_manager/config/mock/mission_goal_mode.yaml`을 같이 준다.

mock 결과: `<out_dir>/<scenario>.jsonl` (상태머신 결과), `<out_dir>/<scenario>.csv` (`/cmd_vel`, `/task_manager/state` 기록), `<out_dir>/<scenario>_goals.csv` (`mock_nav_server`가 받은 이동 목표)

| 시나리오 | 내용 | 기대 결과 |
|---|---|---|
| `s1_normal` | 정상 | SUCCEEDED, NAVIGATE 동안만 `/cmd_vel` 0.11 |
| `s2_fake_success` | SUCCEEDED인데 위치가 목표에서 1 m | `NAV_FAILED` / `arrival_check` |
| `s3_tf_stale` | 이동 중 `map→odom` 발행 중단 | `NAV_FAILED` / `tf_stale` |
| `s4_not_ready` | lifecycle 비활성 | `NAV_NOT_READY` / `lifecycle_inactive`, 목표 안 보냄 |
| `s5_timeout` | Nav 끝나지 않음 | 취소 → `NAV_FAILED` / `timeout` |
| `s6_cancel_no_response` | 취소 응답 없음 | `NAV_FAILED` / `timeout`, `aborted: true`, 이후 `/cmd_vel` 0 |
| `s7_cmd_stop` | 이동 중 `/nav2/cmd_vel` 끊김 | 0.5 s 안에 `/cmd_vel` 0, 이후 SUCCEEDED |
| `s8a_reject`, `s8b_aborted` | 목표 거부, ABORTED | `NAV_FAILED` / `rejected`, `aborted`, 재시도 없음 |
| `s9_clock_stop` | `/clock` 정지 | `UNKNOWN` / `clock_stopped`, `aborted: true`, 취소 요청 |
| `s10_cmd_vel_conflict` | 다른 `/cmd_vel` 발행자 있음 | `NAV_NOT_READY` / `cmd_vel_conflict`, 목표 안 보냄 |
| `s11_final_stop` | Nav가 끝난 뒤에도 `/nav2/cmd_vel` 발행 | 끝난 뒤 `/cmd_vel`은 0만, 약 1 s 뒤 `task_manager` 종료 |
| `s12_goal_mode` | goal 모드 (이동 목표 직접 지정) | SUCCEEDED, `nav_goal_mode` `goal` |
| `s13_object_diagonal` | 물체 (2.0, 1.0), 출발 (1.0, 0) | 목표 (1.53, 1.0, 0) (approach_yaw 0, 출발 방향과 무관), 도착 후 물체까지 0.47 m |
| `s14_object_behind` | 물체 (0.0, -0.5), 출발 (1.0, 0) | 목표 (-0.47, -0.5, 0) (물체 뒤로 돌아가 +x 방향으로 바라봄) |
| `s15_object_close` | 물체 (1.2, 0), 출발 (1.0, 0) | 뒤로 물러나는 목표 (0.73, 0, 0) |
| `s16_full_success` | 정렬 · 파지까지 정상 | SUCCEEDED, ALIGN 동안 `/servoing/cmd_vel`(0.03)이 `/cmd_vel`로 나감 |
| `s17_ik_retry_success` | `IK_FAILED` 1회 후 성공 | 재정렬 1회 (standoff 0.35 → 0.32), SUCCEEDED |
| `s18_ik_retry_exhausted` | `IK_FAILED` 3회 | 재정렬 2회 (0.35 → 0.32 → 0.335) 뒤 `IK_FAILED` |
| `s19_align_not_found` | 정렬 중 물체 놓침 | `OBJECT_NOT_FOUND`, Grasp 안 보냄 |
| `s20_align_timeout` | 정렬 서버 응답 없음 | `timeout_sec`(3.0) + 여유(1.0) 뒤 취소 → `ALIGN_TIMEOUT` / `timeout` |
| `s21_no_target_pose` | 정렬 뒤 `target_pose` 안 옴 | 1.0 s 뒤 `OBJECT_NOT_FOUND` / `target_pose_stale`, Grasp 안 보냄 |
| `s22_grasp_miss` | `GRASP_MISS` | 재정렬 없이 FAILED (재정렬은 `IK_FAILED`만) |
| `s23_target_far` | `target_pose` 0.40 m | 자세 순서는 S16과 같음 (물체 거리와 무관), SUCCEEDED |
| `s24_target_pose_filtered` | 정렬 뒤 `target_pose`가 차체 뒤쪽(x = -0.1)으로 옴 | 안전장치 필터가 거름(`ignored target_pose` 경고) → 1.0 s 뒤 `OBJECT_NOT_FOUND` / `target_pose_stale`, Grasp 안 보냄 |
| `s25_cancel_rejected` | Nav 끝나지 않음, 취소 요청 거부 (`hang_reject_cancel`) | `cancel_timeout_sec`(3.0 s) 동안 CANCELING → `NAV_FAILED` / `timeout`, `aborted: true`, `cancel ... not accepted` 경고 1번, 이후 `/cmd_vel` 0 |
| `s26_align_only` | `align_only: true` | near 0.40 → pre_grasp 0.35 정렬 뒤 SUCCEEDED, Grasp 안 보냄 |
| `s27_observe_pose_aborted` | 출발 전 far 전환 실패 | `UNKNOWN` / `aborted` (실패 단계 `OBSERVE_POSE`), 이동 목표 안 보냄 |
| `s28_observe_pose_timeout` | 도착 뒤 near 전환이 안 끝남 | 3.0 s 뒤 취소 → `UNKNOWN` / `timeout`, 정렬 안 함 |
| `s29_observe_pose_server_missing` | 관측 자세 서버 없음 | `NAV_NOT_READY` / `observe_pose_server_unavailable`, 이동 목표 안 보냄 |
| `s30_object_too_close` | 목표를 지나 물체 쪽으로 계속 감 (0.25 m/s) | 물체까지 0.38 m 안에서 멈추고 취소 → `NAV_FAILED` / `object_too_close` |
| `s31_overshoot` | goal 모드에서 목표를 지나 계속 감 | 목표에서 0.30 m 넘게 멀어지면 멈추고 취소 → `NAV_FAILED` / `overshoot` |
| `s32_is_active_response_lost` | `is_active` 첫 응답이 사라짐 | 2.0 s 뒤 다시 물어서 `SUCCEEDED` |

S1~S11은 기본 미션(object 모드, 물체 (1.40, 0))으로 돌고, 목표는 (0.93, 0, 0)이다 (이동 거리 0.40 + 0.07). mock 차체는 (1.0, 0)에 있어 도착 허용 오차(0.15 m) 안이다.

S16~S24, S26~S29는 `config/mock/full.yaml`(`nav_only: false`, 자세 전환 제한 3.0 s, 정렬 제한 3.0 + 1.0 s, 파지 제한 10 s)을 더하고 mock 4개를 같이 띄운다: `mock_observe_pose_server`(`/arm/observe_pose`, 호출마다 결과 지정, S29는 띄우지 않음), `mock_align_server`(`/servoing/align`, 호출마다 결과 지정, 정렬 중 `/servoing/cmd_vel` 발행), `mock_grasp_server`(`/grasp/execute`, 호출마다 결과 지정, 받은 목표 기록), `mock_target_pose`(`/perception/target_pose`, `base_link` (0.25, 0, 0.02), 10 Hz, 끌 수 있음). 수동 실행(`mock_nav_only.launch.py`)도 이 시나리오면 같은 설정과 mock을 띄우고 `task_manager`를 4 s 뒤에 시작한다. 목표 기록은 `<out_dir>/<scenario>_align_goals.csv`, `<scenario>_grasp_goals.csv`, `<scenario>_pose_goals.csv`.

mock 노드: `mock_clock`(`/clock`), `mock_lifecycle`(`is_active`), `mock_tf`(TF), `mock_nav_server`(`/navigate_to_pose`), `mock_cmd_publisher`(충돌용 `/cmd_vel`), `cmd_recorder`(`/cmd_vel`, `/task_manager/state` CSV). `task_manager`는 3 s 늦게 시작한다

- `mock_nav_server`의 `teleport_on_success: true`(S13~S15): 성공 직전에 시험 전용 토픽 `/mock/robot_pose`로 목표 위치를 보내고, `mock_tf`가 차체를 그 위치로 옮긴다. 계산한 목표에 실제로 도착한 것처럼 도착 확인까지 시험하기 위함. mock끼리만 쓰는 토픽이라 interfaces.md에는 넣지 않는다
- `mock_tf`의 `follow_cmd_vel: true`(S30, S31): mock 차체가 `/cmd_vel`을 따라 움직여서 실제로 멈춘 위치까지 확인한다

## 이동 목표 (미션 YAML)

`goal.*`와 `object.*` 중 정확히 하나만 쓴다 (둘 다, 둘 다 없음, 일부만 있으면 시작하지 않고 에러).

| 모드 | 파라미터 (map 기준) | 이동 목표 |
|---|---|---|
| goal | `goal.x`, `goal.y`, `goal.yaw` | 그대로 보냄 |
| object | `object.x`, `object.y`, `approach_yaw`(기본 0.0) | 물체에서 `near_standoff_m`(0.40) + `nav_standoff_margin_m`(0.07) = 0.47 m만큼 `approach_yaw` 반대쪽으로 떨어진 곳, yaw = `approach_yaw` (물체를 정면으로 바라봄, interfaces.md 5.5) |

- object 모드의 접근 방향은 미션의 `approach_yaw`(map 기준 rad, 기본 0.0)다. 0.0은 이 VM(ogre2+CPU 렌더링)의 카메라 회색 화면 버그(세계 yaw ±11° 밖)를 피하려고 고정한 값으로, 4개 물체 반복 시험으로 확정했다 (interfaces.md 5.5, 2026-11-23). `yaw_goal_tolerance` 0.125 rad 이하 유지가 전제다. 목표는 시작 확인을 통과할 때 한 번만 계산한다 (재정렬 때 다시 계산하지 않음)
- `approach_yaw`는 YAML에 `0.0`처럼 소수로 쓴다 (double 파라미터라 `0`으로 쓰면 타입 오류). NaN · inf면 시작하지 않고 에러, 범위 제한은 없음(`wrap_angle`로 정리)
- 출발 위치를 못 읽으면 시작 확인에서 `tf_stale`로 기다리고, 시간이 지나면 `NAV_NOT_READY`
- 차체가 이미 물체에 가까우면 뒤로 물러나는 목표가 된다
- 도착 확인은 실제로 보낸 목표와 비교한다. 결과 기록에 `goal`(보낸 목표), `nav_goal_mode`, `object`, `approach_distance`, `arrival.object_dist`(도착 후 물체까지 거리)를 남긴다

## 노드 `task_manager`

| 구분 | 이름 |
|---|---|
| 구독 | `/nav2/cmd_vel`, `/servoing/cmd_vel`, `/perception/target_pose` (`geometry_msgs/msg/PoseStamped`, `base_link`), `/clock`, TF (`map→odom`, `map→base_link`) |
| 발행 | `/cmd_vel` (10 Hz, 선택한 입력 또는 0), `/perception/target_class` (`transient_local`), `/task_manager/state` (`std_msgs/msg/String`, 현재 단계 이름, 바뀔 때만 발행, `transient_local`, interfaces.md 3장) |
| 서비스 클라이언트 | `/lifecycle_manager_localization/is_active`, `/lifecycle_manager_navigation/is_active` (1 s마다, 2 s 동안 응답이 없으면 다시 물음) |
| 액션 클라이언트 | `/navigate_to_pose`, `/arm/observe_pose` (`project_interfaces/action/ObservePose`), `/servoing/align` (`project_interfaces/action/Align`), `/grasp/execute` (`project_interfaces/action/Grasp`) |

- 정렬 · 파지 (`nav_only: false`): near 자세에서 `near_standoff_m`으로 1차 `Align`, pre_grasp 자세에서 `standoff_list` 첫 값으로 2차 `Align` → 성공하면 `Grasp`. `IK_FAILED`면 pre_grasp 자세 그대로 `max_realign`까지 `standoff_list`의 다음 값으로 다시 정렬한다 (interfaces.md 5.2). `timeout_sec` = `align_timeout_sec`
- 같은 클래스 물체 구분 (4.1): object 모드면 모든 `Align`에 `expected_position`(`map`, `object.x` · `object.y`)과 `expected_radius_m`(0.08)을 넣는다. goal 모드는 비워 둔다
- 관측 자세 전환이 거부 · 실패하거나 자세 하나가 `observe_pose_timeout_sec`(임시 60 s)를 넘으면 `UNKNOWN`(`rejected`, `aborted`, `timeout`), 실패 단계 `OBSERVE_POSE`로 끝낸다. 시간 초과면 취소를 보낸다
- 정렬 결과를 `align_timeout_sec` + `align_margin_sec` 안에 못 받으면 취소하고 `ALIGN_TIMEOUT` (4.1). 파지는 `grasp_timeout_sec`(임시 60 s)
- Grasp 목표의 `target_pose`: 정렬이 끝난 직후 바로 보내지 않고, 정렬 뒤 찍힌(stamp ≥ 정렬 완료 시각) 값 중 stamp 기준 `target_pose_max_age_sec`(1.0 s) 이내 값이 오면 그 값으로 보낸다. 1.0 s 안에 안 오면 `OBJECT_NOT_FOUND` / `target_pose_stale` (interfaces.md 3.3 미검출 규칙, `target_pose.py`). 기다리는 방식은 B 확인 전 구현 메모
- `/perception/target_pose` 안전장치 (C 제안, PR #1 댓글 2026-11-18): `frame_id`가 `base_link`가 아니거나, x · y · z에 NaN · inf가 있거나, x ≤ 0(차체 뒤쪽)인 메시지는 받자마자 무시한다. Grasp 목표 후보로 쓰지 않고 경고 로그만 남긴다 (5 s에 한 번, `target_pose.is_valid_target_pose`)
  - 추가 (C 제안, PR #1 댓글 2026-11-20): x가 `target_pose_max_x_m`(기본 2.0 m, 희선님 Far 관측 범위 기준 1차값, 원준님 실측 후 조정)보다 크거나, 직전에 통과한 x 대비 `target_pose_max_jump_m`(기본 0.1 m) 이상 튀면(양방향) 거른다. 직전 값이 없으면(첫 메시지) 점프는 안 본다. 걸러진 메시지는 직전 값을 바꾸지 않는다. 새 메시지 stamp가 마지막으로 통과한 메시지 stamp보다 `target_pose_max_age_sec`(1.0 s) 넘게 뒤(또는 거꾸로)면 직전 값을 지우고 첫 메시지처럼 본다 (물체를 놓쳤다 다시 잡았을 때 계속 걸러지지 않게). 경고 로그에 걸린 필터 이름(`frame_id`, `non_finite`, `x_not_positive`, `x_above_max`, `x_jump`)을 남긴다 (`target_pose.TargetPoseFilter`)
- 정렬 · 파지 서버가 목표를 거부하면 `UNKNOWN` / `rejected`

- 취소 요청이 거부(REJECTED)되면 취소 완료로 보지 않고 `cancel_timeout_sec`까지 기다린다 (목표가 계속 돌 수 있으므로). rclpy(Humble) 서버는 거부해도 `return_code`를 0(`ERROR_NONE`)으로 두고 `goals_canceling`에서만 빼므로, `return_code`가 0이어도 `goals_canceling`이 비어 있으면 거부로 본다 (S25).
- 시작 확인에서 자기 말고 `/cmd_vel` 발행자가 있으면 `ready_timeout_sec`까지 기다린 뒤 `NAV_NOT_READY` / `cmd_vel_conflict`로 끝낸다. 이전 실행 노드가 남아 0을 섞어 보내면 Nav2가 `Failed to make progress`로 실패하기 때문 (2026-11-09 확인). discovery를 기다리려고 시작 후 `ready_min_wait_sec`(1 s) 동안은 준비 판정을 하지 않는다.
- 끝나면(SUCCEEDED, FAILED, 실행 중단 모두) `/cmd_vel` 0을 `final_zero_sec`(1 s, wall time) 동안 보낸 뒤 노드가 스스로 종료한다. DiffDrive가 마지막 명령(0)을 유지하므로 차체는 서 있다 (실제 시뮬에서 종료 후 5 s odom 속도 0 확인).
- 종료(Ctrl-C) 시 `/cmd_vel` 0을 한 번 보낸다.
- 결과 기록(`result_log_path`)은 부가 기능이라 못 써도 실행을 막지 않는다. 노드가 뜰 때 경로를 확인해서 못 쓰면 `result log not writable` 에러 로그만 남기고 진행한다(빈 파일은 만들지 않음). 끝날 때 쓰기가 어떤 예외로든 실패하면 `result log write failed` 에러 로그에 기록 내용(JSON 한 줄, 안 되면 `repr`)을 같이 남기고, 상태 발행과 `/cmd_vel` 0 발행(final stop)은 그대로 한다 (`result_log.py`, `test_write_record.py`).

## 관측 자세 이동 `/arm/observe_pose`

- 액션: `project_interfaces/action/ObservePose` (interfaces.md 4.3). Goal `string pose_name` ("far", "near", "pre_grasp"), Result `bool success`, `string error_code`, Feedback 없음. 실제 서버는 `mm_grasp observe_pose_server`(B)
- 클라이언트: `observe_pose_client.py`의 `ObservePoseClient`. 목표 거부 `UNKNOWN` / `rejected`, 서버 실패 detail `aborted`, 취소되면 detail `canceled`. 취소는 `on_accepted`로 받은 goal handle로 한다
- mock: `mock_observe_pose_server` (`results`로 호출마다 success · hang · reject · 실패 코드 지정, 모르는 자세 이름은 거부). 단독 시험 `test/test_observe_pose_client.py`

## 구조

| 파일 | 내용 |
|---|---|
| `mm_task_manager/task_manager_node.py` | ROS 노드 (액션 · 서비스 · TF · 타이머 · `/cmd_vel` 발행) |
| `mm_task_manager/run.py` | 노드 실행 공통 함수 (SIGINT 처리) |
| `mm_task_manager/mocks/` | 시험용 mock 노드 |
| `config/mock/` | mock 시나리오 파라미터 |
| `mm_task_manager/machine.py` | 상태머신 로직 (rclpy 없음). 이벤트를 받아 명령 목록을 돌려준다 |
| `mm_task_manager/geometry.py` | 도착 오차, TF 신선도 판정 |
| `mm_task_manager/cmd_select.py` | 상태별 `/cmd_vel` 입력 선택, 입력 끊김 처리 |
| `mm_task_manager/retry.py` | IK 실패 후 재정렬 판정, 시도별 `standoff_m` |
| `mm_task_manager/mission.py` | 미션 파라미터 읽기 · 검증 |
| `mm_task_manager/result_log.py` | 결과 기록 (JSON 한 줄씩) |
| `mm_task_manager/codes.py` | 실패 코드, 세부 원인 |
| `mm_task_manager/target_pose.py` | Grasp에 넘길 `target_pose` 선택 (정렬 뒤 찍힌 1.0 s 이내 값, 없으면 미검출), 받는 쪽 안전장치 `is_valid_target_pose` |
| `mm_task_manager/observe_pose_client.py` | 관측 자세 이동 액션 클라이언트 |
| `config/mission_test_room.yaml` | 미션 파라미터 (임시값, TODO 표시) |

## 테스트

단위 테스트 (순수 로직, ROS 없이):

```bash
cd src/mm_task_manager
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test --ignore=test/launch
```

`~/.local`에 pytest를 따로 설치한 환경에서는 ROS의 `launch_testing` 플러그인과 충돌하므로 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`을 붙인다 (`visual_servoing` README 참고). `test/launch`는 launch_testing 플러그인이 있어야 하므로 제외한다. `test/test_observe_pose_client.py`는 클라이언트와 mock 서버를 실제로 띄우므로 ROS 환경(`source install/setup.bash`, `project_interfaces` 빌드)이 필요하다.

mock 시나리오 S1~S32 자동 시험 (launch_testing):

```bash
PYTHONNOUSERSITE=1 colcon test --packages-select mm_task_manager
PYTHONNOUSERSITE=1 colcon test-result --verbose
```

- 시나리오마다 mock 노드와 `task_manager`를 띄우고, `task_manager`가 스스로 끝나기를 45 s까지만 기다린다 (멈춘 시나리오가 전체를 막지 않음)
- 확인: 결과 기록 값, `/task_manager/state` 단계 순서, 0이 아닌 `/cmd_vel`은 NAVIGATE · ALIGN 동안에만, 끝난 뒤 0만 약 1 s 발행 후 종료, 시나리오별 조건, `mock_nav_server`가 받은 이동 목표(1 mm / 0.001 rad 이내), 이동 목표 모드와 물체까지 거리
- S16~S24, S26~S29 추가 확인: mock이 받은 관측 자세 순서, Align 목표(`standoff_m` 순서, `timeout_sec`, `expected_position` · 반경) · Grasp 목표(호출 수, `base_link`, pose 나이 1.0 s 이내), 재정렬 횟수 · 실패 단계, ALIGN 동안 `/servoing/cmd_vel` 전달. mock이 최대 4개 더 떠서 discovery가 늦으므로 `task_manager`는 4 s 늦게 시작한다
- 마지막 결과: `~/.ros/mm_task_manager/launch_test/<시나리오>/` (`result.jsonl`, `record.csv`, `goals.csv`, 정렬 · 파지 시나리오는 `align_goals.csv`, `grasp_goals.csv`, `pose_goals.csv`)
- JUnit 결과(`build/mm_task_manager/pytest.xml`)에는 launch 시험 파일 전체가 테스트 1개로 나온다. 실패하면 `log/latest_test/mm_task_manager/stdout_stderr.log`에 시나리오별 실패가 나온다
- `/task_manager/state`는 `transient_local` depth 21(`state_qos.py`)이라, 늦게 연결된 구독자도 지난 단계(최근 21개)를 받는다. 한 실행의 최대 메시지 수는 2 × `max_realign` + 12개(기본 16개: 재정렬 최대 + 시간 제한 취소)이고 여유 5를 더한 값이다. 예전 depth 10에서는 이 경로에서 IDLE · WAIT_READY를 잃었다. 구독하는 쪽도 depth 21 이상으로 받아야 한 번에 온 이력을 버리지 않는다. 예전 depth 1에서는 IDLE이 WAIT_READY에 덮여, 늦게 붙은 recorder가 IDLE을 못 받았다. 새로 뜬 `task_manager`가 발견되기까지 S16~S23에서 2~3 s 걸릴 때가 있어(시작 지연을 늘려도 안 줄어듦) WAIT_READY까지 놓친 적도 있어서, mock 설정(`config/mock/common.yaml`)은 `wait_state_subscribers: 1`로 `cmd_recorder`가 붙은 뒤 출발하게도 한다(기본값 0이면 기다리지 않음). 구독자가 끝내 안 붙어도 시간 제한은 없고, 기다리는 동안 5 s(wall)마다 `still waiting for /task_manager/state subscribers` 경고를 남긴다(`start_gate.SubscriberWait`). 단계 순서는 IDLE부터 정확히 비교한다

## 실패 코드

`docs/interfaces.md` 5.3 코드에 아래를 임시로 추가했다 (나중에 5장에 반영).

| 코드 | 의미 |
|---|---|
| `NAV_NOT_READY` | 제한 시간 안에 Nav2 활성화 · `map→odom` · `/navigate_to_pose` 서버(`nav_only: false`면 정렬 · 관측 자세 서버도)가 준비되지 않음. 목표를 보내지 않음 |

`NAV_FAILED`의 세부 원인은 결과 기록의 `detail`에 남긴다: `arrival_check`, `tf_stale`, `object_too_close`, `overshoot`, `timeout`, `aborted`, `rejected`, `canceled`

`OBJECT_NOT_FOUND`는 정렬 서버(D)가 돌려준 경우 detail이 비어 있고, 상태머신이 정렬 뒤 `target_pose`를 못 받은 경우 `target_pose_stale`이다

## 주행 중 확인

`NAVIGATE` 동안 10 Hz로 `map→base_link`를 보고, 걸리면 바로 `/cmd_vel` 0, 이동 취소, `NAV_FAILED` (interfaces.md 5.5 v0.40, `nav_guard.py`). 그때의 거리는 경고 로그(`stopped while navigating`)에 남는다.

- `object_too_close` (object 모드): 물체까지 거리 < min(`object_stop_distance_m` 0.38, 이번 주행에서 가장 멀었던 거리 − `object_stop_slack_m` 0.03). 뒤쪽 값은 이전 실행이 끝난 자리(물체에서 약 0.36 m)에서 출발할 때 바로 걸리지 않게 하려는 것
- `overshoot`: 목표 `overshoot_near_m`(0.15) 안에 들어온 뒤 `overshoot_far_m`(0.30) 넘게 멀어짐
- `controller_server`가 받는 TF만 멈추는 경우(추정, `mm_navigation` README의 TF 멈춤)에 물체를 밀지 않으려는 안전장치다. 상태머신이 받는 TF도 같이 멈추면 못 잡는다
- `object_stop_distance_m`이 정상 도착 범위(이동 거리 − Nav2 허용 0.05 m)와 겹치면 시작할 때 오류

## 도착 확인과 가짜 성공

Nav2가 SUCCEEDED를 돌려줘도 `map→base_link`를 목표와 비교한다 (±0.15 m, ±0.35 rad). `/amcl_pose`는 움직여야 갱신되므로 쓰지 않는다.

- 가짜 성공을 실제로 잡는 것은 `arrival_check`(위치 비교)다.
- 지금까지 본 가짜 성공(`mm_navigation/README.md`)은 controller_server가 받는 TF가 멈춰서 생긴 것으로 추정된다. 그때 상태머신이 받는 TF는 멀쩡할 수 있으므로 `tf_stale`(상태머신 쪽 TF 신선도 확인)만으로는 잡지 못할 수 있다. `tf_stale`은 보조 확인이다.
- AMCL은 `map→odom` 시각을 `transform_tolerance`(1.0 s)만큼 미래로 찍으므로, 미래 시각은 신선한 것으로 본다.

## 재시도

- 시작 실패, Nav 실패는 같은 실행에서 재시도하지 않는다.
- IK 실패(`IK_FAILED`)만 재정렬한다: 최대 2회, 시도마다 `standoff_list`의 다음 값 사용 (5.2)
- 시간 초과로 취소했는데 취소 응답이 `cancel_timeout_sec` 안에 안 오면 실행을 중단한다 (`aborted: true`). 그동안 `/cmd_vel`은 0이다.

## /clock 정지 감시

시간 제한은 sim time으로 잰다. Gazebo가 멈추면 sim time 타이머도 멈추므로, steady clock 타이머(wall time)로 `/clock` 수신을 감시하고 `clock_watchdog_sec` 넘게 안 오면 `UNKNOWN` / `clock_stopped`로 끝낸다. (Humble rclpy `create_timer(..., clock=Clock(clock_type=ClockType.STEADY_TIME))`가 `/clock` 없이도 동작하는 것 확인)

## TODO (팀 답변 대기, 지금은 파라미터로 둠)

| 항목 | 파라미터 | 담당 |
|---|---|---|
| 상태머신 쪽 Align 시간 초과 코드 | `align_sm_timeout_code` | 팀 |
| Align `timeout_sec` 값 | `align_timeout_sec` | D |
| Grasp 제한 시간 · 코드 | `grasp_timeout_sec`, `grasp_timeout_code` | B |
| `target_pose` 신선도 | `target_pose_max_age_sec` | C, B |
| 시도별 `standoff_m` | `standoff_list` [0.35, 0.32, 0.335] 임시값 (하한 0.32 m, 실제 파지 시험 뒤 확정) | A, B, D |
| 관측 자세 전환 제한 시간 | `observe_pose_timeout_sec` 60 s 임시값 | A |
