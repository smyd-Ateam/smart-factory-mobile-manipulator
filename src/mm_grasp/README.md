# mm_grasp — MoveIt2 기반 로봇팔 제어 및 자동 파지

## 1. 개요

ROS 2와 MoveIt2를 활용하여 Gazebo 환경에서 DOFBOT 로봇팔과
그리퍼를 제어하는 패키지입니다.

현재 구현된 기능은 다음과 같습니다.

- MoveIt2 기반 경로 계획 및 충돌 검사
- ros2_control 기반 로봇팔 및 그리퍼 제어
- ObservePose 액션 서버
- 그리퍼 평행 파지 패드 적용
- 동적 블록 생성 및 자동 파지
- 물체 인양, 유지, 해제 및 Home 복귀

## 2. 개발 환경

| 항목 | 환경 |
|---|---|
| OS | Ubuntu 22.04 (WSL2) |
| ROS 2 | Humble |
| Simulator | Gazebo Fortress |
| Motion Planning | MoveIt2 |
| Controller | ros2_control |
| Simulation Bridge | ros_gz |
| Physics Control | gz_ros2_control |

## 3. 최초 빌드

위 개발 환경 및 관련 ROS 패키지가 설치되어 있어야 합니다.
모든 명령은 저장소 루트에서 실행합니다.

ObservePose 액션 정의는 현재 PR #5의 인터페이스를 사용합니다.
아래 명령은 해당 커밋에서 project_interfaces 패키지만 추출합니다.

```bash
(
set -eo pipefail

source /opt/ros/humble/setup.bash

rev=84c3db8e0f59f83a0da21b2b33c16c8615db9abd

git cat-file -e "$rev^{commit}" 2>/dev/null ||
    git fetch origin refs/pull/5/head

mkdir -p build

dep=$(mktemp -d "$PWD/build/observe.XXXXXXXX")

git archive "$rev" src/project_interfaces |
    tar -x -C "$dep"

PYTHONNOUSERSITE=1 colcon build \
    --symlink-install \
    --base-paths src "$dep/src/project_interfaces" \
    --packages-select \
    project_interfaces \
    dofbot_description \
    mm_description \
    dofbot_moveit_config \
    mm_grasp
)
```

## 4. 공통 환경 설정

다른 ROS 작업공간이나 개인 모델 경로가 적용되지 않은
새 터미널 3개를 준비합니다.

각 터미널에서 저장소 루트로 이동한 뒤 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash

export ROS_DOMAIN_ID=79
export IGN_PARTITION=mm_pad_79
export PYTHONNOUSERSITE=1

ros2 pkg prefix dofbot_description

ros2 interface show project_interfaces/action/ObservePose
```

dofbot_description의 경로가 현재 작업공간의
install/dofbot_description인지 확인합니다.

현재 자동 파지 실험은 ROS_DOMAIN_ID=79와
IGN_PARTITION=mm_pad_79를 사용합니다.

## 5. Gazebo 실행 — 터미널 1

```bash
ros2 launch mm_description sim.launch.py \
    world:=test_room.sdf \
    software_gl:=true \
    render_engine:=ogre2 \
    headless:=false \
    rviz:=false
```

로봇 생성 및 컨트롤러 활성화를 기다립니다.

## 6. MoveIt2 실행 — 터미널 2

```bash
ros2 launch dofbot_moveit_config \
    gazebo_moveit.launch.py \
    rviz:=false
```

MoveIt2 실행 후 Planning Scene에 test_floor가
등록되었는지 확인합니다.

## 7. 실행 전 확인 — 터미널 3

```bash
ign model --list

ros2 control list_controllers \
    -c /controller_manager

ros2 service call /get_planning_scene \
    moveit_msgs/srv/GetPlanningScene \
    '{components: {components: 20}}'
```

확인 사항

- Gazebo 월드 이름은 test_room
- 로봇 모델 이름은 mm_robot
- dofbot_arm_controller 활성화
- gripper_controller 활성화
- Planning Scene에 test_floor 등록
- 기존 부착 물체 없음
- 최초 실행 시 grasp_block 없음
- 로봇팔 Home 자세 및 차체 정지

준비가 완료되면 Gazebo를 일시정지합니다.

## 8. 전체 자동 파지 실행 — 터미널 3

```bash
ros2 run mm_grasp grasp_cycle --execute
```

첫 실행 시 동적 블록을 자동 생성합니다.

| 순서 | 동작 |
|---|---|
| 1 | 블록 생성 및 위치 확인 |
| 2 | 경로 계획 및 충돌 검사 |
| 3 | 그리퍼 개방 및 접근 |
| 4 | 수직 하강 |
| 5 | 물체 파지 |
| 6 | 50 mm 인양 |
| 7 | 3초간 파지 유지 |
| 8 | 수직 하강 및 물체 해제 |
| 9 | 수직 후퇴 및 Home 복귀 |

블록이 이미 준비된 경우 다음 명령으로
관절 이동 없이 사전 검사를 수행할 수 있습니다.

```bash
ros2 run mm_grasp grasp_cycle
```

정상 실행 시 다음 로그를 확인할 수 있습니다.

```text
LIFT PASS: 50.0
3 SECOND HOLD PASS
BLOCK SETTLED
CYCLE PASS | HOME | BLOCK STABLE
```

실행 중 다른 로봇팔 및 그리퍼 제어 명령을 보내지 않습니다.
오류 발생 시 Gazebo를 일시정지하고 로봇과 블록의 상태,
Planning Scene을 확인한 뒤 재시도합니다.

## 9. ObservePose 액션 서버

자동 파지와 별도로 관측 자세 전환을 시험할 수 있습니다.

Gazebo를 재생하고 다른 로봇팔 제어를 종료한 상태에서 실행합니다.

### 서버 실행

```bash
ros2 run mm_grasp observe_pose_server \
    --ros-args \
    -p use_sim_time:=true \
    -p execute:=true
```

### 액션 인터페이스

| 항목 | 내용 |
|---|---|
| Action name | /arm/observe_pose |
| Action type | project_interfaces/action/ObservePose |
| Goal | string pose_name |
| Result | bool success, string error_code |

### 지원 자세

| pose_name | 용도 |
|---|---|
| far | 원거리 물체 탐색 |
| near | 근거리 물체 인식 및 1차 정렬 |
| pre_grasp | 2차 정렬 및 파지 준비 |

### 호출 예시

별도 터미널에서 공통 환경 설정 후 실행합니다.
아래 명령을 실행하면 Gazebo 로봇팔이 이동합니다.

```bash
ros2 action send_goal \
    /arm/observe_pose \
    project_interfaces/action/ObservePose \
    "{pose_name: near}"
```

## 10. 자동 파지 검증 결과

2026-12-22 Gazebo 시뮬레이션 기준

| 항목 | 결과 |
|---|---|
| 물체 크기 | 25 × 25 × 40 mm |
| 물체 질량 | 30 g |
| 목표 인양 높이 | 50 mm |
| 측정 인양 높이 | 49.9999 mm |
| 파지 유지 시간 | 3초 (Simulation Time) |
| 측정 미끄러짐 속도 | 0.0 mm/s (로그 표시 정밀도 기준) |
| 물체 해제 | 성공 |
| Home 복귀 | 성공 |

### STEP 20 반복 파지 및 소요 시간 측정

정지된 차체에서 Gazebo의 동적 블록을 대상으로
전체 자동 파지 과정을 반복 수행했습니다.

#### 실험 조건

| 항목 | 설정 |
|---|---|
| 물체 크기 | 25 × 25 × 40 mm |
| 물체 질량 | 30 g |
| 그리퍼 개방 각도 | -1.130 rad |
| 그리퍼 파지 각도 | -1.1695 rad |
| 목표 인양 높이 | 50 mm |
| 파지 유지 시간 | 3초 (Simulation Time) |
| 집계 대상 | 정상 완료한 5회 |

#### 소요 시간 측정 결과

| 구간 | 실제 경과 평균(초) | 표본 표준편차(초) | 실제 경과 범위(초) | 시뮬레이션 범위(초) |
|---|---:|---:|---:|---:|
| 접근 시작 → 50 mm 인양 | 137.479 | 6.453 | 126.460–142.661 | 50.300–53.300 |
| 접근 시작 → 3초 유지 완료 | 155.789 | 7.895 | 142.771–162.191 | 53.300–56.300 |
| 전체 실행 → Home 복귀 및 안정 확인 | 308.734 | 15.962 | 284.269–322.024 | 106.300–110.100 |

- 정상 완료한 5회에서 50 mm 인양, 3초 유지, 해제 및 Home 복귀를 확인했습니다.
- 통신 오류로 중단된 실행은 소요 시간 집계에서 제외했습니다.
- 회차별 초기 상태와 통신 복구 코드 적용 여부에 차이가 있습니다.
- 실제 경과 시간에는 경로 계획, 충돌 검사 및 통신 대기 시간이 포함됩니다.
- 자율주행과 통합할 때는 파지 완료 신호를 기준으로 이동하도록 구현할 예정입니다.

### STEP 20 Gazebo 통신 안정성 개선

Gazebo 제어 서비스의 응답 시간 초과로 자동 파지 과정이
중단되는 문제를 개선했습니다.

- ROS2 노드 및 토픽 탐색 상태 확인
- Gazebo 환경 정보 조회 안정성 개선
- 제어 응답 시간 초과 발생 시 시뮬레이션 진행량 확인
- 동일한 시뮬레이션 진행 명령의 중복 전송 방지
- 진행 상태를 확인할 수 없는 경우 실행 중단

#### 통신 복구 적용 후 단독 실행 검증

| 발생 구간 | 요청 틱 | 실제 진행 틱 | 결과 |
|---|---:|---:|---|
| 최초 인양 | 4500 | 4500 | 복구 성공 |
| 파지 유지 | 1000 | 1000 | 복구 성공 |
| 그리퍼 해제 | 1500 | 1500 | 복구 성공 |
| 수직 후퇴 | 4500 | 4500 | 복구 성공 |

한 번의 전체 실행에서 응답 시간 초과가 4회 발생했으며,
각 요청의 실제 진행량을 확인하여 중복 전송 없이 복구했습니다.

50 mm 인양, 3초 유지, 물체 해제 및 Home 복귀까지
정상적으로 완료했습니다.

## 11. 현재 한계 및 향후 계획

현재 자동 파지는 정지된 차체에서 Gazebo의 물체 위치를
직접 조회하여 수행합니다.

다음 항목은 추가 구현 및 검증이 필요합니다.

- 물체 위치와 크기에 따른 파지 안정성 추가 검증
- YOLO 인식 결과 기반 3차원 좌표 입력
- 물체 종류 및 크기에 따른 파지 조건 설정
- /grasp/execute 액션 서버 구현
- 상태머신 및 Visual Servoing 연동
- 자율주행 중 파지 유지 및 운반 자세 구현
- 목적지 도착 후 물체 하역

## 12. 관련 문서

- [MoveIt2 수동 자세 이동 검증](README_moveit_gazebo.md)
- [팀 공통 인터페이스](https://github.com/smyd-Ateam/smart-factory-mobile-manipulator/blob/docs/interfaces/docs/interfaces.md)
- [ObservePose 인터페이스 PR #5](https://github.com/smyd-Ateam/smart-factory-mobile-manipulator/pull/5)
