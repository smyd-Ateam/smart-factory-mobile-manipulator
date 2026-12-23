# MoveIt2 + Gazebo 수동 자세 이동 검증

## 범위

ROS 2 Humble / Gazebo Fortress 시뮬레이션의 수동 관측 자세 이동 시험이다.
`move_to_pose`는 `/arm/observe_pose` 또는 `/grasp/execute` 서버가 아니다.
기존 `ign topic /mm_robot/jointN/cmd_pos` 제어기와 PR #5의 구형 서버는
새 모델에서 재사용할 수 없다. 액션 인터페이스 연동은 별도 작업이다.

## 패키지 배치

- Gazebo 실제 제어기 YAML: `mm_description/config/ros2_controllers.yaml`
- 독립 DOFBOT/기존 데모용 YAML: `dofbot_moveit_config/config/ros2_controllers.yaml`
- `mm_description` 모델은 자체 YAML을 사용하므로 MoveIt 구성 패키지를 요구하지 않는다.
- `dofbot_moveit_config`의 Gazebo launch가 `mm_description`을 사용한다.
- 두 YAML은 용도가 다르므로 유지한다. 관절/컨트롤러 이름 변경 시 두 설정을 검토한다.
- 관절 상태 발행은 기존 `ros_gz_bridge`를 유지한다. 이 실행에서는
  `joint_state_broadcaster`를 추가로 켜지 않는다.

## 기본 환경

각 터미널에서 워크스페이스 루트로 이동한 뒤 실행한다.

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=77
export IGN_PARTITION=mm_gripper_safe_77
```

77과 partition 문자열은 기존 검증 환경 값이다. 통합 환경에서는 모든 터미널에
팀이 정한 동일한 값을 사용한다. 기존 Gazebo/MoveIt launch를 중복 실행하지 않는다.

의존성 확인(설치가 필요한 항목은 확인 후 설치):

```bash
rosdep check --from-paths src/dofbot_description src/mm_description \
  src/dofbot_moveit_config src/mm_grasp --ignore-src --rosdistro humble
```

빌드:

```bash
PYTHONNOUSERSITE=1 colcon build --packages-select \
  dofbot_description mm_description dofbot_moveit_config mm_grasp --symlink-install
source install/local_setup.bash
```

## 실행

Gazebo 터미널:

```bash
ros2 launch mm_description sim.launch.py world:=test_room.sdf \
  software_gl:=true render_engine:=ogre2 headless:=false rviz:=false
```

기존 `yolo_test_room.sdf`를 쓸 때는 별도의 `model://block`, `pin`, `hex_nut`,
`bolt` Fuel/resource 모델 경로가 필요하다. 설치된 경로를 `IGN_GAZEBO_RESOURCE_PATH`에
추가한다. 사용자 개인 경로가 다른 PC에도 존재한다고 가정하면 안 된다.

MoveIt2 터미널:

```bash
ros2 launch dofbot_moveit_config gazebo_moveit.launch.py
```

Gazebo `spawner`가 팔/그리퍼를 활성화하고, MoveIt launch가 바닥 등록을 요청한다.
로그에 서비스 응답이 성공했는지와 `test_floor` 등록을 별도로 확인한다.
5초 TimerAction은 준비 완료를 보장하는 동기화나 실패 재시도 기법이 아니다.

확인 터미널:

```bash
ros2 control list_controllers -c /controller_manager
ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \
  '{components: {components: 16}}'
ros2 run mm_grasp move_to_pose --ros-args -p use_sim_time:=true -p pose_name:=near
```

처음에는 plan-only로 확인한다. 현재 자세/장애물/경로를 감독할 수 있을 때에만:

```bash
ros2 run mm_grasp move_to_pose --ros-args \
  -p use_sim_time:=true -p pose_name:=near -p execute:=true
```

실행 승인 시 `E`를 입력한다. 기본 `execute=false`.

실행 중 Ctrl+C 입력 시 MoveIt stop 이벤트를 발행하고
활성 액션의 취소를 요청한 뒤 종료 상태를 확인한다.
정지 이벤트는 특정 Goal에 한정되지 않으므로
다른 궤적 실행과 동시에 사용하지 않는다.

종료 상태를 확인할 수 없으면 종료코드 2를 반환하며,
Gazebo를 일시정지하고 제어 상태를 확인해야 한다.
취소 요청 자체나 terminal result는 실제 물리 안전 정지를 인증하지 않는다.
SIGKILL/WSL 강제 종료/네트워크 단절은 처리할 수 없다. 실행 중 다른 명령을 보내지 않는다.
`execution_timeout_sec`(기본 240), `cancel_timeout_sec`(기본 10)은 wall-clock watchdog이다.
시뮬레이션 목표 시간이나 상태머신의 Grasp timeout과 같은 값이 아니다.

## 검증 결과 (2026-12-20)

- 팔 및 그리퍼 컨트롤러 활성화 확인
- Planning Scene 바닥 등록 확인
- Home, Far, Near, Pre-grasp 자세 이동 시험
- MoveIt2 경로 계획 및 샘플링 충돌 검사
- Gazebo 궤적 실행 및 최종 관절각 오차 확인
- 외부 stop 이벤트를 통한 실행 중단 확인
- Ctrl+C 중단 시 ABORTED 상태 수신 및 종료코드 130 확인

## 재현 및 추가 검증 항목

1. 네 패키지 빌드 및 의존성 확인.
2. 재시작 후 두 컨트롤러 active와 `test_floor` 확인.
3. `near`/`pre_grasp` plan-only, 기존 검증 구간에서 감독하 실제 이동.
4. 실행 도중 Ctrl+C: 취소 요청, terminal state, 실제 관절 정지, 종료코드 확인.
5. 별도 시뮬레이션 시험에서 결과 timeout/취소 거부/서버 종료 검증.
   timeout을 시험하려고 장애물에 로봇을 충돌시키지 않는다.
6. 실행 실패 시 종료코드가 0이 아닌지 확인한다. `echo $?`는 명령 종료 직후 실행.

## 알려진 한계 / 팀 통합 전 작업

- 경로 검사 코드는 여전히 위치 선형 보간 샘플 검사다. JTC가 속도/가속도를 포함한
  궤적에 사용하는 cubic/quintic spline 검사와 같지 않다. 연속 무충돌 보장 아님.
- 실행 승인 후 동일 경로를 다시 샘플링하지만, 장면 스냅샷을 잠그지는 않는다.
  움직이는 장애물, 베이스 이동, 다른 그리퍼 명령이 있는 상황에는 사용하지 않는다.
- 바닥은 `base_footprint`에 고정된 시험 모델이다. 월드와 베이스 기울기, SRDF의
  disable_collisions, 그리퍼 접촉 형상의 정합성을 별도로 검증해야 한다.
- `position_only_ik: true`는 자세 방향을 보장하지 않는다. 현재 시험은 joint goal 기반.
- gripper SRDF open=-0.20, closed=-1.45는 기존 시뮬 시험 범위와 맞춘 명령값이다.
  URDF physical limit(-1.67~+0.10)과 다르며 물체별 파지 성공을 보장하지 않는다.
  gripper 초기값은 이번 수정에서 바꾸지 않았다.
- 로컬 관측 자세 이동 성공을 팀 액션 통합/자동 파지 완료로 보고하지 않는다.
- 라이선스/TODO 및 기존 패키지 전체 의존성은 별도 정리 대상이다.

공식 참고:
- https://design.ros2.org/articles/actions.html
- https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html
- https://moveit.picknik.ai/humble/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.html
