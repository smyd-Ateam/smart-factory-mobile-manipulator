"""mock 시나리오 S1~S32 자동 시험 (launch_testing).

colcon test로 실행한다 (README 참고). 시나리오마다 mock 노드와 task_manager를 띄우고,
task_manager가 스스로 끝나기를 SCENARIO_TIMEOUT_SEC까지만 기다린다 (멈춘 시나리오가 전체를 막지 않게).
끝난 뒤 결과 기록(JSONL), /cmd_vel · /task_manager/state 기록(CSV),
mock_nav_server가 받은 이동 목표(CSV)를 기대값과 비교한다.
S16~S24, S26~S29(정렬 · 파지까지, nav_only false)는 mock Align/Grasp/관측 자세 서버와 mock
target_pose를 같이 띄우고 받은 목표(CSV)도 비교한다.
"""

import csv
import json
import math
import os
import re
import shutil
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest

PKG = 'mm_task_manager'
OUT_ROOT = '~/.ros/mm_task_manager/launch_test'
SCENARIO_TIMEOUT_SEC = 45.0
# recorder가 먼저 뜨도록 task_manager를 늦게 시작. WAIT_READY부터 받는 것은 이 지연이 아니라
# wait_state_subscribers(common.yaml)가 맡는다 (새로 뜬 task_manager의 discovery가 2~3 s 걸릴 수 있음)
START_DELAY_SEC = 3.0
FULL_START_DELAY_SEC = 4.0     # 정렬 · 파지 시나리오는 mock이 최대 4개 더 떠서 discovery가 늦음 (2.0 s면 WAIT_READY까지 놓친 적 있음)
FINAL_ZERO_SEC = 1.0           # mission_test_room.yaml final_zero_sec

OK = ['IDLE', 'WAIT_READY', 'NAVIGATE', 'VERIFY_ARRIVAL', 'SUCCEEDED']
NAV_FAIL = ['IDLE', 'WAIT_READY', 'NAVIGATE', 'FAILED']
ARRIVAL_FAIL = ['IDLE', 'WAIT_READY', 'NAVIGATE', 'VERIFY_ARRIVAL', 'FAILED']
TIMEOUT_FAIL = ['IDLE', 'WAIT_READY', 'NAVIGATE', 'CANCELING', 'FAILED']
NOT_READY = ['IDLE', 'WAIT_READY', 'FAILED']
_TO_NEAR = ['IDLE', 'WAIT_READY', 'OBSERVE_POSE', 'NAVIGATE', 'VERIFY_ARRIVAL', 'OBSERVE_POSE']
_TO_ALIGN = _TO_NEAR + ['ALIGN', 'OBSERVE_POSE', 'ALIGN']      # near 정렬, pre_grasp 정렬
FULL_OK = _TO_ALIGN + ['GRASP', 'SUCCEEDED']
ALIGN_ONLY_OK = _TO_ALIGN + ['SUCCEEDED']
REALIGN_OK = _TO_ALIGN + ['GRASP', 'ALIGN', 'GRASP', 'SUCCEEDED']
REALIGN_FAIL = _TO_ALIGN + ['GRASP', 'ALIGN', 'GRASP', 'ALIGN', 'GRASP', 'FAILED']
ALIGN_FAIL = _TO_NEAR + ['ALIGN', 'FAILED']
ALIGN_CANCEL = _TO_NEAR + ['ALIGN', 'CANCELING', 'FAILED']
POSE_FAIL = ['IDLE', 'WAIT_READY', 'OBSERVE_POSE', 'FAILED']
POSE_CANCEL = _TO_NEAR + ['CANCELING', 'FAILED']
GRASP_FAIL = _TO_ALIGN + ['GRASP', 'FAILED']

# 시나리오: (최종 상태, error_code, detail, aborted, cancel_no_response, 단계 순서)
EXPECTED = {
    's1_normal': ('SUCCEEDED', '', '', False, False, OK),
    's2_fake_success': ('FAILED', 'NAV_FAILED', 'arrival_check', False, False, ARRIVAL_FAIL),
    's3_tf_stale': ('FAILED', 'NAV_FAILED', 'tf_stale', False, False, ARRIVAL_FAIL),
    's4_not_ready': ('FAILED', 'NAV_NOT_READY', 'lifecycle_inactive', False, False, NOT_READY),
    's5_timeout': ('FAILED', 'NAV_FAILED', 'timeout', False, False, TIMEOUT_FAIL),
    's6_cancel_no_response': ('FAILED', 'NAV_FAILED', 'timeout', True, True, TIMEOUT_FAIL),
    's7_cmd_stop': ('SUCCEEDED', '', '', False, False, OK),
    's8a_reject': ('FAILED', 'NAV_FAILED', 'rejected', False, False, NAV_FAIL),
    's8b_aborted': ('FAILED', 'NAV_FAILED', 'aborted', False, False, NAV_FAIL),
    's9_clock_stop': ('FAILED', 'UNKNOWN', 'clock_stopped', True, False, NAV_FAIL),
    's10_cmd_vel_conflict': ('FAILED', 'NAV_NOT_READY', 'cmd_vel_conflict', False, False,
                             NOT_READY),
    's11_final_stop': ('SUCCEEDED', '', '', False, False, OK),
    's12_goal_mode': ('SUCCEEDED', '', '', False, False, OK),
    's13_object_diagonal': ('SUCCEEDED', '', '', False, False, OK),
    's14_object_behind': ('SUCCEEDED', '', '', False, False, OK),
    's15_object_close': ('SUCCEEDED', '', '', False, False, OK),
    # 정렬 · 파지까지 (nav_only false)
    's16_full_success': ('SUCCEEDED', '', '', False, False, FULL_OK),
    's17_ik_retry_success': ('SUCCEEDED', '', '', False, False, REALIGN_OK),
    's18_ik_retry_exhausted': ('FAILED', 'IK_FAILED', '', False, False, REALIGN_FAIL),
    's19_align_not_found': ('FAILED', 'OBJECT_NOT_FOUND', '', False, False, ALIGN_FAIL),
    's20_align_timeout': ('FAILED', 'ALIGN_TIMEOUT', 'timeout', False, False, ALIGN_CANCEL),
    's21_no_target_pose': ('FAILED', 'OBJECT_NOT_FOUND', 'target_pose_stale', False, False,
                           GRASP_FAIL),
    's22_grasp_miss': ('FAILED', 'GRASP_MISS', '', False, False, GRASP_FAIL),
    's23_target_far': ('SUCCEEDED', '', '', False, False, FULL_OK),
    's24_target_pose_filtered': ('FAILED', 'OBJECT_NOT_FOUND', 'target_pose_stale', False, False,
                                 GRASP_FAIL),
    # 취소 거부: 거부를 완료로 보지 않고 cancel_timeout_sec까지 CANCELING → 중단 (README 실행 규칙)
    # cancel_no_response는 거부 응답이 와도 지금 동작대로 true (시간 제한으로 끝난 취소)
    's25_cancel_rejected': ('FAILED', 'NAV_FAILED', 'timeout', True, True, TIMEOUT_FAIL),
    's26_align_only': ('SUCCEEDED', '', '', False, False, ALIGN_ONLY_OK),
    's27_observe_pose_aborted': ('FAILED', 'UNKNOWN', 'aborted', False, False, POSE_FAIL),
    's28_observe_pose_timeout': ('FAILED', 'UNKNOWN', 'timeout', False, False, POSE_CANCEL),
    's29_observe_pose_server_missing': ('FAILED', 'NAV_NOT_READY',
                                        'observe_pose_server_unavailable', False, False,
                                        NOT_READY),
    # 주행 중 확인 (interfaces.md 5.5 v0.40)
    's30_object_too_close': ('FAILED', 'NAV_FAILED', 'object_too_close', False, False,
                             TIMEOUT_FAIL),
    's31_overshoot': ('FAILED', 'NAV_FAILED', 'overshoot', False, False, TIMEOUT_FAIL),
    's32_is_active_response_lost': ('SUCCEEDED', '', '', False, False, OK),
}

# 주행 중 확인: mock 차체(/cmd_vel을 따라 움직임)가 실제로 멈춘 x 범위. 아래는 걸리는 위치, 위는 여유 0.10 m.
# S30은 물체 (1.40, 0)까지 0.30 m 넘게 남아야 함 (block 접촉은 약 0.20 m)
STOP_X = {'s30_object_too_close': (1.40 - 0.38, 1.40 - 0.38 + 0.08),
          's31_overshoot': (1.0 + 0.30, 1.0 + 0.30 + 0.10)}

# 정렬 · 파지 시나리오: (Align 호출마다 standoff_m, Grasp 호출 수, 실패 단계, 재정렬 횟수)
# near_standoff_m 0.40, standoff_list [0.35, 0.32, 0.335] (mission_test_room.yaml, 임시값)
FULL = {
    's16_full_success': ([0.40, 0.35], 1, '', 0),
    's17_ik_retry_success': ([0.40, 0.35, 0.32], 2, '', 1),
    's18_ik_retry_exhausted': ([0.40, 0.35, 0.32, 0.335], 3, 'GRASP', 2),
    's19_align_not_found': ([0.40], 0, 'ALIGN', 0),
    's20_align_timeout': ([0.40], 0, 'ALIGN', 0),
    's21_no_target_pose': ([0.40, 0.35], 0, 'GRASP', 0),
    's22_grasp_miss': ([0.40, 0.35], 1, 'GRASP', 0),
    's23_target_far': ([0.40, 0.35], 1, '', 0),
    's24_target_pose_filtered': ([0.40, 0.35], 0, 'GRASP', 0),
    's26_align_only': ([0.40, 0.35], 0, '', 0),
    's27_observe_pose_aborted': ([], 0, 'OBSERVE_POSE', 0),
    's28_observe_pose_timeout': ([], 0, 'OBSERVE_POSE', 0),
    's29_observe_pose_server_missing': ([], 0, 'WAIT_READY', 0),
}

# mock_target_pose가 발행하는 물체 x (base_link). full.yaml 0.25, S23만 0.40
TARGET_X = {name: 0.25 for name in FULL}
TARGET_X['s23_target_far'] = 0.40

# mock 관측 자세 서버가 받은 자세 순서 (interfaces.md 5.0). 재정렬은 자세를 바꾸지 않는다
_ALL_POSES = ['near', 'far', 'near', 'pre_grasp']
POSES = {name: _ALL_POSES for name in FULL}
POSES.update({
    's19_align_not_found': _ALL_POSES[:3],            # near 1차 정렬에서 실패
    's20_align_timeout': _ALL_POSES[:3],
    's27_observe_pose_aborted': ['near', 'far'],
    's28_observe_pose_timeout': _ALL_POSES[:3],
    's29_observe_pose_server_missing': [],
})
NO_OBSERVE_POSE_SERVER = ('s29_observe_pose_server_missing',)
# 안전장치 필터(frame_id · NaN/inf · x <= 0)로 거른 target_pose: task_manager 경고 (5 s에 한 번)
IGNORED_LOG = 'ignored target_pose:'
FILTERED = ('s24_target_pose_filtered',)
# 취소 요청이 거부됐을 때 task_manager 경고. rclpy(Humble) 서버는 거부해도 return_code를
# ERROR_NONE(0)으로 두고 goals_canceling에서만 빼므로, return_code 값은 보지 않는다
CANCEL_REJECTED_LOG = 'cancel of goal #1 not accepted'
CANCEL_REJECTED = ('s25_cancel_rejected',)
CANCEL_TIMEOUT_SEC = 3.0       # common.yaml cancel_timeout_sec
SERVO_VX = 0.03   # mock_align_server가 정렬 중 /servoing/cmd_vel로 보내는 값 (full.yaml)

# 기본 미션 파일 (config/ 기준). 없으면 mission_test_room.yaml (object 모드, 물체 (1.40, 0))
_GOAL_MODE_FILE = os.path.join('mock', 'mission_goal_mode.yaml')
MISSION_BASE = {'s12_goal_mode': _GOAL_MODE_FILE, 's31_overshoot': _GOAL_MODE_FILE}

# mock_nav_server가 받아야 하는 이동 목표 (x, y, yaw). mock 차체 출발 위치는 common.yaml.
# object 모드: 물체에서 0.47 m (= near_standoff_m 0.40 + margin 0.07), approach_yaw 0.0 (interfaces.md 5.5)
_D = 0.47
_GOAL_DEFAULT = (1.40 - _D, 0.0, 0.0)    # 물체 (1.40, 0) → (0.93, 0, 0)
_GOAL_GOAL_MODE = (1.0, 0.0, 0.0)  # S12: mission_goal_mode.yaml


def _approach(obj, approach_yaw=0.0):
    return (obj[0] - _D * math.cos(approach_yaw), obj[1] - _D * math.sin(approach_yaw), approach_yaw)


NAV_GOAL = {name: _GOAL_DEFAULT for name in EXPECTED
            if name not in ('s4_not_ready', 's10_cmd_vel_conflict')}
NAV_GOAL.update({
    's12_goal_mode': _GOAL_GOAL_MODE,
    's31_overshoot': _GOAL_GOAL_MODE,
    's4_not_ready': None,                                     # 목표 안 보냄
    's10_cmd_vel_conflict': None,
    's27_observe_pose_aborted': None,
    's29_observe_pose_server_missing': None,
    's13_object_diagonal': _approach((2.0, 1.0)),   # (1.53, 1.0, 0)
    's14_object_behind': _approach((0.0, -0.5)),    # (-0.47, -0.5, 0)
    's15_object_close': _approach((1.2, 0.0)),      # (0.73, 0, 0)
})


@pytest.mark.launch_test
@launch_testing.parametrize('scenario', list(EXPECTED))
def generate_test_description(scenario):
    share = get_package_share_directory(PKG)
    # 시나리오마다 고정 폴더에 덮어씀 (마지막 결과는 디버깅용으로 남김)
    out_dir = os.path.join(os.path.expanduser(OUT_ROOT), scenario)
    shutil.rmtree(out_dir, ignore_errors=True)
    os.makedirs(out_dir)
    mission = MISSION_BASE.get(scenario, 'mission_test_room.yaml')
    files = [os.path.join(share, 'config', mission),
             os.path.join(share, 'config', 'mock', 'common.yaml')]
    if scenario in FULL:
        files.append(os.path.join(share, 'config', 'mock', 'full.yaml'))
    files.append(os.path.join(share, 'config', 'mock', scenario + '.yaml'))

    def node(executable, extra=None, use_sim_time=True):
        params = files + [{'use_sim_time': use_sim_time}] + ([extra] if extra else [])
        return Node(package=PKG, executable=executable, name=executable,
                    parameters=params, output='screen')

    task_manager = node('task_manager',
                        {'result_log_path': os.path.join(out_dir, 'result.jsonl')})
    full_mocks = [
        node('mock_align_server', {'goal_log_path': os.path.join(out_dir, 'align_goals.csv')}),
        node('mock_grasp_server', {'goal_log_path': os.path.join(out_dir, 'grasp_goals.csv')}),
        node('mock_target_pose'),
    ] if scenario in FULL else []
    if scenario in FULL and scenario not in NO_OBSERVE_POSE_SERVER:
        full_mocks.append(node('mock_observe_pose_server',
                               {'goal_log_path': os.path.join(out_dir, 'pose_goals.csv')}))
    mock_tf = node('mock_tf')
    return LaunchDescription(full_mocks + [
        node('mock_clock', use_sim_time=False),
        node('mock_lifecycle'),
        mock_tf,
        node('mock_nav_server', {'goal_log_path': os.path.join(out_dir, 'goals.csv')}),
        node('mock_cmd_publisher'),
        node('cmd_recorder', {'csv_path': os.path.join(out_dir, 'record.csv')}),
        TimerAction(period=FULL_START_DELAY_SEC if scenario in FULL else START_DELAY_SEC,
                    actions=[task_manager]),
        launch_testing.actions.ReadyToTest(),
    ]), {'task_manager': task_manager, 'mock_tf': mock_tf, 'out_dir': out_dir, 'scenario': scenario}


class TestRun(unittest.TestCase):

    def test_task_manager_finishes(self, proc_info, task_manager):
        # 멈춘 시나리오도 여기서 시간 제한으로 끝난다
        proc_info.assertWaitForShutdown(process=task_manager, timeout=SCENARIO_TIMEOUT_SEC)


def _load(out_dir):
    with open(os.path.join(out_dir, 'result.jsonl')) as f:
        record = json.loads(f.read().splitlines()[-1])
    with open(os.path.join(out_dir, 'record.csv')) as f:
        rows = list(csv.DictReader(f))
    states = [(float(r['sim_time']), float(r['wall_time']), r['state'])
              for r in rows if r['topic'] == 'state']
    cmds = [(float(r['sim_time']), float(r['wall_time']), float(r['vx']), float(r['wz']))
            for r in rows if r['topic'] == 'cmd_vel']
    return record, states, cmds


@launch_testing.post_shutdown_test()
class TestResult(unittest.TestCase):

    def test_exit_code(self, proc_info, task_manager):
        launch_testing.asserts.assertExitCodes(proc_info, process=task_manager)

    def test_record(self, out_dir, scenario):
        record, _, _ = _load(out_dir)
        final, code, detail, aborted, cnr, _ = EXPECTED[scenario]
        self.assertEqual(
            (record['final_state'], record['error_code'], record['detail'],
             record['aborted'], record['cancel_no_response']),
            (final, code, detail, aborted, cnr))

    def test_state_sequence(self, out_dir, scenario):
        # /task_manager/state: 단계가 바뀔 때만, interfaces.md v0.14 이름으로, IDLE부터 빠짐없이.
        # transient_local depth 21(state_qos.py)이라 recorder가 늦게 붙어도 지난 단계를 받는다
        _, states, _ = _load(out_dir)
        got = [s for _, _, s in states]
        self.assertEqual(got, EXPECTED[scenario][5])

    def test_cmd_vel_only_while_navigate(self, out_dir):
        # 5.0: 0이 아닌 /cmd_vel은 NAVIGATE(Nav2)와 ALIGN(정렬) 동안에만 (경계에서 한 주기 여유)
        _, states, cmds = _load(out_dir)
        windows = []
        for (t, _, s), nxt in zip(states, states[1:] + [(float('inf'), 0, '')]):
            if s in ('NAVIGATE', 'ALIGN'):
                windows.append((t, nxt[0] + 0.15))
        bad = [(t, vx, wz) for t, _, vx, wz in cmds
               if (vx, wz) != (0.0, 0.0) and not any(a <= t <= b for a, b in windows)]
        self.assertEqual(bad, [])

    def test_final_stop(self, out_dir, scenario):
        # 끝난 뒤에는 0만, final_zero_sec 뒤 task_manager 종료 → /cmd_vel 발행 없음
        _, states, cmds = _load(out_dir)
        end_wall = states[-1][1]
        after = [(w, vx, wz) for _, w, vx, wz in cmds if w > end_wall]
        self.assertTrue(all((vx, wz) == (0.0, 0.0) for _, vx, wz in after), after[:5])
        if scenario != 's10_cmd_vel_conflict':     # S10은 mock 발행자가 계속 0을 보냄
            late = [w - end_wall for w, _, _ in after if w > end_wall + FINAL_ZERO_SEC + 0.5]
            self.assertEqual(late, [])
            self.assertGreater(len(after), 3)      # 0을 실제로 보냈는지

    def test_scenario_specific(self, out_dir, scenario):
        _, states, cmds = _load(out_dir)
        nonzero = [t for t, _, vx, wz in cmds if (vx, wz) != (0.0, 0.0)]
        if scenario in ('s4_not_ready', 's8a_reject', 's10_cmd_vel_conflict',
                        's27_observe_pose_aborted', 's29_observe_pose_server_missing'):
            self.assertEqual(nonzero, [])
        if scenario == 's7_cmd_stop':
            # mock이 1.5 s 뒤 /nav2/cmd_vel을 끊음 → 0.5 s 안에 0 (여유 0.3 s)
            self.assertLessEqual(max(nonzero) - min(nonzero), 1.5 + 0.5 + 0.3)
        if scenario in ('s1_normal', 's2_fake_success', 's7_cmd_stop', 's11_final_stop'):
            self.assertGreater(len(nonzero), 5)

    def test_nav_goal_sent(self, out_dir, scenario):
        # mock_nav_server가 받은 목표 = 기대값 (map 프레임, 1 mm / 0.001 rad 이내), 재시도 없음
        with open(os.path.join(out_dir, 'goals.csv')) as f:
            goals = list(csv.DictReader(f))
        expected = NAV_GOAL[scenario]
        if expected is None:
            self.assertEqual(goals, [])
            return
        self.assertEqual(len(goals), 1)
        g = goals[0]
        self.assertEqual(g['frame_id'], 'map')
        self.assertAlmostEqual(float(g['x']), expected[0], delta=1e-3)
        self.assertAlmostEqual(float(g['y']), expected[1], delta=1e-3)
        dyaw = (float(g['yaw']) - expected[2] + math.pi) % (2 * math.pi) - math.pi
        self.assertAlmostEqual(dyaw, 0.0, delta=1e-3)

    def test_align_grasp(self, out_dir, scenario):
        # 정렬 · 파지 시나리오: mock이 받은 Align/Grasp 목표, 재정렬 기록, 단계별 /cmd_vel 입력
        if scenario not in FULL:
            return
        standoffs, grasp_calls, stage, realign = FULL[scenario]
        record, states, cmds = _load(out_dir)
        with open(os.path.join(out_dir, 'align_goals.csv')) as f:
            aligns = list(csv.DictReader(f))
        self.assertEqual([a['target_class'] for a in aligns], ['block'] * len(standoffs))
        for a, sd in zip(aligns, standoffs):
            self.assertAlmostEqual(float(a['standoff_m']), sd, delta=1e-9)
            self.assertAlmostEqual(float(a['timeout_sec']), 3.0, delta=1e-9)   # full.yaml
            # object 모드: 모든 정렬에 물체 위치(map)와 반경 (interfaces.md 4.1)
            self.assertEqual((a['expected_frame'], float(a['expected_x']), float(a['expected_y']),
                              float(a['expected_radius_m'])), ('map', 1.40, 0.0, 0.08))
        self.assertEqual(len(aligns), len(standoffs))
        self.assertEqual(record['standoffs_used'], standoffs)
        self.assertEqual(record['realign_count'], realign)
        self.assertEqual(record['failed_stage'], stage)
        self.assertFalse(record['nav_only'])

        path = os.path.join(out_dir, 'grasp_goals.csv')
        grasps = list(csv.DictReader(open(path))) if os.path.exists(path) else []
        self.assertEqual(len(grasps), grasp_calls)
        for g in grasps:
            # mock_target_pose 값이 그대로 (base_link, 정렬 뒤 찍힌 1 s 이내 값)
            self.assertEqual((g['target_class'], g['frame_id']), ('block', 'base_link'))
            self.assertAlmostEqual(float(g['x']), TARGET_X[scenario], delta=1e-6)
            # 노드마다 /clock을 받는 시점이 한 스텝(0.01 s)쯤 달라 약간 음수가 될 수 있음
            self.assertGreaterEqual(float(g['age_sec']), -0.05)
            self.assertLessEqual(float(g['age_sec']), 1.0)

        # 정렬 중에는 /servoing/cmd_vel(SERVO_VX)이 /cmd_vel로 나간다
        align_windows = []
        for (t, _, s), nxt in zip(states, states[1:] + [(float('inf'), 0, '')]):
            if s == 'ALIGN':
                align_windows.append((t, nxt[0]))
        servo = [vx for t, _, vx, _ in cmds
                 if any(a + 0.3 <= t <= b - 0.15 for a, b in align_windows)]
        if standoffs and scenario != 's20_align_timeout':
            self.assertTrue(servo and all(abs(v - SERVO_VX) < 1e-6 for v in servo), servo[:5])

    def test_observe_poses(self, out_dir, scenario):
        # mock 서버가 받은 자세 순서 = 결과 기록 = 기대값. nav_only 시나리오는 팔을 안 움직임
        record, _, _ = _load(out_dir)
        self.assertEqual(record['observe_poses'], POSES.get(scenario, []))
        if scenario not in FULL or scenario in NO_OBSERVE_POSE_SERVER:
            return
        with open(os.path.join(out_dir, 'pose_goals.csv')) as f:
            got = [r['pose_name'] for r in csv.DictReader(f)]
        self.assertEqual(got, POSES[scenario])

    def test_target_pose_filter(self, proc_output, task_manager, scenario):
        # S24: 메시지가 노드에 실제로 와서 거른 것 (발행이 없는 S21과 구분). 그 밖의 시나리오는 거른 것 없음
        text = ''.join(io.text.decode(errors='replace') for io in proc_output[task_manager])
        if scenario in FILTERED:
            self.assertGreaterEqual(text.count(IGNORED_LOG), 1)
        else:
            self.assertEqual(text.count(IGNORED_LOG), 0)

    def test_cancel_rejected(self, proc_output, task_manager, out_dir, scenario):
        # S25: 취소 응답(거부)이 실제로 왔고, 거부를 취소 완료로 보지 않고 cancel_timeout_sec 동안
        # CANCELING에 머문 뒤 중단. 그 밖의 시나리오에는 거부 경고가 없어야 함
        text = ''.join(io.text.decode(errors='replace') for io in proc_output[task_manager])
        if scenario not in CANCEL_REJECTED:
            self.assertEqual(text.count('not accepted'), 0)
            return
        self.assertEqual(text.count(CANCEL_REJECTED_LOG), 1)
        self.assertEqual(text.count('canceling goal #1'), 1)    # 취소는 한 번만 보냄
        record, _, _ = _load(out_dir)
        canceling = record['stage_durations']['CANCELING']
        self.assertGreaterEqual(canceling, CANCEL_TIMEOUT_SEC)
        self.assertLess(canceling, CANCEL_TIMEOUT_SEC + 0.5)

    def test_nav_guard_stops_robot(self, proc_output, mock_tf, task_manager, out_dir, scenario):
        # S30, S31: 차체가 정해진 범위 안에서 실제로 멈추고, CANCELING부터 /cmd_vel은 0.
        # 그 밖의 시나리오에서는 주행 중 확인에 걸리지 않음
        text = ''.join(io.text.decode(errors='replace') for io in proc_output[task_manager])
        if scenario not in STOP_X:
            self.assertEqual(text.count('stopped while navigating'), 0)
            return
        self.assertEqual(text.count('stopped while navigating'), 1)
        tf_text = ''.join(io.text.decode(errors='replace') for io in proc_output[mock_tf])
        stops = [float(x) for x in re.findall(r'robot stopped at x=(\S+)', tf_text)]
        self.assertEqual(len(stops), 1, stops)
        low, high = STOP_X[scenario]
        self.assertGreater(stops[0], low)
        self.assertLess(stops[0], high)

    def test_lifecycle_retry(self, proc_output, task_manager, out_dir, scenario):
        # S32: 두 서비스 모두 첫 응답이 사라져서 한 번씩 다시 물음. 그 밖에는 다시 묻지 않음
        text = ''.join(io.text.decode(errors='replace') for io in proc_output[task_manager])
        lost = scenario == 's32_is_active_response_lost'
        self.assertEqual(text.count('asking again'), 2 if lost else 0)
        if lost:
            record, _, _ = _load(out_dir)
            self.assertGreaterEqual(record['stage_durations']['WAIT_READY'], 2.0)

    def test_nav_goal_mode(self, out_dir, scenario):
        record, _, _ = _load(out_dir)
        self.assertEqual(record['nav_goal_mode'], 'goal' if scenario in MISSION_BASE else 'object')
        if scenario in ('s13_object_diagonal', 's14_object_behind', 's15_object_close'):
            # teleport로 계산한 목표에 도착 → 물체까지 0.47 m, 물체를 바라봄
            self.assertAlmostEqual(record['approach_distance'], _D, delta=1e-9)
            self.assertAlmostEqual(record['arrival']['object_dist'], _D, delta=0.005)
            self.assertLess(record['arrival']['dist'], 0.005)
