#!/usr/bin/env python3
"""target_pose 정확도·흔들림 측정 (yolo_test_room 기준).

목표 클래스를 직접 발행하고(/perception/target_class), 정해진 시간 동안 /perception/target_pose를
모아 평균·흔들림(표준편차)·실제 위치와의 오차를 출력한다. 상태머신 없이 쓸 수 있다.

    python3 measure_target_pose.py pin --robot 0.45 -0.12 --seconds 20
    python3 measure_target_pose.py block --robot 0.40 0.0 --z mid

--robot은 set_pose로 옮긴 mm_robot 위치 (x, y, 방향 0 가정). 실제 위치는 월드의 부품 위치에서
로봇 위치를 빼서 base_link 기준으로 계산한다. --z는 비교할 높이: bottom(바닥) / mid(중간) / top(윗면).
"""
import argparse
import math
import statistics
import time

# yolo_test_room.sdf 부품 위치 (월드 x, y), 원점 = 바닥 중심
PARTS = {'block': (0.8, 0.0), 'pin': (0.8, -0.12), 'hex_nut': (0.8, 0.12), 'bolt': (0.8, 0.24)}
HEIGHTS = {'block': 0.04, 'pin': 0.05, 'hex_nut': 0.015, 'bolt': 0.06}
FLOOR_Z = -0.05     # base_link 기준 바닥 높이


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('target', choices=sorted(PARTS))
    ap.add_argument('--robot', nargs=2, type=float, default=(0.0, 0.0), metavar=('X', 'Y'))
    ap.add_argument('--seconds', type=float, default=20.0)
    ap.add_argument('--z', choices=('bottom', 'mid', 'top'), default='mid')
    a = ap.parse_args()

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = Node('measure_target_pose')
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(String, '/perception/target_class', qos)
    pub.publish(String(data=a.target))
    got = []

    def on_pose(msg):
        s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        got.append((time.time(), s, msg.header.frame_id, msg.pose.position.x, msg.pose.position.y,
                    msg.pose.position.z))

    node.create_subscription(PoseStamped, '/perception/target_pose', on_pose, 10)
    print('목표 %s 발행, %.0f초 동안 /perception/target_pose 수집…' % (a.target, a.seconds))
    t_end = time.time() + a.seconds
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

    if not got:
        print('받은 메시지가 없습니다. target_pose_node가 켜져 있는지, 목표가 화면에 보이는지 확인하세요.')
        return
    frames = sorted(set(g[2] for g in got))
    xs, ys, zs = [g[3] for g in got], [g[4] for g in got], [g[5] for g in got]
    stamps = [g[1] for g in got]
    gaps = [b - c for b, c in zip(stamps[1:], stamps[:-1])]
    wall = got[-1][0] - got[0][0]
    px, py = PARTS[a.target]
    tx, ty = px - a.robot[0], py - a.robot[1]
    tz = FLOOR_Z + {'bottom': 0.0, 'mid': HEIGHTS[a.target] / 2, 'top': HEIGHTS[a.target]}[a.z]
    mx, my, mz = statistics.mean(xs), statistics.mean(ys), statistics.mean(zs)
    sd = (lambda v: statistics.pstdev(v) * 1000)

    print('\n메시지 %d개 | frame_id %s' % (len(got), ', '.join(frames)))
    print('발행 주기: 실제 시간 %.1f Hz | sim 시간 간격 최대 %.2f s' % (
        (len(got) - 1) / wall if wall > 0 else 0.0, max(gaps) if gaps else 0.0))
    print('평균 위치 (base_link): x %.4f  y %.4f  z %.4f m' % (mx, my, mz))
    print('흔들림 (표준편차):     x %.1f  y %.1f  z %.1f mm' % (sd(xs), sd(ys), sd(zs)))
    print('실제 위치 (중심축, %s): x %.4f  y %.4f  z %.4f m' % (a.z, tx, ty, tz))
    print('평균 오차:             x %+.1f  y %+.1f  z %+.1f mm | 수평 %.1f mm' % (
        (mx - tx) * 1000, (my - ty) * 1000, (mz - tz) * 1000, math.hypot(mx - tx, my - ty) * 1000))


if __name__ == '__main__':
    main()
