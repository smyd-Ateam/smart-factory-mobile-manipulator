"""ROS 이미지 토픽에서 한 장씩 받아 PNG로 저장. 인자: 출력 폴더, 토픽들."""
import sys
import time

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

out = sys.argv[1]
topics = sys.argv[2:]
rclpy.init()
node = rclpy.create_node('grab')
got = {}
count = {t: 0 for t in topics}


def make_cb(t):
    def cb(msg):
        count[t] += 1
        if count[t] < 4:  # 처음 몇 장은 버림 (조명, 그림자 준비)
            return
        a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        got[t] = a.reshape(msg.height, msg.width, 3)
    return cb


subs = [node.create_subscription(Image, t, make_cb(t), qos_profile_sensor_data) for t in topics]
end = time.time() + 120
while rclpy.ok() and len(got) < len(topics) and time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.5)
for t, a in got.items():
    plt.imsave(f'{out}/{t.strip("/")}.png', a)
    print('saved', t, a.shape, a.mean())
print('missing', [t for t in topics if t not in got])
