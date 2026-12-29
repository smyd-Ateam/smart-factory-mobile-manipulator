"""목표 물체 3D 위치 노드 (interfaces.md 3.3): /perception/target_pose 발행.

입력
  /perception/target_class   std_msgs/String (transient_local) — 이번에 잡을 클래스 (상태머신 A)
  /perception/detections     vision_msgs/Detection2DArray     — YOLO 검출 (stamp = 이미지 촬영 시각)
  /camera/depth/image_raw    sensor_msgs/Image (32FC1, m)     — 같은 stamp의 깊이 영상
  /camera/camera_info        sensor_msgs/CameraInfo
  TF                          base_link ← camera_optical_frame (이미지 stamp 시점)
출력
  /perception/target_pose    geometry_msgs/PoseStamped (base_link, stamp = 이미지 촬영 시각)
                              목표가 안 보이면 발행하지 않는다. orientation은 단위 쿼터니언.

같은 클래스가 여러 개 보이면 base_link 정면에 가장 가까운 것을 고른다 (select:=bearing).
점은 point_mode로 고른다.
  surface: 박스 중심에서 깊이가 닿은 물체 표면 점
  axis   : 정렬 노드(D)와 같은 원기둥 모델로 보정한 물체 중심축 (x, y), z는 axis_z (bottom/mid/top/hit)

실행 (colcon 없이):
  python3 ~/mm_perception/mm_perception/target_pose_node.py --ros-args -p use_sim_time:=true
실행 (colcon 빌드 후):
  ros2 run mm_perception target_pose_node --ros-args -p use_sim_time:=true -p point_mode:=axis
"""
import collections
import math
import os
import struct
import sys
import threading
import time

try:
    from mm_perception import target_geometry as tg
except ImportError:            # colcon 없이 파일을 바로 실행할 때
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import target_geometry as tg


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def cdr_stamp_ns(buf):
    """직렬화(CDR)된 sensor_msgs/Image 앞부분에서 header.stamp만 읽는다 (ns).

    CDR = 4바이트 캡슐 헤더(1번째 바이트 1 = little endian) + header.stamp.sec(int32) + nanosec(uint32).
    깊이 영상(약 1.2 MB)을 매번 파이썬 메시지로 풀지 않고, stamp가 맞는 한 장만 풀기 위해 쓴다.
    """
    sec, nsec = struct.unpack_from('<iI' if buf[1] == 1 else '>iI', buf, 4)
    return sec * 1_000_000_000 + nsec


def det_fields(d):
    """Detection2D → (class_id, score, u, v, size_x, size_y). 결과가 없으면 None."""
    if not d.results:
        return None
    h = d.results[0].hypothesis
    c = d.bbox.center
    pos = getattr(c, 'position', c)          # vision_msgs 4.x: center.position.x, 3.x: center.x
    return str(h.class_id), float(h.score), float(pos.x), float(pos.y), float(d.bbox.size_x), float(d.bbox.size_y)


def main(args=None):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener
    from vision_msgs.msg import Detection2DArray

    # 깊이·camera_info는 정렬 노드와 같이 RELIABLE (큰 영상이 BEST_EFFORT로는 40~60 %만 도착)
    camera_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                            reliability=ReliabilityPolicy.RELIABLE)
    class_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                           reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)

    class TargetPoseNode(Node):
        def __init__(self):
            super().__init__('target_pose')
            p = self.declare_parameter
            self.base_frame = str(p('base_frame', 'base_link').value)
            self.score_min = float(p('score_min', 0.5).value)
            self.max_half_window = int(p('depth_half_window', 3).value)
            self.sync_tol_ns = float(p('depth_sync_tolerance', 0.02).value) * 1e9
            self.tf_timeout = float(p('tf_timeout', 0.1).value)
            self.select = str(p('select', 'bearing').value)
            self.point_mode = str(p('point_mode', 'surface').value)
            self.axis_z = str(p('axis_z', 'mid').value)
            self.floor_z = float(p('floor_z', -0.05).value)      # base_link 기준 바닥 높이 (정렬 노드와 같음)
            self.max_range = float(p('max_range', 3.0).value)    # 이보다 먼 점은 버림 (m)
            # 비워 두면 target_class를 기다림. 시험용으로 고정할 때만 넣는다.
            fixed_class = str(p('target_class', '').value)
            self.shapes = tg.parse_object_shapes(list(p('object_shapes', tg.DEFAULT_OBJECT_SHAPES).value))
            for name, val, ok in (('select', self.select, tg.SELECT_MODES),
                                  ('point_mode', self.point_mode, tg.POINT_MODES),
                                  ('axis_z', self.axis_z, tg.AXIS_Z_MODES)):
                if val not in ok:
                    raise SystemExit('[오류] %s는 %s 중 하나여야 합니다 (입력: %r)' % (name, ok, val))

            self.target = fixed_class or None
            self.camera_info = None
            self.depth_cache = collections.deque(maxlen=15)     # (stamp_ns, 직렬화된 Image bytes)
            self.pending = None                                 # 깊이보다 먼저 온 검출
            self.lock = threading.Lock()
            self.stats = collections.Counter()
            self.last_point = None
            self.t_log = time.time()

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
            self.pub = self.create_publisher(PoseStamped, '/perception/target_pose', 10)
            self.create_subscription(String, '/perception/target_class', self.on_class, class_qos)
            self.create_subscription(Detection2DArray, '/perception/detections', self.on_detections, 10)
            # 깊이·camera_info는 목표가 있을 때만 구독한다 (목표가 없을 때 CPU·전송 부담을 없앰)
            self.depth_sub = None
            self.info_sub = None
            if self.target:
                self.start_camera()
            self.get_logger().info(
                '시작: 목표 %s | point_mode=%s%s | select=%s → /perception/target_pose (%s)'
                % (self.target or '(target_class 대기)', self.point_mode,
                   (' axis_z=%s' % self.axis_z) if self.point_mode == 'axis' else '',
                   self.select, self.base_frame))

        # ------------------------------------------------------------ 입력
        def start_camera(self):
            if self.depth_sub is None:
                # raw=True: 직렬화된 그대로 받아서 stamp만 읽고, 필요한 한 장만 푼다
                self.depth_sub = self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth,
                                                          camera_qos, raw=True)
                self.info_sub = self.create_subscription(CameraInfo, '/camera/camera_info',
                                                         self.on_camera_info, camera_qos)

        def stop_camera(self):
            if self.depth_sub is not None:
                self.destroy_subscription(self.depth_sub)
                self.destroy_subscription(self.info_sub)
                self.depth_sub = self.info_sub = None
                with self.lock:
                    self.depth_cache.clear()
                    self.pending = None

        def on_class(self, msg):
            name = msg.data.strip()
            with self.lock:
                changed = name != (self.target or '')
                self.target = name or None
            if changed:
                self.get_logger().info('목표 클래스: %s' % (name or '(없음)'))
            if name:
                self.start_camera()
            else:
                self.stop_camera()

        def on_camera_info(self, msg):
            self.camera_info = msg

        def on_depth(self, raw):
            with self.lock:
                self.depth_cache.append((cdr_stamp_ns(raw), raw))
                pending = self.pending
            if pending is not None:
                depth = self.find_depth(stamp_ns(pending.header.stamp))
                if depth is not None:
                    with self.lock:
                        self.pending = None
                    self.process(pending, depth)

        def find_depth(self, t_ns):
            with self.lock:
                best = None
                for d_ns, raw in self.depth_cache:
                    diff = abs(d_ns - t_ns)
                    if diff <= self.sync_tol_ns and (best is None or diff < best[0]):
                        best = (diff, raw)
            return deserialize_message(best[1], Image) if best else None

        def on_detections(self, msg):
            if self.target is None:
                self.stats['no_target'] += 1
            elif self.camera_info is None:
                self.get_logger().warn('camera_info 대기 중', throttle_duration_sec=5.0)
            else:
                depth = self.find_depth(stamp_ns(msg.header.stamp))
                if depth is None:
                    with self.lock:
                        self.pending = msg      # 깊이가 오면 그때 처리
                    self.stats['wait_depth'] += 1
                else:
                    self.process(msg, depth)
            self.maybe_log()

        # ------------------------------------------------------------ 계산
        def process(self, msg, depth_msg):
            target = self.target
            dets = [f for f in (det_fields(d) for d in msg.detections)
                    if f is not None and f[0] == target and f[1] >= self.score_min]
            if not dets:
                self.stats['not_visible'] += 1
                return
            frame = msg.header.frame_id or self.camera_info.header.frame_id
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, frame, Time.from_msg(msg.header.stamp),
                                                     timeout=Duration(seconds=self.tf_timeout))
            except TransformException as e:
                self.stats['tf_fail'] += 1
                self.get_logger().warn('TF %s ← %s 실패: %s' % (self.base_frame, frame, e),
                                       throttle_duration_sec=5.0)
                return
            tr, rq = tf.transform.translation, tf.transform.rotation
            cam_t, cam_q = (tr.x, tr.y, tr.z), (rq.x, rq.y, rq.z, rq.w)
            try:
                depth = tg.decode_depth(depth_msg.encoding, depth_msg.data, depth_msg.height,
                                        depth_msg.width, depth_msg.step, bool(depth_msg.is_bigendian))
            except ValueError as e:
                self.get_logger().error(str(e), throttle_duration_sec=5.0)
                return
            k = self.camera_info.k
            kk = (k[0], k[4], k[2], k[5])
            cands = []
            for cls, score, u, v, sx, sy in dets:
                c = tg.make_candidate(cls, score, u, v, sx, sy, depth, kk, cam_t, cam_q,
                                      max_half_window=self.max_half_window, point_mode=self.point_mode,
                                      axis_z=self.axis_z, shapes=self.shapes, floor_z=self.floor_z)
                if c is not None and 0.0 < c.point[0] and math.hypot(c.point[0], c.point[1]) <= self.max_range:
                    cands.append(c)
            best = tg.choose(cands, self.select)
            if best is None:
                self.stats['no_depth'] += 1
                return
            out = PoseStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.base_frame
            out.pose.position.x, out.pose.position.y, out.pose.position.z = best.point
            out.pose.orientation.w = 1.0
            self.pub.publish(out)
            self.stats['published'] += 1
            if len(cands) > 1:
                self.stats['multi'] += 1
            self.last_point = best.point

        def maybe_log(self):
            now = time.time()
            if now - self.t_log < 5.0:
                return
            dt, s = now - self.t_log, self.stats
            last = ('(%.3f, %.3f, %.3f)' % self.last_point) if self.last_point else '-'
            self.get_logger().info(
                '[%s] 발행 %.1f Hz | 안 보임 %d | 깊이·후보 없음 %d | 깊이 대기 %d | TF 실패 %d | 여러 개 중 선택 %d | 마지막 %s'
                % (self.target or '목표 없음', s['published'] / dt, s['not_visible'], s['no_depth'],
                   s['wait_depth'], s['tf_fail'], s['multi'], last))
            self.stats.clear()
            self.t_log = now

    rclpy.init(args=args)
    node = TargetPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
