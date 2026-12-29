"""목표 물체 3D 위치 계산 (interfaces.md 3.3). ROS에 의존하지 않는 순수 함수만 둔다.

검출 박스(px) + 같은 시각의 깊이 영상 + camera_info + 카메라 → base_link 변환으로
목표 물체의 base_link 위치를 구한다. target_pose_node와 단위 테스트가 같이 쓴다.

깊이로 잰 점 → 물체 중심축 보정(bbox_center_hit, axis_from_hit)은 정렬 노드
(feat/visual-servoing, visual_servoing/object_model.py, D)의 계산을 그대로 옮겼다.
정렬과 파지가 같은 물체 위치를 보게 하기 위해서다. 한쪽을 고치면 다른 쪽도 맞춘다.
"""
import math
from typing import NamedTuple, Optional, Sequence, Tuple

import numpy as np

# 클래스:반지름:높이 (m), 세워진 원기둥으로 근사. 정렬 노드 DEFAULT_OBJECT_SHAPES와 같은 값
# block 2.5×2.5×4 cm, pin 지름 2 × 5 cm, hex_nut 맞변 3 × 1.5 cm, bolt 몸통 지름 1.2 × 전체 6 cm
DEFAULT_OBJECT_SHAPES = ['block:0.0125:0.04', 'pin:0.010:0.05',
                         'hex_nut:0.015:0.015', 'bolt:0.006:0.06']

POINT_MODES = ('surface', 'axis')
AXIS_Z_MODES = ('hit', 'bottom', 'mid', 'top')
SELECT_MODES = ('bearing', 'score')

_RING = 48            # 둘레 표본 수
_LEVELS = 9           # 높이 표본 수
_ITERATIONS = 4       # 중심축 위치 반복 보정 횟수


class Cylinder(NamedTuple):
    radius: float
    height: float


NO_SHAPE = Cylinder(0.0, 1.0)   # 모르는 클래스: 잰 점을 그대로 씀


class Candidate(NamedTuple):
    cls: str
    score: float
    u: float               # 박스 중심 (px)
    v: float
    hit: Tuple[float, float, float]     # 깊이가 닿은 표면 점 (base_link)
    point: Tuple[float, float, float]   # 발행할 점 (base_link)


# ---------------------------------------------------------------- 깊이·좌표 변환

def decode_depth(encoding, data, height, width, step, is_bigendian=False):
    """sensor_msgs/Image 깊이 → m 단위 float32 배열. 32FC1(m), 16UC1(mm, 0은 측정 없음 → NaN)."""
    if encoding == '32FC1':
        dtype = np.dtype('>f4' if is_bigendian else '<f4')
    elif encoding == '16UC1':
        dtype = np.dtype('>u2' if is_bigendian else '<u2')
    else:
        raise ValueError('지원하지 않는 깊이 형식: %s' % encoding)
    row_items = step // dtype.itemsize
    arr = np.frombuffer(bytes(data), dtype=dtype).reshape(height, row_items)[:, :width]
    if encoding == '16UC1':
        out = arr.astype(np.float32) / 1000.0
        out[arr == 0] = np.nan
        return out
    return arr.astype(np.float32)


def depth_at(depth, u, v, half_window):
    """(u, v) 주변 (2*half_window+1)^2 영역의 유효 깊이 중앙값 (m). 없으면 None.

    NaN, inf, 0 이하 값은 뺀다 (interfaces.md 1.1).
    """
    h, w = depth.shape
    ui, vi = int(round(u)), int(round(v))
    if not (0 <= ui < w and 0 <= vi < h):
        return None
    u0, u1 = max(0, ui - half_window), min(w, ui + half_window + 1)
    v0, v1 = max(0, vi - half_window), min(h, vi + half_window + 1)
    patch = depth[v0:v1, u0:u1]
    valid = patch[np.isfinite(patch) & (patch > 0.0)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def half_window_for(size_x, size_y, max_half_window):
    """박스가 작으면 깊이 창도 줄인다 (박스 밖 바닥이 섞이지 않게). 최소 1 px."""
    return max(1, min(int(max_half_window), int(min(size_x, size_y) / 4)))


def pixel_to_camera(u, v, z, fx, fy, cx, cy):
    """픽셀 + 깊이 → camera_optical_frame 좌표 (x 오른쪽, y 아래, z 앞)."""
    return ((u - cx) * z / fx, (v - cy) * z / fy, z)


def quat_to_matrix(qx, qy, qz, qw):
    """쿼터니언 (x, y, z, w) → 3x3 회전 행렬."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def transform_point(point, translation, quaternion):
    """부모 ← 자식 변환 (translation, quaternion xyzw)으로 자식 좌표의 점을 부모 좌표로."""
    r = quat_to_matrix(*quaternion)
    return tuple(float(x) for x in r @ np.asarray(point, dtype=float) + np.asarray(translation, dtype=float))


def bearing(x, y):
    """base_link 기준 방위각 (rad). 0 = 정면, + = 왼쪽."""
    return math.atan2(y, x)


# ---------------------------------------------------------------- 물체 중심축 보정 (D 계산)

def parse_object_shapes(items: Sequence[str]) -> dict:
    """['pin:0.010:0.05', ...] → {'pin': Cylinder(0.010, 0.05)}. 형식이 틀리면 ValueError."""
    out = {}
    for item in items:
        parts = [p.strip() for p in item.split(':')]
        if len(parts) != 3 or not parts[0]:
            raise ValueError('object_shapes 형식은 "클래스:반지름:높이" (m): %r' % item)
        radius, height = float(parts[1]), float(parts[2])
        if radius < 0.0 or height <= 0.0:
            raise ValueError('object_shapes 반지름은 0 이상, 높이는 0 초과: %r' % item)
        out[parts[0]] = Cylinder(radius, height)
    return out


def _surface(axis_xy, shape, floor_z):
    a = np.linspace(0.0, 2.0 * math.pi, _RING, endpoint=False)
    z = np.linspace(floor_z, floor_z + shape.height, _LEVELS)
    aa, zz = np.meshgrid(a, z)
    return np.stack([axis_xy[0] + shape.radius * np.cos(aa).ravel(),
                     axis_xy[1] + shape.radius * np.sin(aa).ravel(), zz.ravel()], axis=1)


def ray_hit(origin, ray, axis_xy, shape, floor_z):
    """광선이 세워진 원기둥(옆면, 윗면)에 처음 닿는 점. 안 닿으면 None."""
    origin = np.asarray(origin, dtype=float)
    ray = np.asarray(ray, dtype=float)
    hits = []
    ox, oy = origin[0] - axis_xy[0], origin[1] - axis_xy[1]
    a = ray[0] ** 2 + ray[1] ** 2
    if a > 1e-12:
        b = 2.0 * (ox * ray[0] + oy * ray[1])
        c = ox * ox + oy * oy - shape.radius ** 2
        disc = b * b - 4.0 * a * c
        if disc >= 0.0:
            for t in ((-b - math.sqrt(disc)) / (2 * a), (-b + math.sqrt(disc)) / (2 * a)):
                z = origin[2] + t * ray[2]
                if t > 0.0 and floor_z <= z <= floor_z + shape.height:
                    hits.append(t)
    if abs(ray[2]) > 1e-12:
        t = (floor_z + shape.height - origin[2]) / ray[2]
        p = origin + t * ray
        if t > 0.0 and (p[0] - axis_xy[0]) ** 2 + (p[1] - axis_xy[1]) ** 2 <= shape.radius ** 2:
            hits.append(t)
    return origin + min(hits) * ray if hits else None


def project_bbox(axis_xy, shape, floor_z, cam_t, cam_q, k):
    """중심축이 axis_xy인 원기둥이 화면에 그리는 박스 (u0, v0, u1, v1). 카메라 뒤면 None."""
    fx, fy, cx, cy = k
    r = quat_to_matrix(*cam_q)
    q = (_surface(axis_xy, shape, floor_z) - np.asarray(cam_t, dtype=float)) @ r
    if np.any(q[:, 2] <= 1e-6):
        return None
    u, v = fx * q[:, 0] / q[:, 2] + cx, fy * q[:, 1] / q[:, 2] + cy
    return float(u.min()), float(v.min()), float(u.max()), float(v.max())


def bbox_center_hit(axis_xy, shape, floor_z, cam_t, cam_q, k) -> Optional[np.ndarray]:
    """중심축이 axis_xy인 원기둥에서 bbox 중심 픽셀 광선이 닿는 점 (base_link)."""
    box = project_bbox(axis_xy, shape, floor_z, cam_t, cam_q, k)
    if box is None:
        return None
    fx, fy, cx, cy = k
    uc, vc = (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0
    ray = quat_to_matrix(*cam_q) @ np.array([(uc - cx) / fx, (vc - cy) / fy, 1.0])
    return ray_hit(cam_t, ray, axis_xy, shape, floor_z)


def axis_from_hit(hit_b, shape, floor_z, cam_t, cam_q, k) -> Tuple[float, float]:
    """잰 점(bbox 중심 깊이, base_link) → 원기둥 중심축 (x, y).

    중심축을 가정 → 그때 닿을 점 계산 → 잰 점과의 차이만큼 중심축을 옮기기를 반복한다.
    """
    hit = np.asarray(hit_b, dtype=float)
    if shape.radius <= 0.0:
        return float(hit[0]), float(hit[1])
    d = hit[:2] - np.asarray(cam_t, dtype=float)[:2]
    n = float(np.hypot(*d))
    axis = hit[:2] + (shape.radius * d / n if n > 1e-9 else 0.0)   # 첫 추정: 옆면에 닿았다고 봄
    for _ in range(_ITERATIONS):
        predicted = bbox_center_hit(axis, shape, floor_z, cam_t, cam_q, k)
        if predicted is None:
            break
        axis = axis + (hit[:2] - predicted[:2])
    return float(axis[0]), float(axis[1])


def axis_z_value(mode, hit_z, shape, floor_z):
    """중심축 모드에서 발행할 z. hit = 잰 점 높이 그대로."""
    if mode == 'bottom':
        return floor_z
    if mode == 'mid':
        return floor_z + shape.height / 2.0
    if mode == 'top':
        return floor_z + shape.height
    return hit_z


# ---------------------------------------------------------------- 후보 계산·선택

def make_candidate(cls, score, u, v, size_x, size_y, depth, k, cam_t, cam_q, *,
                   max_half_window=3, point_mode='surface', axis_z='mid',
                   shapes=None, floor_z=-0.05):
    """검출 1개 → Candidate. 깊이가 없으면 None."""
    fx, fy, cx, cy = k
    z = depth_at(depth, u, v, half_window_for(size_x, size_y, max_half_window))
    if z is None:
        return None
    hit = transform_point(pixel_to_camera(u, v, z, fx, fy, cx, cy), cam_t, cam_q)
    if point_mode == 'axis':
        shape = (shapes or {}).get(cls, NO_SHAPE)
        ax, ay = axis_from_hit(hit, shape, floor_z, cam_t, cam_q, k)
        point = (ax, ay, axis_z_value(axis_z, hit[2], shape, floor_z))
    else:
        point = hit
    if not all(math.isfinite(p) for p in point):
        return None
    return Candidate(cls, float(score), float(u), float(v), hit, tuple(float(p) for p in point))


def choose(cands, mode='bearing'):
    """같은 클래스 후보 중 하나를 고른다.

    bearing: base_link 정면(방위각 0)에 가장 가까운 것. 정렬이 끝나면 목표가 차체 정면에 오므로
             정렬이 고른 물체와 같은 물체를 고르게 된다 (interfaces.md 4.1, 5.1).
    score  : 신뢰도가 가장 높은 것.
    """
    if not cands:
        return None
    if mode == 'score':
        return max(cands, key=lambda c: c.score)
    return min(cands, key=lambda c: abs(bearing(c.point[0], c.point[1])))
