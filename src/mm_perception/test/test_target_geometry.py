"""target_geometry 단위 테스트 (ROS 없이 실행): python3 -m pytest src/mm_perception/test"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'mm_perception'))
import target_geometry as tg  # noqa: E402

W, H = 160, 120
FX = FY = (W / 2) / math.tan(1.047 / 2)       # 팀 카메라와 같은 수평 화각 1.047 rad
K = (FX, FY, W / 2, H / 2)
FLOOR_Z = -0.05


def matrix_to_quat(m):
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    s = math.sqrt(tr + 1.0) * 2
    return ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s)


def camera(pitch_deg, t=(0.10, 0.0, 0.25)):
    """base_link에서 pitch만큼 아래를 보는 카메라의 (translation, quaternion) — optical 프레임."""
    p = math.radians(pitch_deg)
    c, s = math.cos(p), math.sin(p)
    r_base_cam = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    r_cam_opt = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    return t, matrix_to_quat(r_base_cam @ r_cam_opt)


def render_depth(objs, cam_t, cam_q):
    """바닥(z=FLOOR_Z) + 원기둥들의 깊이 영상 (optical z, m)."""
    r = tg.quat_to_matrix(*cam_q)
    o = np.asarray(cam_t, float)
    depth = np.full((H, W), np.nan, np.float32)
    for v in range(H):
        for u in range(W):
            ray = r @ np.array([(u + 0.5 - K[2]) / K[0], (v + 0.5 - K[3]) / K[1], 1.0])
            best = None
            if ray[2] < -1e-9:
                t = (FLOOR_Z - o[2]) / ray[2]
                best = o + t * ray
            for axis, shape in objs:
                p = tg.ray_hit(o, ray, axis, shape, FLOOR_Z)
                if p is not None and (best is None or np.linalg.norm(p - o) < np.linalg.norm(best - o)):
                    best = p
            if best is not None:
                depth[v, u] = float((best - o) @ r[:, 2])
    return depth


def detection(axis, shape, cam_t, cam_q):
    u0, v0, u1, v1 = tg.project_bbox(axis, shape, FLOOR_Z, cam_t, cam_q, K)
    return (u0 + u1) / 2, (v0 + v1) / 2, u1 - u0, v1 - v0


@pytest.mark.parametrize('pitch,axis', [(30, (0.45, 0.0)), (55, (0.32, 0.03)), (70, (0.22, -0.02))])
@pytest.mark.parametrize('name', ['pin', 'block', 'hex_nut', 'bolt'])
def test_axis_mode_recovers_center(pitch, axis, name):
    shapes = tg.parse_object_shapes(tg.DEFAULT_OBJECT_SHAPES)
    shape = shapes[name]
    cam_t, cam_q = camera(pitch)
    depth = render_depth([(axis, shape)], cam_t, cam_q)
    u, v, sx, sy = detection(axis, shape, cam_t, cam_q)
    c = tg.make_candidate(name, 0.9, u, v, sx, sy, depth, K, cam_t, cam_q,
                          point_mode='axis', axis_z='mid', shapes=shapes, floor_z=FLOOR_Z)
    assert c is not None
    err = math.hypot(c.point[0] - axis[0], c.point[1] - axis[1])
    assert err < 0.004, (name, pitch, err)            # 160 px 영상에서도 4 mm 이내
    assert abs(c.point[2] - (FLOOR_Z + shape.height / 2)) < 1e-9
    # 표면 점은 중심축보다 카메라 쪽(가까이)에 있어야 한다
    d_hit = math.hypot(c.hit[0] - cam_t[0], c.hit[1] - cam_t[1])
    d_axis = math.hypot(axis[0] - cam_t[0], axis[1] - cam_t[1])
    assert d_hit <= d_axis + 1e-3


def test_surface_mode_returns_measured_point():
    shape = tg.Cylinder(0.010, 0.05)
    cam_t, cam_q = camera(30)
    depth = render_depth([((0.45, 0.0), shape)], cam_t, cam_q)
    u, v, sx, sy = detection((0.45, 0.0), shape, cam_t, cam_q)
    c = tg.make_candidate('pin', 0.9, u, v, sx, sy, depth, K, cam_t, cam_q, point_mode='surface')
    assert c.point == c.hit
    assert abs(c.point[0] - (0.45 - 0.010)) < 0.006    # 옆면 앞쪽에 닿음


def test_choose_bearing_picks_front_object():
    shapes = tg.parse_object_shapes(tg.DEFAULT_OBJECT_SHAPES)
    cam_t, cam_q = camera(40)
    objs = [((0.38, 0.12), shapes['pin']), ((0.38, -0.01), shapes['pin'])]
    depth = render_depth(objs, cam_t, cam_q)
    cands = []
    for axis, shape in objs:
        u, v, sx, sy = detection(axis, shape, cam_t, cam_q)
        cands.append(tg.make_candidate('pin', 0.99 if axis[1] > 0 else 0.6, u, v, sx, sy, depth, K,
                                       cam_t, cam_q, point_mode='axis', shapes=shapes))
    assert abs(tg.choose(cands, 'bearing').point[1] - (-0.01)) < 0.005
    assert abs(tg.choose(cands, 'score').point[1] - 0.12) < 0.005
    assert tg.choose([], 'bearing') is None


def test_depth_helpers():
    raw = np.array([[0, 1000], [2000, 0]], dtype='<u2')
    d = tg.decode_depth('16UC1', raw.tobytes(), 2, 2, 4)
    assert np.isnan(d[0, 0]) and d[0, 1] == pytest.approx(1.0)
    assert tg.depth_at(d, 0, 0, 1) == pytest.approx(1.5)          # NaN은 빼고 중앙값
    assert tg.depth_at(np.full((3, 3), np.nan, np.float32), 1, 1, 1) is None
    assert tg.depth_at(d, 5, 5, 1) is None
    f = np.array([[1.25]], dtype='<f4')
    assert tg.decode_depth('32FC1', f.tobytes(), 1, 1, 4)[0, 0] == pytest.approx(1.25)
    with pytest.raises(ValueError):
        tg.decode_depth('8UC1', b'\0', 1, 1, 1)
    assert tg.half_window_for(8, 40, 3) == 2 and tg.half_window_for(2, 2, 3) == 1


def test_parse_object_shapes_rejects_bad():
    with pytest.raises(ValueError):
        tg.parse_object_shapes(['pin:0.01'])
    with pytest.raises(ValueError):
        tg.parse_object_shapes(['pin:-1:0.05'])
