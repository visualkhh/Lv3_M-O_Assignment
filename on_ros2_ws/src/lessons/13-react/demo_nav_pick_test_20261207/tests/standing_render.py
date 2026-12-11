"""세운 물품 가짜 깊이 렌더(STANDING-FACE 시험용): 바닥 z=0 + 세운 원통('vcyl') 또는 상자('box').
카메라 광학 좌표(z 앞·x 오른쪽·y 아래). ROS 없음.
해상도는 search_spin이 실제로 받는 aligned 깊이(/camera/aligned_depth_to_color, 컬러 640×360·fx 454.39 공장값,
artifacts/meas_20261209)와 같게 한다. 깊이 원래 해상도(424×240·fx 212.56)로 렌더하면 23 mm 띠 점이 20개 아래로 떨어지지만,
원주 실물(같은 aligned 640×360)에서는 포켓볼 W_A가 모든 장에서 잡혔다(O1) — 정보량은 원래 해상도가 정하므로 잡음 효과는 시험이 못 본다.
(lying_render.py는 200×150·초점 170이라 얇은 면 띠 점이 20개 아래로 떨어져 세운 물품 시험에 못 씀 — 그 파일은 고치지 않음)"""
import math

import numpy as np

W, H, F = 640, 360, 454.39
K = [F, 0, W / 2, 0, F, H / 2, 0, 0, 1]


def cam_T(pos, look):
    """카메라(광학: z 앞, x 오른쪽, y 아래) → odom 4×4. lying_render.cam_T와 같음."""
    pos, look = np.asarray(pos, float), np.asarray(look, float)
    z = look - pos; z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.]); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, pos
    return T


def render(T, shape, noise=0.0, seed=0):
    """shape = ('vcyl', c, r, Hh) 세운 원통 또는 ('box', c, axis_deg, L, S, Hh) 바닥에 선 상자(L = axis 방향 변)."""
    v, u = np.mgrid[0:H, 0:W]
    d = np.stack([(u - K[2]) / F, (v - K[5]) / F, np.ones_like(u, float)], -1)
    R, o = T[:3, :3], T[:3, 3]
    dw = d @ R.T
    best = np.where(dw[..., 2] < -1e-9, -o[2] / dw[..., 2], np.inf)                       # 바닥
    c = np.asarray(shape[1], float)
    if shape[0] == 'vcyl':
        r, Hh = shape[2], shape[3]
        ox, oy = o[0] - c[0], o[1] - c[1]
        dx, dy, dz = dw[..., 0], dw[..., 1], dw[..., 2]
        A = dx * dx + dy * dy; B = 2 * (ox * dx + oy * dy); C = ox * ox + oy * oy - r * r
        disc = B * B - 4 * A * C
        with np.errstate(invalid='ignore', divide='ignore'):
            t1 = (-B - np.sqrt(disc)) / (2 * A)
            tc = (Hh - o[2]) / dz
        z1 = o[2] + t1 * dz
        best = np.where((disc >= 0) & (t1 > 0) & (z1 >= 0) & (z1 <= Hh), np.minimum(best, t1), best)   # 옆면
        qx, qy = ox + tc * dx, oy + tc * dy
        best = np.where((tc > 0) & (qx * qx + qy * qy <= r * r), np.minimum(best, tc), best)            # 윗면
    else:
        th = math.radians(shape[2])
        ex, ey = np.array([math.cos(th), math.sin(th), 0]), np.array([-math.sin(th), math.cos(th), 0])
        L, S, Hh = shape[3], shape[4], shape[5]
        oc = o - np.array([c[0], c[1], Hh / 2])
        lo, hi = np.full((H, W), -np.inf), np.full((H, W), np.inf)
        for e, half in ((ex, L / 2), (ey, S / 2), (np.array([0, 0, 1.]), Hh / 2)):
            oe, de = oc @ e, dw @ e
            with np.errstate(invalid='ignore', divide='ignore'):
                a1, a2 = (-half - oe) / de, (half - oe) / de
            tmin, tmax = np.minimum(a1, a2), np.maximum(a1, a2)
            par = np.abs(de) < 1e-12
            tmin = np.where(par, np.where(np.abs(oe) <= half, -np.inf, np.inf), tmin)
            tmax = np.where(par, np.where(np.abs(oe) <= half, np.inf, -np.inf), tmax)
            lo, hi = np.maximum(lo, tmin), np.minimum(hi, tmax)
        best = np.where((lo <= hi) & (lo > 0), np.minimum(best, lo), best)
    depth = np.where(np.isfinite(best), best, 0.0)                                       # 광선 z=1이라 t가 곧 깊이(m)
    if noise:
        depth = depth + np.random.default_rng(seed).normal(0, noise, depth.shape) * (depth > 0)
    depth[depth > 1.6] = 0
    return (depth * 1000).astype(np.uint16)


def cam_from_base(base_xy, heading, fwd=0.0415, left=0.0, hgt=0.35):
    """차체 중심·방향 → 카메라 자리. 실물 D435(정면 자세)는 차체 중심 앞 .0415·왼쪽 .0325(시험 S6에서 따로 봄)."""
    c, s = math.cos(heading), math.sin(heading)
    return (base_xy[0] + fwd * c - left * s, base_xy[1] + fwd * s + left * c, hgt)


def frames_at(cam_xyz, item_xy, shape, n=4, look_z=0.04):
    T = cam_T(cam_xyz, (item_xy[0], item_xy[1], look_z))
    return [(render(T, shape, noise=0.001, seed=i), K, T) for i in range(n)]
