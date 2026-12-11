"""누운 물품 가짜 깊이 렌더(시험 공용): 바닥 z=0 + 원통/상자 하나, 카메라 광학 좌표(z 앞·x 오른쪽·y 아래). ROS 없음."""
import math

import numpy as np

W, H, F = 200, 150, 170.0
K = [F, 0, W / 2, 0, F, H / 2, 0, 0, 1]


def cam_T(pos, look):
    """카메라(광학: z 앞, x 오른쪽, y 아래) → odom 4×4."""
    pos, look = np.asarray(pos, float), np.asarray(look, float)
    z = look - pos; z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.]); x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, pos
    return T


def render(T, shape, noise=0.0, seed=0):
    """바닥(z=0) + 물품 하나 깊이(mm). shape = ('cyl', c, axis_deg, r, L) 또는 ('box', c, axis_deg, L, S, Hh)."""
    v, u = np.mgrid[0:H, 0:W]
    d = np.stack([(u - K[2]) / F, (v - K[5]) / F, np.ones_like(u, float)], -1)          # 카메라 좌표 광선(z=1)
    R, o = T[:3, :3], T[:3, 3]
    dw = d @ R.T                                                                          # odom 방향(z 성분 = 광선 깊이 1당)
    best = np.full((H, W), np.inf)
    tf = np.where(dw[..., 2] < -1e-9, -o[2] / dw[..., 2], np.inf)                        # 바닥
    best = np.minimum(best, tf)
    kind, c = shape[0], np.asarray(shape[1], float)
    th = math.radians(shape[2]); ex, ey = np.array([math.cos(th), math.sin(th), 0]), np.array([-math.sin(th), math.cos(th), 0])
    if kind == 'cyl':
        r, L = shape[3], shape[4]
        oc = o - np.array([c[0], c[1], r])
        # 원통 좌표: s(축), q(옆), z(위)
        os_, oq, oz = oc @ ex, oc @ ey, oc[2]
        ds, dq, dz = dw @ ex, dw @ ey, dw[..., 2]
        A = dq ** 2 + dz ** 2; B = 2 * (oq * dq + oz * dz); C = oq ** 2 + oz ** 2 - r * r
        disc = B * B - 4 * A * C
        with np.errstate(invalid='ignore', divide='ignore'):
            t1 = (-B - np.sqrt(disc)) / (2 * A)
        ok = (disc >= 0) & (t1 > 0) & (np.abs(os_ + t1 * ds) <= L / 2)
        best = np.where(ok, np.minimum(best, t1), best)
        for sgn in (-1, 1):                                                               # 끝면
            with np.errstate(invalid='ignore', divide='ignore'):
                tc = (sgn * L / 2 - os_) / ds
            qq, zz = oq + tc * dq, oz + tc * dz
            okc = (tc > 0) & (qq * qq + zz * zz <= r * r)
            best = np.where(okc, np.minimum(best, tc), best)
    else:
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
        okb = (lo <= hi) & (lo > 0)
        best = np.where(okb, np.minimum(best, lo), best)
    depth = np.where(np.isfinite(best), best, 0.0)                                       # 광선 z=1이라 t가 곧 깊이(m)
    if noise:
        depth = depth + np.random.default_rng(seed).normal(0, noise, depth.shape) * (depth > 0)
    depth[(depth > 1.6)] = 0
    return (depth * 1000).astype(np.uint16)


def frames_for(cam_xy, item_xy, shape, n=4, h=0.35, look_z=0.02):
    T = cam_T((cam_xy[0], cam_xy[1], h), (item_xy[0], item_xy[1], look_z))
    return [(render(T, shape, noise=0.001, seed=i), K, T) for i in range(n)]


