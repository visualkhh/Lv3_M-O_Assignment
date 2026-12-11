#!/usr/bin/env python3
"""trash_shape_o1 가짜 시험: 핀홀 카메라로 원통·상자 깊이를 그려 잰 모양이 맞는지(GPU·로봇 0).
python3 lessons/13-react/tests/test_trash_shape_o1.py"""
import math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
import trash_shape_o1 as S

FAILS = []
def ok(c, m):
    print(('PASS ' if c else 'FAIL ') + m)
    if not c:
        FAILS.append(m)

K = [454.39, 0., 323.27, 0., 454.26, 183.85, 0., 0., 1.]     # 640×360 공장값
W, H = 640, 360


def cam_pose(pos, yaw, pitch_down):
    """광학 좌표(x 오른쪽, y 아래, z 앞) → odom 4×4."""
    f = np.array([math.cos(pitch_down) * math.cos(yaw), math.cos(pitch_down) * math.sin(yaw), -math.sin(pitch_down)])
    x = np.array([math.sin(yaw), -math.cos(yaw), 0.])
    y = np.cross(f, x)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, f])
    T[:3, 3] = pos
    return T


def render(T, cyl=None, box=None):
    """바닥 z=0 + 세운 원통(cx, cy, r, h) 또는 축 정렬 상자((x0, x1), (y0, y1), h, yaw) → 깊이(mm)."""
    v, u = np.mgrid[0:H, 0:W]
    dc = np.stack([(u - K[2]) / K[0], (v - K[5]) / K[4], np.ones((H, W))], -1)
    d = dc @ T[:3, :3].T
    C = T[:3, 3]
    t = np.full((H, W), np.inf)
    tf = np.where(d[..., 2] < 0, -C[2] / np.where(d[..., 2] < 0, d[..., 2], -1), np.inf)
    t = np.minimum(t, tf)
    if cyl:
        cx, cy, r, hh = cyl
        ox, oy = C[0] - cx, C[1] - cy
        a = d[..., 0] ** 2 + d[..., 1] ** 2
        b = 2 * (ox * d[..., 0] + oy * d[..., 1])
        c = ox ** 2 + oy ** 2 - r ** 2
        disc = b * b - 4 * a * c
        s = np.where(disc >= 0, (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a), np.inf)
        z = C[2] + s * d[..., 2]
        t = np.where((s > 0) & (z >= 0) & (z <= hh), np.minimum(t, s), t)
        st = (hh - C[2]) / d[..., 2]
        px, py = C[0] + st * d[..., 0] - cx, C[1] + st * d[..., 1] - cy
        t = np.where((st > 0) & (px ** 2 + py ** 2 <= r ** 2), np.minimum(t, st), t)
    if box:
        (x0, x1), (y0, y1), hh, yaw = box
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        ca, sa = math.cos(-yaw), math.sin(-yaw)
        Cl = np.array([ca * (C[0] - cx) - sa * (C[1] - cy), sa * (C[0] - cx) + ca * (C[1] - cy), C[2]])
        dl = np.stack([ca * d[..., 0] - sa * d[..., 1], sa * d[..., 0] + ca * d[..., 1], d[..., 2]], -1)
        lo = np.array([-(x1 - x0) / 2, -(y1 - y0) / 2, 0.]); hi = -lo; hi[2] = hh
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (lo - Cl) / dl, (hi - Cl) / dl
        tn = np.nanmax(np.minimum(t1, t2), -1); tx = np.nanmin(np.maximum(t1, t2), -1)
        t = np.where((tn <= tx) & (tn > 0), np.minimum(t, tn), t)
    out = np.where(np.isfinite(t), t * 1000, 0)
    return np.round(out).astype(np.int32)


def frame(T, depth, target):
    P, okm = S.cloud(depth, K, T)
    base = T[:2, 3]
    h = S.floor_height(P, okm, base)
    Q, hq, Dq = S.object_points(P, okm, h, (0, 0, W, H), target, D=depth / 1000.)
    return S.measure(Q, hq, T[:2, 3], float(np.median(Dq)) / K[0])


def main():
    # 세운 콜라: 카메라 높이 .27, 아래 31°, .5 m 앞
    pos = np.array([0., 0., .27])
    for yaw in (0., math.radians(60)):
        T = cam_pose(pos, yaw, math.radians(31))
        tgt = (pos[0] + .5 * math.cos(yaw), pos[1] + .5 * math.sin(yaw))
        m = frame(T, render(T, cyl=(*tgt, .02625, .133)), tgt)
        ok(m is not None and abs(m['H'] - .133) < .003, f'세운 원통 H .133 (잰 {m and m["H"]}) yaw {math.degrees(yaw):.0f}')
        ok(m is not None and m['W_A'] is not None and abs(m['W_A'] - .0525) < .0015,
           f'세운 원통 옆 잡기 폭 W_A ≈ 52.5 mm (잰 {m and m["W_A"]})')
    # 누운 상자(초코에몽 lying_wide: 높이 .037, 118×50): 긴 축을 따라 볼 때와 옆에서 볼 때
    T = cam_pose(pos, 0., math.radians(31))
    for yaw_obj, want, name in ((0., .050, '긴 축을 따라 봄 → 닫는 방향 = 짧은 변 .050'), (math.pi / 2, .118, '옆에서 봄 → 닫는 방향 = 긴 변 .118')):
        bx = ((.46, .54), (-.03, .03), .037, yaw_obj)
        L_, S_ = (.118, .050)
        bx = ((.5 - L_ / 2, .5 + L_ / 2), (-S_ / 2, S_ / 2), .037, yaw_obj)
        m = frame(T, render(T, box=bx), (.5, 0.))
        ok(m is not None and abs(m['H'] - .037) < .003, f'누운 상자 H .037 (잰 {m and m["H"]})')
        ok(m is not None and m['W_B'] is not None and abs(m['W_B'] - want) < (.002 if want < .06 else .005), f'누운 상자 W_B: {name} (잰 {m and m["W_B"]})')
    # 사방에서 본 점을 합치면 L·S가 실측에 가까움(원통 지름)
    Qs = []
    for k in range(12):
        yaw = 2 * math.pi * k / 12
        tgt = (0., 0.)
        p = np.array([-.5 * math.cos(yaw), -.5 * math.sin(yaw), .27])
        T = cam_pose(p, yaw, math.radians(31))
        d = render(T, cyl=(0., 0., .02625, .133))
        P, okm = S.cloud(d, K, T)
        h = S.floor_height(P, okm, T[:2, 3])
        Q, hq = S.object_points(P, okm, h, (0, 0, W, H), tgt)
        Qs.append(Q)
    L, Sm, th = S.min_rect(np.vstack(Qs)[:, :2])
    ok(abs(L - .0525) < .004 and abs(Sm - .0525) < .004, f'12방향 합친 원통 바닥 L {L:.4f}·S {Sm:.4f} ≈ .0525')
    # 순수 함수
    L, Sm, th = S.min_rect(np.array([[x, y] for x in np.linspace(0, .118, 60) for y in np.linspace(0, .05, 30)]) @ np.array([[0, 1], [-1, 0.]]).T)
    ok(abs(L - .118) < .004 and abs(Sm - .05) < .003 and abs(math.degrees(th) - 90) < 2, f'min_rect 90° 돌린 직사각형 {L:.3f}×{Sm:.3f} θ {math.degrees(th):.0f}')
    ok(abs(S.fold_angle(0., 0.)) < 1e-9 and abs(S.fold_angle(math.pi, 0.)) < 1e-9 and abs(S.fold_angle(math.pi / 2, 0.) - 90) < 1e-9
       and abs(S.fold_angle(math.radians(100), 0.) - 80) < 1e-9, '축 각 접기 [0, 90]')
    ok(abs(S.band_extent(np.linspace(0, .05, 1001), .001) - (.05 * .96 / .96 + .001)) < 2e-4, '띠 폭 보정: 고른 점 2~98 % ÷.96 + 한 화소')
    ok(S.pick_band([(.12, .03), (.115, .05), (.11, .052), (.105, .052)]) == (.115, .05), '띠 고르기: 폭 차 ≤ 5 mm인 첫 띠')
    ok(S.pick_band([(.12, .03), (.115, None), (.11, .06)]) is None, '띠 고르기: 없으면 None')
    e, view = S.close_axis((0, 0), (1, 0))
    ok(np.allclose(e, [0, 1]) and view == 0, '닫는 방향 = 보는 방향에 수직')
    print('FAILS', len(FAILS))
    sys.exit(1 if FAILS else 0)


if __name__ == '__main__':
    main()
