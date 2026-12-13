# -*- coding: utf-8 -*-
"""12-10 SEEN-FLOOR-V1: 라이다 정합 위치 보정(LO)·본 바닥 격자 지도(SEEN)·운반 길(A*) — ROS 없는 순수 계산.

배경(run 150311): 카펫 제자리 회전에서 odom이 회전을 약 9% 더 셈(사용자 관찰 360°=실제 약 330°) → 회전 합 약 370°에서
정렬점 방향이 수거함을 빗나감. 운반 길은 '카메라로 본 바닥만'(사용자 0-GM) — 지금은 지나온 길만 써서 되짚기가 김.

좌표: 모든 점은 odom 평면 (x, y). SE2는 3×3 동차 행렬.
"""
import heapq
import math
import os
import pickle
import subprocess
import sys
import threading
import time

import numpy as np


# ---------------- SE2 ----------------
def se2(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def se2_inv(T):
    R = T[:2, :2]
    t = T[:2, 2]
    out = np.eye(3)
    out[:2, :2] = R.T
    out[:2, 2] = -R.T @ t
    return out


def se2_xyth(T):
    return float(T[0, 2]), float(T[1, 2]), math.atan2(T[1, 0], T[0, 0])


def apply_pt(G, p):
    v = G @ np.array([p[0], p[1], 1.0])
    return (float(v[0]), float(v[1]))


def apply_dir(G, d):
    v = G[:2, :2] @ np.array([d[0], d[1]])
    return (float(v[0]), float(v[1]))


def drift_G(pose_k, d_odom, d_true):
    """키프레임 pose_k(odom SE2)에서 odom 상대 이동 d_odom, 정합 상대 이동 d_true일 때,
    '맞는 프레임' 좌표 → 지금 odom 좌표로 바꾸는 G = P_k · D_odom · D_true⁻¹ · P_k⁻¹.
    (제자리 회전이면 로봇 자리를 중심으로 (odom 회전 − 실제 회전)만큼 돌림)"""
    return pose_k @ d_odom @ se2_inv(d_true) @ se2_inv(pose_k)


# ---------------- 스캔 → 점 ----------------
def scan_points(ranges, angle_min, angle_inc, lidar_pose=(0.0, 0.0, 0.0), rmin=0.25, rmax=3.5, exclude=None):
    """LaserScan → base_footprint 평면 점 N×2. exclude=[(x, y, r), …](base 좌표) 안 점은 뺌(든 물품 등)."""
    r = np.asarray(ranges, float)
    a = angle_min + np.arange(len(r)) * angle_inc
    ok = np.isfinite(r) & (r >= rmin) & (r <= rmax)
    lx, ly, lth = lidar_pose
    P = np.stack([lx + r[ok] * np.cos(a[ok] + lth), ly + r[ok] * np.sin(a[ok] + lth)], 1)
    for ex, ey, er in (exclude or []):
        P = P[np.hypot(P[:, 0] - ex, P[:, 1] - ey) >= er]
    return P


# ---------------- ICP ----------------
ICP_RMS_MAX = 0.012   # 12-10 실측 재생 최대 .0089(점대선), 점대점 잘못 수렴 .022
ICP_PAIR_MIN = 0.85   # 실측 .95~.98
ICP_PAIR_D = 0.10


def _normals(A, k=6, span=0.15, flat=0.2):
    """A 점마다 이웃 k개로 법선(직선 모양일 때만). → (법선, 쓸 수 있음). 한 번에 계산(Pi에서 GIL 오래 안 잡게)."""
    d2 = ((A[:, None, :] - A[None, :, :]) ** 2).sum(-1)
    idx = np.argsort(d2, 1)[:, :k]
    far = np.sqrt(np.take_along_axis(d2, idx[:, -1:], 1)[:, 0]) > span
    P = A[idx]
    Q = P - P.mean(1, keepdims=True)
    C = np.einsum('nki,nkj->nij', Q, Q) / max(1, k - 1)
    w, v = np.linalg.eigh(C)
    good = (~far) & (w[:, 0] < flat * w[:, 1])
    Nn = np.where(good[:, None], v[:, :, 0], 0.0)
    return Nn, good


def icp2d(A, B, init=(0.0, 0.0, 0.0), iters=50, trim=0.8, pair_d=ICP_PAIR_D):
    """B(지금 base 점)를 A(키프레임 base 점) 프레임으로 옮기는 (dx, dy, dth) → (T 3×3, rms, 짝 비율).
    점대선(A 법선) Gauss-Newton. 12-10 실측 재생: 점대점은 시작값(odom) 쪽으로 치우쳐 360° 회전에서 8° 덜 바로잡음
    (점대점 351.3° vs 점대선 343.5°, 정지 scan 직접 343.2°, 카메라 콜라 위치와 1.2 cm 일치) → 점대선 사용."""
    A = np.asarray(A, float)
    B = np.asarray(B, float)
    x = np.array(init, float)
    if len(A) < 20 or len(B) < 20:
        return se2(*x), float('inf'), 0.0
    Nn, good = _normals(A)
    if good.sum() < 20:
        return se2(*x), float('inf'), 0.0
    A2, N2 = A[good], Nn[good]
    for it in range(iters):
        c, s_ = math.cos(x[2]), math.sin(x[2])
        Bt = B @ np.array([[c, -s_], [s_, c]]).T + x[:2]
        d2 = ((Bt[:, None, :] - A2[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1)
        dm = np.sqrt(d2[np.arange(len(Bt)), j])
        gate = pair_d if it > 3 else max(pair_d, 0.30)
        ok = np.where(dm < gate)[0]
        if len(ok) < 10:
            return se2(*x), float('inf'), 0.0
        keep = ok[np.argsort(dm[ok])[:max(10, int(len(ok) * trim))]]
        p, q, n = Bt[keep], A2[j[keep]], N2[j[keep]]
        r = ((p - q) * n).sum(1)
        pr = p - x[:2]
        J = np.c_[n[:, 0], n[:, 1], -pr[:, 1] * n[:, 0] + pr[:, 0] * n[:, 1]]
        dx = np.linalg.lstsq(J, -r, rcond=None)[0]
        x = x + dx
        if np.abs(dx).max() < 1e-6:
            break
    T = se2(*x)
    Bt = B @ T[:2, :2].T + T[:2, 2]
    d = np.sqrt(((Bt[:, None, :] - A[None, :, :]) ** 2).sum(-1).min(1))
    ok = d < pair_d
    frac = float(ok.mean())
    rms = float(np.sqrt((np.sort(d[ok])[:max(1, int(ok.sum() * trim))] ** 2).mean())) if ok.any() else float('inf')
    return T, rms, frac


def icp_ok(T, rms, frac, d_odom, rms_max=ICP_RMS_MAX, frac_min=ICP_PAIR_MIN, check_odom=True):
    """정합 품질 + odom과의 차이가 그럴듯한지(회전 25%+3°, 이동 .05+20%).
    check_odom=False(정렬점 재고정): 품질만 — 보정 크기는 부르는 쪽 한계(Lv3 Q4 .20 m·10°)로 판단."""
    if not (rms < rms_max and frac > frac_min):
        return False, f'정합 품질 부족(rms {rms:.3f}, 짝 {frac:.2f})'
    if not check_odom:
        return True, f'정합 rms {rms:.3f}·짝 {frac:.2f}'
    xo, yo, tho = se2_xyth(d_odom)
    xt, yt, tht = se2_xyth(T)
    dth = abs(math.remainder(tht - tho, 2 * math.pi))
    if dth > 0.25 * abs(tho) + math.radians(3):
        return False, f'회전 차이 {math.degrees(dth):.1f}° > 25%+3°'
    dl = math.hypot(xt - xo, yt - yo)
    if dl > 0.05 + 0.2 * math.hypot(xo, yo):
        return False, f'이동 차이 {dl:.3f} m > .05+20%'
    return True, f'정합 rms {rms:.3f}·짝 {frac:.2f}, odom 대비 회전 {math.degrees(math.remainder(tho - tht, 2 * math.pi)):+.1f}°·이동 {dl:.3f} m'


LO_KF_TH = math.radians(10)   # 키프레임: odom 회전 10° 또는
LO_KF_D = 0.10                # 이동 .10 m마다 정합


PLAN_TIMEOUT_TAG = '길찾기 시간'   # ASTAR-LIMIT-01: plan(max_s) 시간 넘음 사유 앞말(lying_j1이 이 말로 알아봄)


class LoTracker:
    """라이다 위치 보정 키프레임 관리(search_spin과 재생 시험이 같은 코드를 씀).
    make_job(지금 점, odom SE2, 시각) → 정합 일감(키프레임에서 충분히 움직였을 때만), solve(일감)는 다른 스레드에서,
    take(일감) → 기억한 점을 고칠 G(정합 실패면 None: 고치지 않음).
    실패하면 키프레임을 그대로 두고 다음 scan으로 다시(엉뚱한 scan 한 장이 다음 정합까지 망치지 않게),
    fail_reset번 잇달아 실패하면 다음 scan을 새 키프레임으로(그 구간은 odom 그대로).
    """

    def __init__(self, kf_th=LO_KF_TH, kf_d=LO_KF_D, fail_reset=3):
        self.kf_th, self.kf_d, self.fail_reset = kf_th, kf_d, fail_reset
        self.kf = None
        self.fails = 0
        self.n_reset = 0
        self.n_ok = self.n_bad = 0
        self.rot = 0.0
        self.dts = []

    def reset(self, pts, P, t):
        self.kf = dict(pts=pts, P=P, t=t)

    def due(self, P):
        if self.kf is None:
            return True
        dx, dy, dth = se2_xyth(se2_inv(self.kf['P']) @ P)
        return abs(dth) >= self.kf_th or math.hypot(dx, dy) >= self.kf_d

    def make_job(self, pts, P, t):
        if self.kf is None:
            self.reset(pts, P, t)
            return None
        if not self.due(P):
            return None
        return dict(A=self.kf['pts'], B=pts, D=se2_inv(self.kf['P']) @ P, Pk=self.kf['P'], Pn=P, tn=t)

    @staticmethod
    def solve(job):
        import time as _t
        t0 = _t.monotonic()
        try:
            T, rms, frac = icp2d(job['A'], job['B'], init=se2_xyth(job['D']))
            ok, why = icp_ok(T, rms, frac, job['D'])
        except Exception as e:   # noqa: BLE001
            T, rms, frac, ok, why = None, float('inf'), 0.0, False, f'정합 오류 {e!r}'
        job.update(T=T, rms=rms, frac=frac, ok=ok, why=why, dt=_t.monotonic() - t0)
        return job

    def take(self, job):
        G = None
        self.dts.append(job['dt'])
        if job['ok']:
            G = drift_G(job['Pk'], job['D'], job['T'])
            self.n_ok += 1
            self.rot += se2_xyth(G)[2]
            self.fails = 0
            self.reset(job['B'], job['Pn'], job['tn'])
            return G
        self.n_bad += 1
        self.fails += 1
        if self.kf is not None and job['Pk'] is not self.kf['P']:
            return None   # 그 사이 키프레임이 바뀜(재고정 등) → 이 결과는 버림
        if self.fails >= self.fail_reset:
            self.fails = 0
            self.n_reset += 1
            self.kf = None   # 다음 scan을 새 키프레임으로(실패한 scan은 안 씀)
        return None

    @staticmethod
    def log_row(job):
        r = [round(math.degrees(se2_xyth(job['D'])[2]), 2), None if job['T'] is None else round(math.degrees(se2_xyth(job['T'])[2]), 2),
             round(job['rms'], 4), round(job['frac'], 2), job['ok'], round(job['dt'], 2)]
        return r if job['ok'] else r + [job['why']]


def subsample(P, n=360):
    if len(P) <= n:
        return P
    return P[np.linspace(0, len(P) - 1, n).astype(int)]


# ---------------- 본 바닥 격자 ----------------
SEEN_CELL = 0.025
FLOOR_H = 0.015     # |바닥 평면 위 높이| ≤ 이것이면 빈 바닥
OBST_H = (0.03, 0.40)   # 이 높이 범위면 장애물(한 번이라도 → 막힘)
DEPTH_RANGE = (0.25, 1.2)
ROBOT_R = 0.25      # 운반 길 검사 원(차체 반폭 .155+.03, 앞 물품 끝 .245 덮음)
ROT_R = 0.29        # Lv3 Q1: 경유점 제자리 회전 원(차체 뒤 모서리 .257·앞 물품 끝 .245 + .03)
START_FREE_R = 0.20  # 12-10 밤 SEEN-START-01(사용자 "반폭보다 조금 더 넓게 20"): 운반 출발(집은 자리, deliver)에서만 이 반경 안 칸은 원 검사 면제(로봇이 지금 서 있음,
                     # 장애물 칸은 면제 안 함. 막혀서 우회 길을 다시 찾을 때(carry_blocked)는 그대로 .05 — 앞이 막힌 자리라 먼저 후진하는 기존 동작 유지.
                     # 출발 제자리 회전은 라이다 회전 궤적 검사 — 되짚기도 같은 자리에서 같은 검사로 돎). 전에는 .05라 run 194612에서
                     # 집은 자리 옆 .15~.29 m 미관측 칸에 출발 직후 칸들의 .29 원이 걸려 본 바닥 길이 없었음.
TURN_MIN = math.radians(25)   # carry_goto가 서서 도는 방향 차이
SELF_PAD_PX = 12    # 12-10 밤 SELF-MASK-01: 그리퍼 손가락 덩어리 둘레 버리는 띠(640 기준 px). run 194612 재생에서 8 px부터 지나간 칸 위 가짜 장애물 0,
                    # 여유로 12(본 바닥 칸 손실 .8 %).
FOOT = (-0.205, 0.077, -0.155, 0.155)   # waffle 차체 바닥 사각형(base_footprint)


def floor_heights(P):
    """odom 3D 점 N×3 → 그 장의 바닥 평면(z = ax+by+c, |z|<.04 점으로 두 번 다듬음) 위 높이. 바닥 점 < 200이면 None."""
    m = np.abs(P[:, 2]) < 0.04
    if m.sum() < 200:
        return None
    Q = P[m]
    coef = np.zeros(3)
    for _ in range(2):
        Am = np.c_[Q[:, 0], Q[:, 1], np.ones(len(Q))]
        coef, *_ = np.linalg.lstsq(Am, Q[:, 2], rcond=None)
        res = np.abs(Am @ coef - Q[:, 2])
        Q = Q[res < 0.01]
        if len(Q) < 200:
            return None
    return P[:, 2] - (coef[0] * P[:, 0] + coef[1] * P[:, 1] + coef[2])


def finger_mask(dep_mm, step=4, rng=DEPTH_RANGE, pad_px=SELF_PAD_PX):
    """12-10 밤 SELF-MASK-01: 손목 D435 화면의 그리퍼 손가락 자리(step 격자 bool, True = 버림).
    손가락 = 화면 아래 절반에서 '깊이 없음 또는 rng[0](.25 m) 안' 칸이 화면 맨 아래 줄과 이어진 덩어리. 그 둘레 pad_px 띠도 버림 —
    손가락 가장자리 깊이 잡음(손가락과 바닥 깊이가 섞인 점)이 바닥 위 .04~.14 m로 계산돼, 차체 앞 .22~.35 m에 장애물로 찍혔다.
    카메라와 그리퍼가 같은 손목에 붙어 있어, 팔 자세가 바뀌어도 손가락이 같은 화면 자리에 있으므로 제자리 회전 때 출발점 둘레에 가짜 장애물 고리가 생겼다(run 194612,
    그 뒤 차체가 그 위를 지나감). 덩어리를 장마다 찾으니 해상도·그리퍼 벌림이 바뀌어도 따라감."""
    d = np.asarray(dep_mm)[::step, ::step]
    near = (d == 0) | (d < rng[0] * 1000.0)
    H, W = near.shape
    near[: H // 2] = False
    m = np.zeros_like(near)
    m[H - 1] = near[H - 1]
    while True:   # 맨 아래 줄에서 이어진 칸으로 넓힘(8방향)
        g = m.copy()
        g[:-1] |= m[1:]; g[1:] |= m[:-1]; g[:, :-1] |= m[:, 1:]; g[:, 1:] |= m[:, :-1]
        g[:-1, :-1] |= m[1:, 1:]; g[:-1, 1:] |= m[1:, :-1]; g[1:, :-1] |= m[:-1, 1:]; g[1:, 1:] |= m[:-1, :-1]
        g &= near
        if (g == m).all():
            break
        m = g
    r = int(math.ceil(pad_px / step))
    if r > 0 and m.any():   # 둘레 띠(원판 팽창)
        out = m.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy > r * r:
                    continue
                ys0, ys1 = max(0, -dy), min(H, H - dy)
                xs0, xs1 = max(0, -dx), min(W, W - dx)
                out[ys0 + dy:ys1 + dy, xs0 + dx:xs1 + dx] |= m[ys0:ys1, xs0:xs1]
        m = out
    return m


def depth_to_odom(dep_mm, K, T_odom_cam, step=4, rng=DEPTH_RANGE, drop=None):
    """깊이(mm, H×W) → odom 3D 점(카메라 광학 프레임 → odom 4×4). drop = step 격자 bool(True 칸은 뺌)."""
    d = np.asarray(dep_mm)[::step, ::step].astype(float) / 1000.0
    H, W = d.shape
    vv, uu = np.mgrid[0:H, 0:W]
    uu = uu * step
    vv = vv * step
    ok = (d > rng[0]) & (d < rng[1])
    if drop is not None:
        ok &= ~drop
    z = d[ok]
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    x = (uu[ok] - cx) / fx * z
    y = (vv[ok] - cy) / fy * z
    Pc = np.stack([x, y, z, np.ones_like(z)], 1)
    Po = Pc @ np.asarray(T_odom_cam, float).T
    return Po[:, :3]


class SeenFloor:
    """칸 상태: 바닥으로 본 칸 F, 장애물 칸 O, 지나간 자리 칸 R. 칸 좌표는 map 프레임, map→odom = M(LO 보정 때 G로 갱신)."""

    def __init__(self, cell=SEEN_CELL):
        self.cell = cell
        self.F, self.O, self.R = set(), set(), set()
        self.M = np.eye(3)
        self.frames = 0

    def _to_map(self, xy):
        Mi = se2_inv(self.M)
        xy = np.atleast_2d(np.asarray(xy, float))
        return xy @ Mi[:2, :2].T + Mi[:2, 2]

    def to_odom(self, xy):
        xy = np.atleast_2d(np.asarray(xy, float))
        return xy @ self.M[:2, :2].T + self.M[:2, 2]

    def _cells(self, xy_map):
        return set(map(tuple, np.floor(np.asarray(xy_map) / self.cell).astype(int).tolist()))

    def drift(self, G):
        self.M = G @ self.M

    def add_points(self, P_odom, h):
        """odom 3D 점과 바닥 위 높이 → 칸 표시."""
        if h is None:
            return 0
        xy = self._to_map(P_odom[:, :2])
        f = np.abs(h) <= FLOOR_H
        o = (h >= OBST_H[0]) & (h <= OBST_H[1])
        self.F |= self._cells(xy[f])
        self.O |= self._cells(xy[o])
        self.frames += 1
        return int(f.sum())

    def add_depth(self, dep_mm, K, T_odom_cam, step=4):
        drop = finger_mask(dep_mm, step)          # SELF-MASK-01: 그리퍼 손가락·가장자리 띠 뺌
        self.self_masked = getattr(self, 'self_masked', 0) + int(drop.sum())
        P = depth_to_odom(dep_mm, K, T_odom_cam, step, drop=drop)
        if len(P) < 200:
            return 0
        return self.add_points(P, floor_heights(P))

    def _disc_cells(self, c_map, r):
        n = int(math.ceil(r / self.cell)) + 1
        ix, iy = math.floor(c_map[0] / self.cell), math.floor(c_map[1] / self.cell)
        out = []
        for dx in range(-n, n + 1):
            for dy in range(-n, n + 1):
                cx, cy = (ix + dx + 0.5) * self.cell, (iy + dy + 0.5) * self.cell
                if math.hypot(cx - c_map[0], cy - c_map[1]) <= r:
                    out.append((ix + dx, iy + dy))
        return out

    def mark_robot(self, xy_odom, r=0.15):
        """로봇이 있었던 자리(차체 반폭 원) → 지나간 칸."""
        c = self._to_map([xy_odom])[0]
        self.R.update(self._disc_cells(c, r))

    def mark_rect(self, x, y, th, foot=FOOT):
        """차체 바닥 사각형(odom pose) 안 칸(칸 중심이 사각형 안) → 지나간 칸.
        12-10 밤 SEEN-START-01: 그 칸의 그전 장애물 표시는 지움(차체가 지금 그 칸 위에 있으니 그 시각 장애물 없음). 지나간 뒤 카메라·라이다가
        새로 본 장애물은 그 뒤 표시라 남음(나중 관측이 이김). run 194612: 지나간 띠 안 카메라 장애물 표시 12칸이 집은 자리 길을 막았음."""
        x0, x1, y0, y1 = foot
        corners = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
        c, s_ = math.cos(th), math.sin(th)
        Wc = corners @ np.array([[c, s_], [-s_, c]]) + np.array([x, y])
        Mc = self._to_map(Wc)
        lo = np.floor(Mc.min(0) / self.cell).astype(int)
        hi = np.floor(Mc.max(0) / self.cell).astype(int)
        Mi = se2_inv(self.M)
        Tb = se2_inv(se2(x, y, th))   # odom → base
        for ix in range(lo[0], hi[0] + 1):
            for iy in range(lo[1], hi[1] + 1):
                cm = np.array([(ix + 0.5) * self.cell, (iy + 0.5) * self.cell, 1.0])
                bo = Tb @ (self.M @ cm)
                if x0 <= bo[0] <= x1 and y0 <= bo[1] <= y1:
                    self.R.add((ix, iy))
                    self.O.discard((ix, iy))
        del Mi

    def clear_disc(self, xy_odom, r_clear, r_free):
        """집어 든 물품 자리(Lv3 Q2 예외): r_clear 안 장애물 표시를 지우고, r_free(물품 반폭+칸 반대각) 안은 빈 바닥(물품이 서 있던 바닥).
        그 사이 고리는 바닥으로 본 적이 없으면 미관측으로 남음."""
        c = self._to_map([xy_odom])[0]
        for k in self._disc_cells(c, r_clear):
            self.O.discard(k)
        self.R.update(self._disc_cells(c, r_free))

    def mark_obstacles(self, xy_odom):
        """12-10 운반 우회: 길을 막은 라이다 점(odom xy)을 장애물 칸으로(카메라로 본 바닥 뒤 새로 놓인 것 — 라이다만 봄). → 새로 막은 칸 수."""
        xy = np.asarray(xy_odom, float).reshape(-1, 2)
        if not len(xy):
            return 0
        ks = self._cells(self._to_map(xy))
        n = len(ks - self.O)
        self.O |= ks
        return n

    def path_free(self, a, b, step=None):
        """두 odom 점 사이 선분의 칸이 모두 빈 칸(free)인가(든 채 짧은 후진 확인용)."""
        step = step or self.cell / 2
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        pts = [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]
        return all(self.free(k) for k in self._cells(self._to_map(pts)))

    def free(self, k):
        return k not in self.O and (k in self.F or k in self.R)

    def disc_free(self, k, r=ROBOT_R):
        c = ((k[0] + 0.5) * self.cell, (k[1] + 0.5) * self.cell)
        return all(self.free(q) for q in self._disc_cells(c, r))

    def plan(self, start_odom, goal_odom, r=ROBOT_R, start_free_r=0.05, max_cells=60000, goal_heading=None, rot_r=ROT_R, goal_free_r=0.0, max_s=None):
        """반경 r 원이 모두 빈 칸인 칸으로만 A*(8방향). 출발 자리 start_free_r 안 칸은 원 검사 면제(로봇이 지금 있음, 회전은 라이다 검사).
        Lv3 Q1: 경유점·도착에서 방향이 TURN_MIN 넘게 바뀌면(서서 돎) 그 자리 rot_r 원 전체가 빈 칸이어야 함. 아니면 길 없음.
        → (odom 경유점 리스트[출발 제외, 도착 포함], 길이) 또는 (None, 사유).
        goal_free_r(12-10 밤 BIN-RESET-01): 도착이 이 실행의 출발 자리일 때만 — 도착 둘레 이 반경 안 칸도 출발처럼 원 검사 면제(장애물 칸은 못 지남).
        max_s(12-11 ASTAR-LIMIT-01): 주면 탐색이 이 시간(s)을 넘을 때 (None, '길찾기 시간 … 넘음') — 길 없음과 같이 다룸. 기본 None = 지금과 같음."""
        t_lim = None if max_s is None else time.monotonic() + max_s
        s = self._to_map([start_odom])[0]
        g = self._to_map([goal_odom])[0]
        ks = (math.floor(s[0] / self.cell), math.floor(s[1] / self.cell))
        kg = (math.floor(g[0] / self.cell), math.floor(g[1] / self.cell))
        cache = {}

        def ok(k):
            if math.hypot((k[0] + 0.5) * self.cell - s[0], (k[1] + 0.5) * self.cell - s[1]) <= start_free_r:
                return k not in self.O     # 12-10 밤 SEEN-START-01: 면제 칸이라도 장애물 칸은 못 지남(원 검사만 면제)
            if goal_free_r > 0 and math.hypot((k[0] + 0.5) * self.cell - g[0], (k[1] + 0.5) * self.cell - g[1]) <= goal_free_r:
                return k not in self.O     # BIN-RESET-01: 출발 자리로 돌아올 때(로봇이 처음 서 있던 곳)
            if k not in cache:
                cache[k] = self.disc_free(k, r)
            return cache[k]

        if not ok(kg):
            return None, '도착(정렬점) 둘레가 본 빈 바닥이 아님'
        h = lambda k: math.hypot(k[0] - kg[0], k[1] - kg[1])  # noqa: E731
        openq = [(h(ks), 0.0, ks)]
        came, gs = {ks: None}, {ks: 0.0}
        nb = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
        n = 0
        while openq:
            _, gc, k = heapq.heappop(openq)
            if k == kg:
                break
            if gc > gs.get(k, 1e18) + 1e-9:
                continue
            n += 1
            if n > max_cells:
                return None, f'탐색 칸 {max_cells} 넘음'
            if t_lim is not None and not (n & 63) and time.monotonic() > t_lim:
                return None, f'{PLAN_TIMEOUT_TAG} {max_s:.1f} s 넘음(탐색 칸 {n})'
            for dx, dy, w in nb:
                q = (k[0] + dx, k[1] + dy)
                ng = gc + w
                if ng < gs.get(q, 1e18) and ok(q):
                    gs[q] = ng
                    came[q] = k
                    heapq.heappush(openq, (ng + h(q), ng, q))
        if kg not in came:
            return None, '본 빈 바닥 안에 길 없음'
        path = []
        k = kg
        while k is not None:
            path.append(k)
            k = came[k]
        path.reverse()
        simp = self._simplify(path, ok)
        pts = [((k[0] + 0.5) * self.cell, (k[1] + 0.5) * self.cell) for k in simp[1:]]
        pts[-1] = (float(g[0]), float(g[1]))
        od = [tuple(map(float, p)) for p in self.to_odom(pts)]
        chain = [tuple(start_odom)] + od
        for i in range(1, len(chain)):
            h_in = math.atan2(chain[i][1] - chain[i - 1][1], chain[i][0] - chain[i - 1][0])
            if i < len(chain) - 1:
                h_out = math.atan2(chain[i + 1][1] - chain[i][1], chain[i + 1][0] - chain[i][0])
            elif goal_heading is not None:
                h_out = goal_heading
            else:
                continue
            if abs(math.remainder(h_out - h_in, 2 * math.pi)) > TURN_MIN:
                c = self._to_map([chain[i]])[0]
                if not all(self.free(q) for q in self._disc_cells(c, rot_r)):
                    return None, f'{"도착" if i == len(chain) - 1 else f"경유점 {i}"}에서 서서 돌 원(반경 {rot_r})이 본 빈 바닥이 아님(Q1)'
        return od, path_length(chain)

    def _line_ok(self, a, b, ok):
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2 + 1
        for t in np.linspace(0, 1, int(n) + 1):
            k = (int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t)))
            if not ok(k):
                return False
        return True

    def _simplify(self, path, ok):
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self._line_ok(path[i], path[j], ok):
                j -= 1
            out.append(path[j])
            i = j
        return out

    def image(self, extra=(), px=4):
        """기록용 RGB 배열(못 봄 회색·바닥 흰색·지나간 자리 하늘색·장애물 검정, extra=[(odom 점들, (r,g,b))…])."""
        ks = self.F | self.O | self.R
        if not ks:
            return None
        xs = [k[0] for k in ks]
        ys = [k[1] for k in ks]
        x0, x1, y0, y1 = min(xs) - 4, max(xs) + 4, min(ys) - 4, max(ys) + 4
        img = np.full((y1 - y0 + 1, x1 - x0 + 1, 3), 128, np.uint8)
        for k in self.F:
            img[y1 - k[1], k[0] - x0] = (255, 255, 255)
        for k in self.R:
            img[y1 - k[1], k[0] - x0] = (150, 200, 255)
        for k in self.O:
            img[y1 - k[1], k[0] - x0] = (0, 0, 0)
        for pts, col in extra:
            for p in self._to_map(pts):
                kx, ky = math.floor(p[0] / self.cell), math.floor(p[1] / self.cell)
                if x0 <= kx <= x1 and y0 <= ky <= y1:
                    img[y1 - ky, kx - x0] = col
        return np.repeat(np.repeat(img, px, 0), px, 1)


def path_length(pts):
    return sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))


def bin_box_count(P_odom, center, n, half_depth=0.098, half_w=0.13, pad=0.03):
    """Lv3 Q4: 기준 scan(odom 점)에서 수거함 외곽(중심·n, 깊이 반 .098·폭 반 .13)+pad 안 점 수."""
    P = np.asarray(P_odom, float)
    n = np.asarray(n, float) / (np.linalg.norm(n) or 1.0)
    v = P - np.asarray(center, float)
    s = v @ n
    t = v @ np.array([-n[1], n[0]])
    return int(((np.abs(s) <= half_depth + pad) & (np.abs(t) <= half_w + pad)).sum())


def se2_apply_pts(T, P):
    P = np.asarray(P, float)
    return P @ T[:2, :2].T + T[:2, 2]


# ---------------- 12-10 밤 BIN-NEAR-FIT-01: 정렬점에서 수거함 ㄷ자를 라이다로 직접 맞춤 ----------------
# 배경(run 20261210T190913): 수거함을 1.59 m에서 찾았을 때 라이다 빔이 수거함에 안 맞아 기준 scan 수거함 점 0개 → 운반 안 함(13).
# 정렬점(앞 끝 + .30~.45 m)에서는 수거함 안쪽 뒷벽·양옆 벽이 가까이(.3~.7 m) 라이다에 보인다(1.0~1.4 m에서도 10~18점).
NEAR_TOL = 0.015      # 모형 벽(선분)까지 이 거리 안이면 수거함 점
NEAR_ROI = 0.12       # 모형 바깥 이만큼 + 찾는 창까지 점만 봄
NEAR_MIN_BACK = 4     # 뒷벽 점 하한
NEAR_MIN_SIDE = 2     # 옆벽 점 하한(양쪽 각각 — 옆 위치를 정하려면 두 옆벽이 다 보여야 함)
NEAR_MIN_ALL = 8      # 전체 하한(기준 scan 하한 BIN_REF_MIN과 같은 값)
NEAR_AMBIG = 2        # 최고 점수와 옆·앞뒤로 .04 넘게 떨어진 자리 점수 차이가 이 이하면 모호 → 거부
# 12-10 밤 BIN-WALL-FIT-01(사용자 "벽에 거의 붙어있거나 아예붙어있어"): 3실행(194612·202249·211025) 모두 긴 방 벽을 수거함 뒷벽으로 잡아
# (뒷벽 점 36~41) 창 경계까지 밀려 실패. 방 벽은 어디로 옮겨도 뒷벽 점이 많아 옆 위치를 못 정함 →
NEAR_BACK_CAP = 8     # 점수에서 뒷벽 점은 이만큼까지만 셈(옆 위치는 옆벽이 정함)
NEAR_BACK_OVER = 0.1  # 상한 넘는 뒷벽 점은 하나당 이만큼만(방향은 뒷벽 직선이 정하게 — 211025 상한만 두면 방향이 −11.5°로 흔들림)
NEAR_RAY_PEN = 2.0    # 라이다 빔이 모형 벽을 지나 뒤에 닿은 점(빔 관통) 하나당 벌점 — 진짜 수거함이면 그 빔은 벽에 막혔어야 함
NEAR_RAY_MARGIN = 0.03   # 빔 끝 이만큼 앞까지만 관통으로 셈(벽 위 점·벽 바로 뒤 방 벽 틈 .03 안은 관통 아님)
NEAR_RAY_END = 0.01   # 벽 선분 양끝 이만큼은 관통 검사에서 뺌(벽 끝을 스치는 빔)
NEAR_RAY_ON = 0.03    # 모형 벽에서 이 거리 안 점은 관통으로 안 셈(벽 두께 .003·잡음 — 211025 오른벽 점이 비스듬한 빔이라 .014 밖에서 관통으로 잡힘)
NEAR_IN_PEN = 1.0     # 수거함 안쪽(벽에서 .03 넘게 안) 점 하나당 벌점 — 빈 수거함 안은 라이다 면에 비어 있음(211025: 진짜 뒷벽 점을 옆벽으로 쓰는
                      # 다른 자리가 같은 점수로 '모호'). 안에 든 키 큰 물품은 벌점이 되어 거부 쪽(내려놓고 끝)으로만 감
NEAR_ONE_SIDE = 3     # 한쪽 옆벽만 보일 때(정렬점이 수거함 가운데서 조금 비켜 서면 먼 쪽 옆벽 안쪽 면은 빔과 거의 나란해 안 보임)
                      # 그 옆벽 점이 이만큼 이상 + 빔 관통 0이면 옆 위치를 정한 것으로 봄(폭 .246 알려짐)


def _near_dist(q, hd, hw):
    """수거함 좌표(s=입구 쪽 +, t=왼쪽 +) 점 q(…×2)에서 뒷벽·왼벽·오른벽 선분까지 거리 → (…×3)."""
    s, t = q[..., 0], q[..., 1]
    back = np.hypot(s + hd, np.maximum(np.abs(t) - hw, 0.0))
    side_out = np.maximum(np.abs(s) - hd, 0.0)
    left = np.hypot(t - hw, side_out)
    right = np.hypot(t + hw, side_out)
    return np.stack([back, left, right], -1)


def _ray_hits(q, o, hd, hw, margin=NEAR_RAY_MARGIN, end=NEAR_RAY_END):
    """수거함 좌표 점 q(G×N×2)와 그 빔 원점 o(G×N×2 또는 브로드캐스트)에서, 빔(o→q)이 끝 margin 앞에서 모형 벽(뒷벽 s=−hd, 옆벽 t=±hw,
    양끝 end 뺌)을 지나가면 True(G×N). 모형 좌표는 축 정렬이라 선분마다 한 식."""
    d = q - o
    L = np.hypot(d[..., 0], d[..., 1])
    lim = 1.0 - margin / np.maximum(L, 1e-9)
    hit = np.zeros(q.shape[:-1], bool)
    with np.errstate(divide='ignore', invalid='ignore'):
        u = (-hd - o[..., 0]) / d[..., 0]                       # 뒷벽 s = −hd
        t = o[..., 1] + u * d[..., 1]
        hit |= (u > 0) & (u < lim) & (np.abs(t) <= hw - end)
        for sgn in (1.0, -1.0):                                  # 옆벽 t = ±hw
            u = (sgn * hw - o[..., 1]) / d[..., 1]
            s_ = o[..., 0] + u * d[..., 0]
            hit |= (u > 0) & (u < lim) & (s_ >= -hd + end) & (s_ <= hd - end)
    return hit


def _inside(q, hd, hw, on=NEAR_RAY_ON):
    """수거함 좌표 점이 모형 안쪽(뒷벽·옆벽에서 on 넘게 안, 앞 끝 s=hd 안)인가."""
    return (q[..., 0] > -hd + on) & (q[..., 0] < hd) & (np.abs(q[..., 1]) < hw - on)


def bin_fit_near(P_odom, center, n, half_depth=0.098, half_w=0.12, max_d=0.20, max_th=math.radians(10), tol=NEAR_TOL,
                 origin=None, back_cap=None, ray_pen=0.0, one_side=None):
    """정렬점 scan 점(odom)에 수거함 모형(안쪽 뒷벽 s=−hd, 옆벽 t=±hw, 앞 턱은 라이다 면 아래라 없음)을 맞춤.
    찾는 창: 중심 이동 ≤ max_d, 회전 ≤ max_th(Lv3 Q4 재고정 한계와 같음). 거친 격자(.02 m·2°) → 고운 격자(.005 m·.5°).
    → dict(ok, why, center, n, shift, rot_deg, n_in, n_back, n_left, n_right, rms, second). 수거함 자리만 알려 줌(odom·지도는 안 고침).
    12-10 밤 BIN-WALL-FIT-01(벽에 붙은 수거함): origin(라이다 원점 odom, (2,) 또는 점마다 (N,2))을 주면 빔 관통 수(n_viol)를 셈.
    back_cap = 점수에서 뒷벽 점 상한, ray_pen = 빔 관통 하나당 벌점, one_side = 한쪽 옆벽 점만으로 받는 하한(빔 관통 0일 때).
    기본값(None·0)이면 예전과 같음."""
    c = np.asarray(center, float)
    nv = np.asarray(n, float); nv = nv / (np.linalg.norm(nv) or 1.0)
    pv = np.array([-nv[1], nv[0]])
    P = np.asarray(P_odom, float).reshape(-1, 2)
    v = P - c
    st = np.stack([v @ nv, v @ pv], 1)
    lim = max_d + NEAR_ROI
    keep = (np.abs(st[:, 0]) <= half_depth + lim) & (np.abs(st[:, 1]) <= half_w + lim)
    st = st[keep]
    so = None
    if origin is not None:
        O = np.broadcast_to(np.asarray(origin, float).reshape(-1, 2), P.shape)[keep] - c
        so = np.stack([O @ nv, O @ pv], 1)
    out = dict(ok=False, why='', center=(float(c[0]), float(c[1])), n=(float(nv[0]), float(nv[1])), shift=0.0, rot_deg=0.0,
               n_in=0, n_back=0, n_left=0, n_right=0, rms=None, second=None, n_roi=int(len(st)), n_viol=None)
    if len(st) < NEAR_MIN_ALL:
        out['why'] = f'수거함 근처 점 {len(st)}개 < {NEAR_MIN_ALL}'
        return out

    def scores(ths, avals, bvals):
        A, Bv = np.meshgrid(avals, bvals, indexing='ij')
        off = np.stack([A.ravel(), Bv.ravel()], 1)
        best = []
        for th in ths:
            cth, sth = math.cos(th), math.sin(th)
            Rm = np.array([[cth, sth], [-sth, cth]])          # R(−θ)
            q = (st @ Rm.T)[None, :, :] - (off @ Rm.T)[:, None, :]
            D3 = _near_dist(q, half_depth, half_w)
            d = D3.min(-1)
            inl = d <= tol
            if back_cap is None:
                sc = inl.sum(1) + (1.0 - np.where(inl, d / tol, 1.0)).sum(1) * 1e-3   # 점 수, 같으면 더 가까운 쪽
            else:
                w_ = D3.argmin(-1)
                nb_ = (inl & (w_ == 0)).sum(1)
                sc = (np.minimum(nb_, back_cap) + NEAR_BACK_OVER * np.maximum(nb_ - back_cap, 0) + (inl & (w_ > 0)).sum(1)
                      + (1.0 - np.where(inl, d / tol, 1.0)).sum(1) * 1e-3)
            if so is not None and ray_pen:
                qo = (so @ Rm.T)[None, :, :] - (off @ Rm.T)[:, None, :]
                sc = sc - ray_pen * (_ray_hits(q, qo, half_depth, half_w) & (d > NEAR_RAY_ON)).sum(1)
                sc = sc - NEAR_IN_PEN * _inside(q, half_depth, half_w).sum(1)
            best.append(sc.reshape(A.shape))
        return np.stack(best)                                 # θ × a × b

    mdeg = 2.0 * math.floor(math.degrees(max_th) / 2.0 + 1e-9)   # 12-10 밤: 회전 격자를 창(max_th)에 맞춤(예전엔 ±10° 고정 — 기본 창과 같아 결과 같음)
    th0 = np.radians(np.arange(-mdeg, mdeg + 0.01, 2.0))
    g0 = np.arange(-max_d, max_d + 1e-9, 0.02)
    S0 = scores(th0, g0, g0)
    k = np.unravel_index(int(np.argmax(S0)), S0.shape)
    best0 = S0[k]
    A, Bv = np.meshgrid(g0, g0, indexing='ij')
    far = (np.abs(A - g0[k[1]]) > 0.04) | (np.abs(Bv - g0[k[2]]) > 0.04)
    second = float(np.floor(S0[:, far].max())) if far.any() else 0.0
    th1 = th0[k[0]] + np.radians(np.arange(-2, 2.01, 0.5))
    a1 = g0[k[1]] + np.arange(-0.02, 0.0201, 0.005)
    b1 = g0[k[2]] + np.arange(-0.02, 0.0201, 0.005)
    S1 = scores(th1, a1, b1)
    k1 = np.unravel_index(int(np.argmax(S1)), S1.shape)
    th, a_, b_ = float(th1[k1[0]]), float(a1[k1[1]]), float(b1[k1[2]])

    def model_q(x):
        c_, s_ = math.cos(x[2]), math.sin(x[2])
        R_ = np.array([[c_, s_], [-s_, c_]])
        return st @ R_.T - R_ @ np.array([x[0], x[1]])

    # 다듬기: 격자 최고 자리의 수거함 점을 맡은 벽에 붙인 채 점-선 최소제곱(가우스-뉴턴 5번, 수치 미분). 격자는 점 수로만 골라 각이 .5°~2° 거침.
    x = np.array([a_, b_, th])
    xg = x.copy()
    for _ in range(8):
        q = model_q(x)
        D = _near_dist(q, half_depth, half_w)
        w = D.argmin(-1)
        m = D.min(-1) <= tol * 1.5
        if m.sum() < NEAR_MIN_ALL:
            break

        def resid(xx, w=w, m=m):
            qq = model_q(xx)[m]
            ww = w[m]
            return np.where(ww == 0, qq[:, 0] + half_depth, np.where(ww == 1, qq[:, 1] - half_w, qq[:, 1] + half_w))
        r0 = resid(x)
        J = np.stack([(resid(x + e) - r0) / 1e-5 for e in np.eye(3) * 1e-5], 1)
        dx = np.linalg.lstsq(J, -r0, rcond=None)[0]
        # 격자 근처를 못 벗어나게. 12-10 밤 BIN-WALL-FIT-01: 한 걸음 한계(±.02·±2°) 대신 격자 자리에서 누적 한계(±.03·±7°).
        # 뒷벽 점 상한을 쓰면 점 수가 ±6° 회전에 평평해(tol .015 안) 격자 각이 5° 넘게 틀릴 수 있고, 예전 한 걸음 ±2° 한계면 다듬기를 바로 그만둠
        xn = x + dx
        if abs(xn[0] - xg[0]) > 0.03 or abs(xn[1] - xg[1]) > 0.03 or abs(xn[2] - xg[2]) > math.radians(7):
            break
        x = xn
        if np.abs(dx[:2]).max() < 1e-4 and abs(dx[2]) < 1e-4:
            break
    a_, b_, th = float(x[0]), float(x[1]), float(x[2])
    cth, sth = math.cos(th), math.sin(th)
    q = model_q(x)
    D = _near_dist(q, half_depth, half_w)
    dmin, which = D.min(-1), D.argmin(-1)
    inl = dmin <= tol
    nb, nl, nr = (int((inl & (which == j)).sum()) for j in range(3))
    nviol = None
    if so is not None:
        R_ = np.array([[cth, sth], [-sth, cth]])
        qo = so @ R_.T - R_ @ np.array([a_, b_])
        nviol = int((_ray_hits(q, qo, half_depth, half_w) & (dmin > NEAR_RAY_ON)).sum())
        out['n_inside'] = int(_inside(q, half_depth, half_w).sum())
    shift = math.hypot(a_, b_)
    newc = c + a_ * nv + b_ * pv
    newn = cth * nv + sth * pv
    out.update(center=(float(newc[0]), float(newc[1])), n=(float(newn[0]), float(newn[1])), shift=round(shift, 4),
               rot_deg=round(math.degrees(th), 2), n_in=int(inl.sum()), n_back=nb, n_left=nl, n_right=nr,
               rms=round(float(np.sqrt(np.mean(dmin[inl] ** 2))), 4) if inl.any() else None, second=second,
               a=round(a_, 4), b=round(b_, 4), n_viol=nviol)
    why = []
    if inl.sum() < NEAR_MIN_ALL:
        why.append(f'수거함 점 {int(inl.sum())}개 < {NEAR_MIN_ALL}')
    if nb < NEAR_MIN_BACK:
        why.append(f'뒷벽 점 {nb}개 < {NEAR_MIN_BACK}')
    one = one_side is not None and nviol == 0 and max(nl, nr) >= one_side
    if (nl < NEAR_MIN_SIDE or nr < NEAR_MIN_SIDE) and not one:
        why.append(f'옆벽 점 왼 {nl}·오른 {nr}개(각 {NEAR_MIN_SIDE} 필요' + (f', 한쪽만이면 {one_side} + 빔 관통 0' if one_side is not None else '')
                   + ', 옆 위치를 못 정함)')
    if nviol:
        why.append(f'빔 관통 {nviol}개(라이다 빔이 맞춘 수거함 벽을 지나 뒤에 닿음 — 그 자리에 벽 없음)')
    if shift > max_d - 0.01 or abs(th) > max_th - math.radians(0.5):
        why.append(f'창 경계(중심 {shift * 100:.1f} cm·{math.degrees(th):+.1f}°) — 실제 어긋남이 창보다 클 수 있음')
    if second >= math.floor(best0) - NEAR_AMBIG:
        why.append(f'모호(다른 자리 점수 {second:.0f} ≥ 최고 {math.floor(best0):.0f} − {NEAR_AMBIG})')
    out['ok'] = not why
    out['why'] = '; '.join(why) if why else (f'수거함 점 {int(inl.sum())}개(뒷벽 {nb}·왼 {nl}·오른 {nr}'
                                               + (f', 빔 관통 {nviol}' if nviol is not None else '') + (', 한쪽 옆벽' if one and min(nl, nr) < NEAR_MIN_SIDE else '')
                                               + f'), rms {out["rms"]}, 중심 {shift * 100:.1f} cm·{math.degrees(th):+.1f}°')
    return out


def plan_carry(seen, start, goal, goal_heading=None, start_free_r=0.05):
    """운반 길: 먼저 회전 원(ROT_R)이 빈 칸인 칸으로만(모든 꺾임에서 서서 돌아도 됨), 없으면 ROBOT_R 칸 + Q1 꺾임 검사.
    → (경유점, 길이, 쓴 반경) 또는 (None, 사유, None)."""
    od, x = seen.plan(start, goal, r=ROT_R, goal_heading=goal_heading, start_free_r=start_free_r)
    if od is not None:
        return od, x, ROT_R
    od2, x2 = seen.plan(start, goal, r=ROBOT_R, goal_heading=goal_heading, start_free_r=start_free_r)
    if od2 is not None:
        return od2, x2, ROBOT_R
    return None, f'{x} / {x2}', None


# ---------------- 12-10 16시: 정합을 다른 프로세스에서 ----------------
# 실물 run 155735: 정합을 search_spin 안의 스레드로 돌리니(최대 .92 s) GIL 때문에 주 루프가 굶음 —
# joint_states 1.05 s·scan 1.01 s 끊김, 다시 재기 10장 중 7장만 처리. → nice 10 자식 프로세스(이 파일 --worker)가 정합만 함.
# 주고받기: stdin/stdout pickle (tag, kind, payload) → (tag, 결과, 오류 문자열 또는 None). 자식은 ROS를 import하지 않음.

LO_RESULT_KEYS = ('T', 'rms', 'frac', 'ok', 'why', 'dt')


def solve_result(job):
    """LoTracker.solve의 결과 칸만(키프레임 일감 원본은 부르는 쪽이 갖고 있다가 update — take()의 키프레임 같음 검사 유지)."""
    j = LoTracker.solve(dict(job))
    return {k: j[k] for k in LO_RESULT_KEYS}


def _worker_main():
    try:
        os.nice(10)
    except OSError:
        pass
    inp, out = sys.stdin.buffer, sys.stdout.buffer
    while True:
        try:
            tag, kind, payload = pickle.load(inp)
        except EOFError:
            return
        try:
            if kind == 'lo':
                res = solve_result(payload)
            elif kind == 'icp':
                A, B, init = payload
                res = icp2d(A, B, init=init)
            else:
                raise ValueError(f'모르는 일감 {kind!r}')
            pickle.dump((tag, res, None), out, protocol=4)
        except Exception as e:   # noqa: BLE001
            pickle.dump((tag, None, repr(e)), out, protocol=4)
        out.flush()


class Solver:
    """정합 자식 프로세스. submit(tag, kind, payload)는 바로 돌아오고, 결과는 읽기 스레드가 on_result(tag, 결과, 오류)로 넘김
    (파이프 읽기는 GIL을 놓음). 자식이 죽으면 on_result(None, None, 사유) 한 번."""

    def __init__(self, on_result, python=sys.executable):
        self.on_result = on_result
        self.dead = None
        self.p = subprocess.Popen([python, os.path.abspath(__file__), '--worker'], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  close_fds=True)
        self.lock = threading.Lock()
        threading.Thread(target=self._read, daemon=True).start()

    def submit(self, tag, kind, payload):
        if self.dead:
            return False
        try:
            with self.lock:
                pickle.dump((tag, kind, payload), self.p.stdin, protocol=4)
                self.p.stdin.flush()
            return True
        except (BrokenPipeError, OSError, ValueError) as e:
            self._die(f'보내기 실패 {e!r}')
            return False

    def _die(self, why):
        if self.dead is None:
            self.dead = why
            self.on_result(None, None, why)

    def _read(self):
        while True:
            try:
                tag, res, err = pickle.load(self.p.stdout)
            except Exception as e:   # noqa: BLE001  EOF(자식 끝남) 포함
                self._die(f'정합 프로세스 끝남({e!r}, 종료 코드 {self.p.poll()})')
                return
            self.on_result(tag, res, err)

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=2)
        except Exception:   # noqa: BLE001
            try:
                self.p.kill()
            except Exception:   # noqa: BLE001
                pass



# ---------------- 12-10 16시: 처음 보는 가까운 물체(자동 교사 안전 장치, 사용자 요청) ----------------
GUARD_CELL = 0.05


class GuardMap:
    """라이다로 '원래 있던 것'을 odom 5 cm 칸으로 배우고, 라이다 r m 안에 배운 칸(이웃 1칸 포함, ±7.5 cm)에 없는 점 = 처음 보는 가까운 점.
    배우기: 시작 learn_s 초(정지 상태)는 보인 점 모두. 그 뒤로는 라이다에서 r보다 먼 점 중 같은 칸에 dwell 초 넘게(3번 이상) 보인 칸만
    (벽·수거함·물품처럼 그대로 있는 것. 걸어오는 사람은 칸을 계속 바꾸므로 안 배워짐 → 가까이 오면 잡힘).
    멀리서 오래 본 것은 다가가도 '원래 있던 것'. 처음부터 가까이 서 있던 사람은 있던 것으로 봄(그건 Pi 앞 .30 정지·회전 검사가 맡음).
    LO가 odom 어긋남 G를 고치면 drift(G)로 칸도 옮김.
    12-10 사용자(자동 교사 처음 5회차 = 지형 배우기): learn_near=True면 가까운 칸도 dwell 규칙으로 배움(멈춰 기다리는 동안 포함 —
    책상 다리·벽은 ~2 s 뒤 '원래 있던 것'이 되어 계속 감). export()/load_cells()로 회차 사이에 칸을 넘김."""

    def __init__(self, r=0.45, learn_s=1.0, dwell=2.0, cell=GUARD_CELL, learn_near=False):
        self.r, self.learn_s, self.dwell, self.cell = r, learn_s, dwell, cell
        self.learn_near = learn_near
        self.K = set()      # 원래 있던 칸
        self.seen = {}      # 칸 → [처음 본 시각, 마지막 본 시각, 본 횟수](먼 점만)
        self.t0 = None

    def _keys(self, W):
        return np.floor(np.asarray(W, float) / self.cell).astype(np.int64)

    def known(self, a, b):
        K = self.K
        return any((a + i, b + j) in K for i in (-1, 0, 1) for j in (-1, 0, 1))

    def update(self, pts_base, P_odom, lidar_xy, t, learn=True):
        """pts_base: base 평면 점(N×2), P_odom: 그 scan의 odom SE2, lidar_xy: base에서 라이다 위치. → 라이다 r 안 처음 보는 점 수."""
        pts_base = np.asarray(pts_base, float).reshape(-1, 2)
        if self.t0 is None:
            self.t0 = t
        if not len(pts_base):
            return 0
        d = np.hypot(pts_base[:, 0] - lidar_xy[0], pts_base[:, 1] - lidar_xy[1])
        k = self._keys(se2_apply_pts(P_odom, pts_base))
        start = t - self.t0 <= self.learn_s
        near = d <= self.r
        n_new = 0 if start else sum(1 for a, b in k[near].tolist() if not self.known(a, b))
        if learn:
            if start:
                self.K.update(map(tuple, k.tolist()))
            else:
                for key in set(map(tuple, (k if self.learn_near else k[~near]).tolist())):
                    e = self.seen.get(key)
                    if e is None:
                        self.seen[key] = [t, t, 1]
                        continue
                    e[1] = t
                    e[2] += 1
                    if e[1] - e[0] >= self.dwell and e[2] >= 3:
                        self.K.add(key)
        return n_new

    def export(self, pose):
        """회차 사이에 넘길 칸(odom 칸 번호)과 저장 때 odom 자세(x, y, yaw)."""
        return dict(cell=self.cell, r=self.r, pose=[float(v) for v in pose], K=sorted([int(a), int(b)] for a, b in self.K))

    def load_cells(self, d, pose, tol_xy=0.05, tol_yaw_deg=3.0):
        """저장 칸 넣기. 저장 때 자세와 지금 odom 자세가 tol 넘게 다르면(로봇이 밀림·odom 새로 시작) 안 넣음 → (넣었나, 사유)."""
        if abs(float(d.get('cell', -1)) - self.cell) > 1e-9:
            return False, f'칸 크기 {d.get("cell")} ≠ {self.cell}'
        p0 = d.get('pose') or [9e9, 9e9, 0.0]
        dxy = math.hypot(pose[0] - p0[0], pose[1] - p0[1])
        dyaw = abs(math.degrees(math.remainder(pose[2] - p0[2], 2 * math.pi)))
        if dxy > tol_xy or dyaw > tol_yaw_deg:
            return False, f'저장 때 자세와 {dxy:.3f} m·{dyaw:.1f}° 다름(> {tol_xy} m·{tol_yaw_deg}°)'
        self.K.update((int(a), int(b)) for a, b in d.get('K', []))
        return True, f'칸 {len(d.get("K", []))}개(자세 차이 {dxy:.3f} m·{dyaw:.1f}°)'

    def drift(self, G):
        def move(keys):
            C = (np.array(keys, float) + 0.5) * self.cell
            return list(map(tuple, self._keys(se2_apply_pts(G, C)).tolist()))
        if self.K:
            self.K = set(move(sorted(self.K)))
        if self.seen:
            ks = list(self.seen)
            vals = [self.seen[k_] for k_ in ks]
            self.seen = {}
            for k2, v in zip(move(ks), vals):
                self.seen[k2] = v


if __name__ == '__main__' and sys.argv[1:] == ['--worker']:
    _worker_main()
