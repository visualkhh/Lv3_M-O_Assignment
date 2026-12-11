# -*- coding: utf-8 -*-
"""nav_seen 가짜 시험(SEEN-FLOOR-V1, Lv3 Q5): ICP 회전 회복·실패 → 보정 없음, SEEN 미관측 → 길 없음, 회전 원, 드리프트 G."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pi'))
import nav_seen as N  # noqa: E402

FAILS = []


def check(name, ok):
    print(('PASS ' if ok else 'FAIL ') + name)
    if not ok:
        FAILS.append(name)


def arena_scan(pose, n=360, noise=0.005, rng=np.random.default_rng(0)):
    """3×2.4 m 방 + 상자 두 개, 로봇 pose(x, y, th)에서 본 base 프레임 점."""
    segs = [((-1.5, -1.2), (1.5, -1.2)), ((1.5, -1.2), (1.5, 1.2)), ((1.5, 1.2), (-1.5, 1.2)), ((-1.5, 1.2), (-1.5, -1.2)),
            ((0.6, 0.3), (0.9, 0.3)), ((0.9, 0.3), (0.9, 0.6)), ((-0.8, -0.6), (-0.5, -0.9))]
    x, y, th = pose
    pts = []
    for k in range(n):
        a = th + 2 * math.pi * k / n
        dx, dy = math.cos(a), math.sin(a)
        best = None
        for (x1, y1), (x2, y2) in segs:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            t = ((x1 - x) * ey - (y1 - y) * ex) / den
            u = ((x1 - x) * dy - (y1 - y) * dx) / den
            if t > 0.05 and 0 <= u <= 1 and (best is None or t < best):
                best = t
        if best is not None:
            r = best + rng.normal(0, noise)
            pts.append((r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)))
    return np.array(pts)


# 1) 제자리 실제 30° 회전, odom은 9% 더 셈(32.7°) → ICP가 실제 회전을 1° 안으로
A = arena_scan((0.1, 0.0, 0.0))
B = arena_scan((0.1, 0.0, math.radians(30)))
d_odom = N.se2(0, 0, math.radians(30 * 1.09))
T, rms, frac = N.icp2d(N.subsample(A), N.subsample(B), init=N.se2_xyth(d_odom))
ok, why = N.icp_ok(T, rms, frac, d_odom)
check(f'ICP 30°(odom 32.7°) → {math.degrees(N.se2_xyth(T)[2]):.2f}°, {why}', ok and abs(math.degrees(N.se2_xyth(T)[2]) - 30) < 1.0)

# 2) 점이 거의 없으면(가려짐) 정합 실패 → 보정 없음
T2, rms2, frac2 = N.icp2d(A[:10], B[:10], init=N.se2_xyth(d_odom))
ok2, why2 = N.icp_ok(T2, rms2, frac2, d_odom)
check(f'ICP 점 부족 → 실패({why2})', not ok2)

# 3) 엉뚱한 장면(다른 방) → 품질 또는 odom 차이로 실패
C = arena_scan((1.0, 0.8, 2.0)) * np.array([0.6, 1.3])
T3, rms3, frac3 = N.icp2d(N.subsample(A), N.subsample(C), init=N.se2_xyth(d_odom))
ok3, why3 = N.icp_ok(T3, rms3, frac3, d_odom)
check(f'ICP 다른 장면 → 실패({why3})', not ok3)

# 4) 드리프트 G: 제자리 회전에서 odom이 e만큼 더 셌으면 기억한 점은 로봇 자리 둘레로 e만큼 돎
pk = N.se2(1.0, 2.0, 0.3)
e = math.radians(3)
G = N.drift_G(pk, N.se2(0, 0, math.radians(33)), N.se2(0, 0, math.radians(30)))
p = (2.0, 2.0)
want = (1.0 + math.cos(e) * 1.0, 2.0 + math.sin(e) * 1.0)
got = N.apply_pt(G, p)
check(f'drift_G 제자리 3° → 점 {got} ≈ {want}', math.dist(got, want) < 1e-6)

# 5) SEEN: 미관측 → 길 없음(되짚기)
S = N.SeenFloor()
S.mark_robot((0.0, 0.0))
od, why5 = S.plan((0.0, 0.0), (1.0, 0.0))
check(f'SEEN 미관측 → 길 없음({why5})', od is None)

# 6) SEEN: 바닥 전부 봄 → 직선 길(경유점 1개=도착)
S2 = N.SeenFloor()
xs, ys = np.meshgrid(np.arange(-0.6, 1.6, 0.01), np.arange(-0.6, 0.6, 0.01))
P = np.c_[xs.ravel(), ys.ravel(), np.zeros(xs.size)]
S2.add_points(P, np.zeros(len(P)))
od6, L6 = S2.plan((0.0, 0.0), (1.0, 0.0))
check(f'SEEN 다 봄 → 직선 {od6} 길이 {L6}', od6 is not None and len(od6) == 1 and abs(L6 - 1.0) < 0.02)

# 7) SEEN: 가운데 장애물(높이 .05) → 돌아감, 길은 장애물 칸에서 .25 넘게 떨어짐
S3 = N.SeenFloor()
xw, yw = np.meshgrid(np.arange(-0.6, 1.6, 0.01), np.arange(-1.0, 1.0, 0.01))
PW = np.c_[xw.ravel(), yw.ravel(), np.zeros(xw.size)]
h = np.zeros(len(PW))
ob = (np.abs(PW[:, 0] - 0.5) < 0.05) & (np.abs(PW[:, 1]) < 0.05)
h[ob] = 0.05
S3.add_points(PW, h)
od7, L7, _r7 = N.plan_carry(S3, (0.0, 0.0), (1.0, 0.0))
check(f'SEEN 장애물 → 돌아감 {od7}', od7 is not None and len(od7) >= 2 and L7 > 1.0)

# 8) 판정 안 함 높이(.02)는 빈 바닥 아님(Lv3 Q2) → 그 띠를 못 지나면 길 없음
S4 = N.SeenFloor()
h4 = np.zeros(len(P))
h4[np.abs(P[:, 0] - 0.5) < 0.03] = 0.02
S4.add_points(P, h4)
od8, why8 = S4.plan((0.0, 0.0), (1.0, 0.0))
check(f'SEEN 판정 안 함 띠 → 길 없음({why8})', od8 is None)

# 9) 집은 물품 자리 장애물만 지움
S5 = N.SeenFloor()
h5 = np.zeros(len(P))
h5[np.hypot(P[:, 0] - 0.3, P[:, 1]) < 0.026] = 0.13
S5.add_points(P, h5)
before = S5.plan((0.0, 0.0), (1.0, 0.0))[0]
S5.clear_disc((0.3, 0.0), 0.026 + 0.04, 0.026 + 0.018)
after = S5.plan((0.0, 0.0), (1.0, 0.0))[0]
check(f'집은 물품 자리 지움 → 직선 가능(전 {before}, 후 {after})', after is not None and len(after) == 1)

# 10) 드리프트 뒤에도 지도는 같은 실제 자리를 가리킴(M 갱신)
S6 = N.SeenFloor()
S6.add_points(P, np.zeros(len(P)))
G6 = N.drift_G(N.se2(0, 0, 0), N.se2(0, 0, math.radians(10)), N.se2(0, 0, 0))
S6.drift(G6)
od10, _ = S6.plan((0.0, 0.0), N.apply_pt(G6, (1.0, 0.0)))
check(f'드리프트 G 뒤 도착점 변환 → 길 {od10}', od10 is not None and math.dist(od10[-1], N.apply_pt(G6, (1.0, 0.0))) < 0.02)

# 11) Q1: 경유점에서 서서 돌 원이 미관측이면 길 없음(되짚기)
S7 = N.SeenFloor()
m7 = ~((P[:, 0] > 0.7) & (P[:, 1] > 0.265))   # 도착 근처 한쪽 구석 미관측
S7.add_points(P[m7], np.zeros(m7.sum()))
od11a, _ = S7.plan((0.0, 0.0), (1.0, 0.0))
od11b, why11 = S7.plan((0.0, 0.0), (1.0, 0.0), goal_heading=math.pi / 2)
check(f'Q1 도착에서 90° 돌 원 미관측 → 길 없음({why11}), 돌지 않으면 길 {od11a}', od11a is not None and od11b is None and 'Q1' in why11)

# 12) 차체 사각형 표시: 지나간 칸만 빈 칸(앞 범퍼 밖 .08은 아님)
S8 = N.SeenFloor()
S8.mark_rect(0.0, 0.0, 0.0)
inside = S8.free((int(np.floor(-0.1 / 0.025)), 0))
ahead = S8.free((int(np.floor(0.12 / 0.025)), 0))
check(f'mark_rect 차체 안 {inside}, 범퍼 앞 .12 {ahead}', inside and not ahead)

# 13) 수거함 점 수(Q4)
Pb = np.array([[1.0, 0.0], [1.0, 0.1], [1.2, 0.0], [2.0, 0.0], [1.0, 0.5]])
check('bin_box_count 상자 안 3점', N.bin_box_count(Pb, (1.1, 0.0), (-1.0, 0.0)) == 3)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
