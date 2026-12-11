#!/usr/bin/env python3
"""12-10 밤 SELF-MASK-01: 본 바닥 지도에 깊이를 넣을 때 그리퍼 손가락 덩어리 + 둘레 12 px 띠를 뺌(nav_seen.finger_mask).
run 194612 실제 깊이 2장(tests/data/ep194610_0000{08,28}_depth.png) + 가짜 바닥 장면."""
import math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'pi'))
import nav_seen as NS   # noqa: E402

ok = 0; n = 0
def check(name, cond, info=''):
    global ok, n
    n += 1; ok += bool(cond); print('PASS' if cond else 'FAIL', name, info)

def read16(p):
    import cv2
    return cv2.imread(str(p), cv2.IMREAD_UNCHANGED)

# S1 실제 장: 가짜 장애물이 찍힌 화면 자리(194612 재생에서 찾음)가 가림 안
for name, (u, v) in (('ep194610_000008_depth.png', (80, 400)), ('ep194610_000028_depth.png', (196, 292))):
    d = read16(HERE / 'data' / name)
    m = NS.finger_mask(d)
    H, W = m.shape
    check(f'S1 {name}: 가짜 장애물 화면 자리({u},{v}) 가림 안', bool(m[v // 4, u // 4]), dict(frac=round(float(m.mean()), 3)))
    check(f'S1 {name}: 위 절반(띠 3칸 빼고)은 안 가림·가림 비율 < .35', not m[: H // 2 - 3].any() and m.mean() < 0.35, round(float(m.mean()), 3))

# S2 가짜 장면: 카메라 높이 .30, 40° 아래, 640×480
K = [605.85, 0, 324.37, 0, 605.68, 245.14, 0, 0, 1]
a = math.radians(40)
Rw = np.array([[0, -math.sin(a), math.cos(a)], [-1, 0, 0], [0, -math.cos(a), -math.sin(a)]])   # 열 = 광학 x·y·z의 odom 방향
T = np.eye(4); T[:3, :3] = Rw; T[:3, 3] = (0, 0, 0.30)
vv, uu = np.mgrid[0:480, 0:640].astype(float)
ray = np.stack([(uu - K[2]) / K[0], (vv - K[5]) / K[4], np.ones_like(uu)], -1) @ Rw.T
floor = np.where(ray[..., 2] < -1e-3, -0.30 / np.minimum(ray[..., 2], -1e-3), 0)
dep = np.clip(floor * 1000, 0, 65535).astype(np.uint16)
dep[floor > 3] = 0
fing = (uu < 200) & (vv > 330) | ((uu > 440) & (vv > 300))      # 왼쪽 아래·오른쪽 아래 손가락(깊이 없음)
dep[fing] = 0
# 가장자리 잡음 = 손가락에서 8 px 안(원판, 화면 밖으로 감기지 않게 덧댄 배열로 밀기).
# 시험 장면 만들기 결함 3번 고침(밝힘): np.roll이 화면 위·왼쪽 끝으로 감아 손가락에 안 붙은 잡음을 만들었고, 정사각 팽창 모서리가 11.3 px까지 나갔음.
fp_ = np.pad(fing, 8)
ring = np.zeros_like(fing)
for dy in range(-8, 9):
    for dx in range(-8, 9):
        if dx * dx + dy * dy <= 64:
            ring |= fp_[8 + dy:8 + dy + 480, 8 + dx:8 + dx + 640]
ring &= ~fing
dep_noise = dep.copy(); dep_noise[ring] = 260                    # 손가락 가장자리 섞인 깊이(.26 m)
box = (uu >= 300) & (uu < 340) & (vv >= 200) & (vv < 240)        # 화면 가운데 진짜 장애물(바닥보다 20 % 가까움)
dep_noise[box] = (floor[box] * 800).astype(np.uint16)

def omap(depth, masked):
    sm = NS.SeenFloor()
    if masked:
        sm.add_depth(depth, K, T)
    else:
        P = NS.depth_to_odom(depth, K, T)
        sm.add_points(P, NS.floor_heights(P))
    return sm
def cells_of(maskpix, depth):
    sub = np.zeros_like(maskpix[::4, ::4]); sub |= maskpix[::4, ::4]
    P = NS.depth_to_odom(depth, K, T, drop=~sub)
    return set(map(tuple, np.floor(P[:, :2] / NS.SEEN_CELL).astype(int).tolist()))
ring_cells, box_cells = cells_of(ring, dep_noise), cells_of(box, dep_noise)
old, new = omap(dep_noise, False), omap(dep_noise, True)
check('S2 지금 코드: 손가락 가장자리 잡음이 장애물로 찍힘(재현)', len(old.O & ring_cells) > 0, len(old.O & ring_cells))
check('S2 가림: 손가락 가장자리 잡음 장애물 0', len(new.O & (ring_cells - box_cells)) == 0, len(new.O & ring_cells))
check('S2 가림: 화면 가운데 진짜 장애물은 그대로 장애물', len(new.O & box_cells) > 0 and len(new.O & box_cells) == len(old.O & box_cells), (len(old.O & box_cells), len(new.O & box_cells)))
check('S2 가림: 본 바닥 칸 손실 < 10 %', len(new.F) >= 0.9 * len(old.F), (len(old.F), len(new.F)))
check('S2 add_depth가 뺀 격자칸 수 기록', getattr(new, 'self_masked', 0) > 0, getattr(new, 'self_masked', None))

# S3 화면 아래에 안 닿은 가까운 물체(.25 m 안, 가운데)는 손가락으로 안 봄
dep3 = dep.copy(); near3 = (uu >= 280) & (uu < 360) & (vv >= 300) & (vv < 380); dep3[near3] = 200
m3 = NS.finger_mask(dep3)
check('S3 화면 아래 끝에 안 닿은 가까운 덩어리는 가림 아님', not m3[300 // 4 + 4: 380 // 4 - 4, 280 // 4 + 4: 360 // 4 - 4].any())
# S4 손가락 없는 장 → 가림 0
check('S4 손가락 없는 장(바닥만) → 가림 0', not NS.finger_mask(np.where(floor > 3, 1000, floor * 1000).astype(np.uint16)).any())
print(f'{ok}/{n} passed')
sys.exit(0 if ok == n else 1)
