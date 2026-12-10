#!/usr/bin/env python3
"""12-10 밤 SEEN-START-01: 본 바닥 운반 길 — ① 지나간 칸이 그전 장애물 표시를 지움(나중 관측은 남음) ② 출발 면제 반경 .05 → .20.
run 194612 실제 지도(tests/data/seenmap_20261210T194612.npz) 재생 + 작은 가짜 지도."""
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

def load(path):
    z = np.load(path)
    sm = NS.SeenFloor(cell=float(z['cell']))
    sm.F, sm.O, sm.R = set(map(tuple, z['F'])), set(map(tuple, z['O'])), set(map(tuple, z['R']))
    sm.M = z['M']
    return sm

check('상수: 출발 면제 .20, plan·plan_carry 기본값은 .05 그대로(우회 재계획용)', NS.START_FREE_R == 0.20 and NS.SeenFloor.plan.__defaults__[1] == 0.05
      and NS.plan_carry.__defaults__[-1] == 0.05 and 'start_free_r=NS.START_FREE_R' in (HERE.parent / 'pi' / 'search_spin.py').read_text(), NS.SeenFloor.plan.__defaults__)

# S1 run 194612 재생: 집은 자리 here → 정렬점 align (기록 carry_plan·bin), 되짚기 1.194 m
MAP = HERE / 'data' / 'seenmap_20261210T194612.npz'
here, align, nb = (0.216, -0.47), (-0.257, -0.565), (0.423, 0.906)
face = math.atan2(-nb[1], -nb[0])
sm = load(MAP)
old = sm.plan(here, align, r=NS.ROT_R, goal_heading=face, start_free_r=0.05)
check('194612 옛 규칙(면제 .05·기록 지도 그대로): 길 없음 — 실물에서 되짚기를 쓴 것과 같음', old[0] is None, old[1])
sm = load(MAP)
only_r = sm.plan(here, align, r=NS.ROT_R, goal_heading=face, start_free_r=NS.START_FREE_R)
check('194612 면제 .20만(지나간 칸 장애물 그대로): 길 없음 — 둘 다 필요', only_r[0] is None, only_r[1])
sm = load(MAP)
n_or = len(sm.O & sm.R)
sm.O -= sm.R        # 녹화 지도엔 표시 순서가 없어, 지나간 칸 전부의 장애물을 지운 것으로 흉내(실제는 지나가는 그 시각 차체 밑 칸만 지움)
only_o = sm.plan(here, align, r=NS.ROT_R, goal_heading=face, start_free_r=0.05)
check(f'194612 지나간 칸 장애물 지움만({n_or}칸, 면제 .05): 길 없음 — 둘 다 필요', only_o[0] is None, only_o[1])
sp, sl, sr = NS.plan_carry(sm, here, align, goal_heading=face, start_free_r=NS.START_FREE_R)
check('194612 둘 다: 본 바닥 길 있음·되짚기 1.194보다 .10 넘게 짧음', sp is not None and sl <= 1.194 - 0.10, dict(len=sl, r=sr, pts=sp))
print('   기록: 194612 새 규칙 길', sp, sl, '반경', sr)

# S2 표시 순서: 장애물 → 지나감 = 지움, 지나감 → 장애물 = 남음
sm = NS.SeenFloor()
sm.mark_obstacles([(0.0, 0.0)])
k = next(iter(sm.O))
sm.mark_rect(0.0, 0.0, 0.0)
check('S2 장애물 표시 뒤 차체가 지나가면 그 칸 장애물 지움·지나간 칸', k not in sm.O and k in sm.R and sm.free(k))
sm.mark_obstacles([(0.0, 0.0)])
check('S2 지나간 뒤 새로 본 장애물은 남음(나중 관측이 이김)', k in sm.O and not sm.free(k))

# S3 출발 면제 .20: 출발 자리 동쪽 .17 m부터 미관측, 서쪽은 본 바닥 → 서쪽 1 m 목표
def corridor_map():
    sm = NS.SeenFloor()
    c = sm.cell
    for ix in range(int(-1.6 / c), int(0.17 / c)):
        for iy in range(int(-0.6 / c), int(0.6 / c)):
            sm.F.add((ix, iy))
    return sm
sm = corridor_map()
r05 = sm.plan((0.0, 0.0), (-1.0, 0.0), r=NS.ROT_R, start_free_r=0.05)
r20 = sm.plan((0.0, 0.0), (-1.0, 0.0), r=NS.ROT_R, start_free_r=NS.START_FREE_R)
check('S3 동쪽 .17부터 미관측: 면제 .05면 길 없음, .20이면 서쪽 길 있음', r05[0] is None and r20[0] is not None, dict(r05=r05[1], r20=r20[1]))
r_e = sm.plan((0.0, 0.0), (0.8, 0.0), r=NS.ROT_R, start_free_r=NS.START_FREE_R)
check('S3 면제 .20이어도 미관측 쪽(동쪽)으로는 길 없음', r_e[0] is None, r_e[1])
sm2 = corridor_map()
for ix in range(int(0.06 / sm2.cell), int(0.17 / sm2.cell)):   # 동쪽 .06부터 미관측: 면제 밖 첫 칸(서쪽 .21)의 .29 원이 동쪽 .08까지 닿아 걸림
    # (처음엔 .12로 썼다가 실패 — .21 칸의 원은 .08까지만 닿으므로 .12는 안 걸리는 게 맞음. 차체 옆 .155 안은 실제로는 지나간 칸이라 미관측이 될 수 없음)
    for iy in range(int(-0.6 / sm2.cell), int(0.6 / sm2.cell)):
        sm2.F.discard((ix, iy))
r12 = sm2.plan((0.0, 0.0), (-1.0, 0.0), r=NS.ROT_R, start_free_r=NS.START_FREE_R)
check('S3 미관측이 .06까지 다가오면 면제 .20으로도 길 없음(면제 밖 칸 원 검사는 그대로)', r12[0] is None, r12[1])
# S4 면제 칸이라도 장애물 칸은 못 지남: 서쪽 .10~.20에 장애물 벽(남북 전체) → 서쪽 길 없음
sm3 = corridor_map()
for iy in range(int(-0.6 / sm3.cell), int(0.6 / sm3.cell)):
    sm3.O.add((int(math.floor(-0.15 / sm3.cell)), iy))
r_o = sm3.plan((0.0, 0.0), (-1.0, 0.0), r=NS.ROT_R, start_free_r=NS.START_FREE_R)
check('S4 면제 반경 안 장애물 줄(서쪽 .15) → 그 줄을 못 지나 길 없음', r_o[0] is None, r_o[1])
print(f'{ok}/{n} passed')
sys.exit(0 if ok == n else 1)
