#!/usr/bin/env python3
"""12-10 밤 ALIGN-TRY-01(사용자 "왜 되짚기가 된거지?", run 222419 종료 5): 본 바닥 운반 길이 정렬점(.45) 회전 원의 안 본 칸 2개 때문에
거부돼 출발점까지 1.14 m 되짚기(178° 두 번) → 회전 중 정지. 정렬점을 .025씩 수거함 쪽으로 당겨(.30까지) 다시 찾는 search_spin deliver 코드
(실제 소스의 그 구간을 그대로 실행)를 실물 지도 222419·194612로 재생."""
import ast, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'pi'))
import nav_seen as NS   # noqa: E402
SRC = (HERE.parent / 'pi' / 'search_spin.py').read_text()
ok = 0; n_ = 0


def check(name, cond, info=''):
    global ok, n_
    n_ += 1; ok += bool(cond); print('PASS' if cond else 'FAIL', name, info)


def load(path):
    z = np.load(path)
    sm = NS.SeenFloor(cell=float(z['cell']))
    sm.F, sm.O, sm.R = set(map(tuple, z['F'])), set(map(tuple, z['O'])), set(map(tuple, z['R']))
    sm.M = z['M']
    return sm


mod = ast.parse(SRC)
G0 = {'math': math, 'NS': NS}
for node in mod.body:   # 모듈 상수·함수(align_dist·path_len·SEEN_SHORTER·ALIGN_*)
    if isinstance(node, ast.FunctionDef) and node.name in ('align_dist', 'path_len'):
        exec(compile(ast.Module([node], []), 'search_spin', 'exec'), G0)
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in ('SEEN_SHORTER', 'ALIGN_LO', 'ALIGN_TRY_STEP') for t in node.targets):
        exec(compile(ast.Module([node], []), 'search_spin', 'exec'), G0)
a0 = SRC.index("        ad = align_dist(bfr, n, B['sight'])")
a1 = SRC.index("        use_seen = sp is not None and sl <= back_len - SEEN_SHORTER", a0)
BLOCK = '\n'.join(l[8:] for l in (SRC[a0:a1] + "        use_seen = sp is not None and sl <= back_len - SEEN_SHORTER\n").splitlines())


def run(seen, here, wps, bfr, n, sight):
    g = dict(G0, SEEN=[seen], here=here, wps=wps, bfr=bfr, n=n, B=dict(sight=sight), print=lambda *x, **k: None)
    exec(compile(BLOCK, 'search_spin.deliver(운반 길)', 'exec'), g)
    return g


check('상수: ALIGN_LO .30·한 걸음 .025·align_dist 하한 = ALIGN_LO·상한 .45 그대로', G0['ALIGN_LO'] == 0.30 and G0['ALIGN_TRY_STEP'] == 0.025
      and G0['align_dist'].__defaults__ == (0.30, 0.45), G0['align_dist'].__defaults__)
check('Q1 회전 원 조건 그대로(plan_carry에 goal_heading=face, 반경 상수 안 바꿈)', BLOCK.count('goal_heading=face') == 2 and BLOCK.count('start_free_r=NS.START_FREE_R') == 2
      and NS.ROT_R == 0.29)

# A1 run 222419 재생(운반 때 기록 bin front·n·sight, 잡은 자리, 되짚기 점)
sm = load(HERE / 'data' / 'seenmap_20261210T222419.npz')
here = (0.031, 0.601); wps = [(0.041, 0.472), (0.04, 0.368), (0.024, 0.262), (0.036, 0.06)]
bfr, nv, sight = (0.364, 1.059), (-0.338, -0.941), (0.036, 0.06)
g = run(sm, here, wps, bfr, nv, sight)
first = math.degrees(math.atan2(g['sp'][0][1] - here[1], g['sp'][0][0] - here[0])) if g['sp'] else None
item_yaw = math.degrees(math.atan2(0.819 - here[1], -0.025 - here[0]))   # 잡을 때 물품 쪽(로봇 방향 근사)
check('A1 222419: .45에서는 본 바닥 길 없음(실물과 같음) → 당겨서 본 바닥 길(되짚기 안 씀)', g['tries'][0] == (0.45, False) and g['use_seen'],
      dict(tries=g['tries'], ad=round(g['ad'], 3), len=round(g['sl'], 3) if g['sp'] else None))
check('A1 정렬점 .40(.30~.45 안), 길 ≤ .30 m(되짚기 1.14 대신)', abs(g['ad'] - 0.40) < 1e-6 and g['sl'] <= 0.30, (round(g['ad'], 3), g['sl']))
check('A1 첫 방향이 잡은 방향보다 오른쪽(수거함 쪽) — 사용자 지적 "우측으로 돌아야지"', first is not None and math.remainder(math.radians(first - item_yaw), 2 * math.pi) < 0,
      dict(first_deg=round(first, 1), item_deg=round(item_yaw, 1)))

# A2 run 194612 재생(SEEN-START-01 시험과 같은 자리) — .45에서 이미 길 있음 → 정렬점 안 바뀜
sm = load(HERE / 'data' / 'seenmap_20261210T194612.npz'); sm.O -= sm.R
here2, align2, nb2 = (0.216, -0.47), (-0.257, -0.565), np.array((0.423, 0.906))
bfr2 = tuple(np.array(align2) - nb2 * 0.45)
g2 = run(sm, here2, [(0.2, -0.9), (0.0, -1.2)], bfr2, tuple(nb2), tuple(np.array(bfr2) + nb2 * 2.0))
check('A2 194612: .45에서 본 바닥 길 있음 → 정렬점 .45 그대로(시도 1번)', abs(g2['ad'] - 0.45) < 1e-6 and len(g2['tries']) == 1 and g2['use_seen'], g2['tries'])

# A3 본 바닥이 없음(SEEN 빈 지도) → 모든 거리 실패 → 되짚기·정렬점 원래 .45
g3 = run(NS.SeenFloor(), here, wps, bfr, nv, sight)
check('A3 본 바닥 없음: .45~.30 모두 시도 후 되짚기, 정렬점 원래 .45', not g3['use_seen'] and abs(g3['ad'] - 0.45) < 1e-6
      and [t[0] for t in g3['tries']] == [0.45, 0.425, 0.4, 0.375, 0.35, 0.325, 0.3], g3['tries'])
# A4 SEEN 없음(None) → 시도 없음
g4 = dict(G0, SEEN=[None], here=here, wps=wps, bfr=bfr, n=nv, B=dict(sight=sight), print=lambda *x, **k: None)
exec(compile(BLOCK, 'x', 'exec'), g4)
check('A4 SEEN 없음: 시도 1번·되짚기', len(g4['tries']) == 1 and not g4['use_seen'])
# A5 본 바닥 수거함 보는 자리가 가까워 align_dist가 .30이면 더 안 당김
g5 = run(load(HERE / 'data' / 'seenmap_20261210T222419.npz'), here, wps, bfr, nv, tuple(np.array(bfr) + np.array(nv) * 0.30))
check('A5 align_dist가 이미 .30: 더 안 당김(하한)', g5['tries'][0][0] == 0.3 and all(t[0] >= 0.3 for t in g5['tries']), g5['tries'])
check('기록: carry_plan에 align_tries', 'align_tries=tries' in SRC)
print(f'결과: {ok}/{n_}', '전부 통과' if ok == n_ else '실패 있음')
sys.exit(0 if ok == n_ else 1)
