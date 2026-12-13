#!/usr/bin/env python3
"""vla_grasp_v6 순수 함수 가짜 시험(로봇·GPU 0)."""
import json, sys, tempfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import vla_grasp_v6 as G
ok = 0
def check(c, m):
    global ok
    assert c, m; ok += 1; print('PASS', m)
def fr(i, ph='precise', label='x', arm=(0, 0, 0, 0), vx=0., done=False):
    return dict(i=i, phase=ph, arm_goal=dict(label=label, arm=list(arm)), cmd=dict(vx=vx, wz=0.), phase_done=done)
F = [fr(0, 'approach'), fr(1, vx=.08), fr(2, label='열기'), fr(3, label='3/물품 위', arm=(.2, .3, 0, .2)), fr(4, label='4/내리기', arm=(.2, .5, 0, .2), done=True)]
c = G.chunk_labels(F, 1, 4)
check(len(c) == 5 and all(len(s) == 7 for s in c), 'G1 청크 5장 × 7값')
check(c[0][0] == .08 and c[2][2:6] == [.2, .3, 0, .2] and c[3][6] == 1., 'G2 vx·팔 목표·done 순서')
check(c[4][2:6] == [.2, .5, 0, .2] and c[4][6] == 1. and c[4][0] == 0., 'G3 단계 끝 넘으면 마지막 팔 목표·멈춤·done')
t3, i3 = G.stage3_target(F, 1, 4)
check(t3 == [.2, .3, 0, .2] and i3 == 3, 'G4 물품 위 목표 찾기')
check(G.precise_unit(dict(phases=[dict(phase='precise', ok=True, start_i=5, end_i=9)])) == (5, 9), 'G5 precise ok 구간')
check(G.precise_unit(dict(phases=[dict(phase='precise', ok=False, start_i=5, end_i=9)])) is None, 'G6 precise 실패는 안 씀')
eps = [(f'a{k}', 'standing|normal', f'{k:02d}') for k in range(20)] + [(f'b{k}', 'standing|j1_place', f'{k:02d}') for k in range(8)] + [('c0', 'lying|normal', '00')]
h = G.holdout_eps(eps)
check(h == sorted(['a16', 'a17', 'a18', 'a19', 'b6', 'b7']), 'G7 칸별 마지막 20 %(올림)·1회차 칸 holdout 없음')
check(G.better(.09, .1) is True and G.better(.095, .1) is False and G.better(.1, .1) is False and G.better(None, .1) is False, 'G8 10 % 기준·동률 false')
with tempfile.TemporaryDirectory() as d:
    (Path(d) / 'row.json').write_text(json.dumps(dict(mode='j1_place')))
    check(G.episode_mode(d) == 'j1_place', 'G9 J1 놓기 회차 구분')
    check(G.episode_mode(Path(d) / 'none') == 'normal', 'G10 row.json 없으면 보통')
m = G.arm_mae(np.zeros((2, 4)), np.ones((2, 4)) * .1)
check(abs(m['mean'] - .1) < 1e-9 and len(m['per_joint']) == 4, 'G11 팔 MAE')
check(G.constants()['n_input'] == 377 and G.constants()['grip_learned'] is False, 'G12 입력 377칸·그리퍼 안 배움')
# Lv3 Q2: 놓기 경계
G2F = [fr(0, label='열기'), fr(1, label='3/물품 위', arm=(.23, .3, 0, .2)), fr(2, label='5/들기', arm=(.23, .27, 0, .26)),
       fr(3, label='5/들기', arm=(.23, .27, 0, .26)), fr(4, label='5/들기', arm=(.40, .27, 0, .26)), fr(5, label='j1 놓기', arm=(.4, .5, 0, .2))]
check(G.grasp_end(G2F, 0, 5) == 3, 'G13 들기 뒤 j1 목표가 바뀌기 직전까지(들기 포함)')
G2F[4]['arm_goal']['label'] = 'J1 놓기 시작'
check(G.grasp_end(G2F, 0, 5) == 3, 'G14 놓기 표시 직전까지')
check(G.grasp_end(G2F[:4], 0, 3) == 3, 'G15 들기에서 끝나는 회차는 그대로')
import glob
D = Path(__file__).resolve().parents[2] / 'artifacts/auto_teach_data'
n = 0
for p in sorted(glob.glob(str(D / '*/ep_*/approach*/episode.json'))):
    ep = json.loads(Path(p).read_text()); u = G.precise_unit(ep)
    if not ep.get('success') or u is None:
        continue
    F = [json.loads(l) for l in (Path(p).parent / 'frames.jsonl').read_text().splitlines() if l.strip()]
    e = G.grasp_end(F, *u); s = u[0]
    k5 = [j for j in range(s, e + 1) if str(F[j]['arm_goal']['label']).startswith('5/')]
    t3, _ = G.stage3_target(F, s, e)
    assert k5 and not any(G.put_marker(F[j]) for j in range(s, e + 1)), p
    assert all(abs(F[j]['arm_goal']['arm'][0] - t3[0]) < .01 for j in k5), p   # 들기 j1 = 물품 위 j1(잡는 방향), 놓기 회전 없음
    n += 1
check(n == 29, f'G16 실제 29회차: 남은 장에 놓기 표시 0·들기 포함·들기 j1 = 물품 위 j1')
print(f'ALL PASS {ok}')
