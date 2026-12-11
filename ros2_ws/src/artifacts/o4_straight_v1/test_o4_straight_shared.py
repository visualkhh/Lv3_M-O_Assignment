"""O4-STRAIGHT-01 가짜 시험(로봇·ROS 0, python3 실행). test_lying_hook의 가짜 환경(make_env)을 그대로 쓰고 SEEN=[None](--bin 아님)으로 바꿈.
S1 본 바닥 지도 없음·보는 각 차 30° → 끝 쪽 자리 직선(물품 비낌 = standoff) → 재기 → grasp_tail, plan 안 부름
S2 보는 각 차 90°·.62 m → 두 끝 쪽 자리 모두 .70 m > .60 → 14, 바퀴 직진 0
S3 길 가운데 낮은 장애물 칸(2장 확인) → lowobs_blocked 1번(대기) → 비면 계속 → grasp_tail
S4 앞 라이다 .30 < .33 → 도착 못 함 → 다른 끝도 못 감 → 14
S5 물품을 지나는 직선(보는 각 차 60°, .40 m) → 그 자리 거부(물품 중심–길 < .315)
S6 SEEN 있고 길 있으면 plan(직선 안 씀)
S7 SEEN 있는데 길 없음 → 직선으로 감 → grasp_tail
S8 Lv3 조건 1: 회전·직진 쓸기 최소 거리 — 실물 095939·100027 ≥ .03, 자리에서 180° 돌기(뒤 모서리)는 < .03
S9 정적: main이 누운 물품 실행에도 SeenFloor를 만듦
기준판 SS_O4(기본: 이 폴더 search_spin_straight.py)."""
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
os.environ.setdefault('SS_O4', str(HERE.parents[1] / 'pi' / 'search_spin.py'))   # 승인 전 후보는 SS_O4=artifacts/o4_straight_v1/search_spin_straight.py
HOOK = HERE.parent / 'test_lying_hook.py'
sys.path.insert(0, str(HOOK.parent))
src = HOOK.read_text().split('\n# H1\n')[0]
G = {'__file__': str(HOOK), '__name__': 'hook'}
exec(compile(src, str(HOOK), 'exec'), G)
make_env, check, FAILS, first_res = G['make_env'], G['check'], G['FAILS'], G['first_res']


def env_nomap(th_deg, start=(1.0, -0.62, math.pi / 2), front=2.0, cells=None):
    env, st, calls = make_env(shape=('cyl', (1.0, 0.0), th_deg, .02625, .133), start=start)
    env['SEEN'][0] = None
    L = dict(on=True, cnt=dict(cells or {}), item_r=0.12, n=0, blocks=0, t=0.0, stamp=None, photos=0, tried=set())
    env['LOWOBS'] = L

    def tick():
        L['n'] += 1

    def blocked(hits, t_of, stop_x, label):
        L['blocks'] += 1; calls.append(('blocked', label, round(stop_x, 3))); L['cnt'].clear(); return 'clear'
    env['lowobs_tick'], env['lowobs_blocked'] = tick, blocked
    env['front'] = lambda: front
    return env, st, calls


def straight_recs(env):
    return [r['lying_straight'] for r in env['RUNLOG'] if 'lying_straight' in r]


# S1
env, st, calls = env_nomap(60)
rc = env['pick_lying'](first_res(env))
sr = straight_recs(env)
check('S1 지도 없음 → 직선 끝 쪽 자리 → grasp_tail', rc == 0 and any(c[0] == 'grasp_tail' for c in calls), (rc, sr, [c for c in calls if c[0] != 'photo'][:12]))
check('S1 plan 안 부름', not any(c[0] == 'plan' for c in calls))
check('S1 직선 기록 ok·물품 비낌 ≥ .315·거리 ≤ .60', sr and sr[0]['ok'] and sr[0]['item_clear'] >= .315 and sr[0]['dist'] <= .60, sr)
check('S1 가기 전 띠 깊이 쌓음(LOWOBS 장 > 0)', sr and sr[0]['lowobs_frames'] > 0, sr)
check('S1 LOWOBS item_r 되돌림', env['LOWOBS']['item_r'] == 0.12)
check('S1 쓸기 최소 기록 ≥ .03', sr and sr[0]['sweep_min'] >= .03, sr)

# S2
env, st, calls = env_nomap(0)
rc = env['pick_lying'](first_res(env))
sr = straight_recs(env)
check('S2 두 끝 쪽 자리 > .60 → 14·바퀴 직진 0', rc == 14 and st['n_send'] == 0 and len(sr) == 2 and all(not r['ok'] and '>' in r['why'] for r in sr), (rc, st['n_send'], sr))

# S3: 출발 (1.0,-0.62) → 가까운 끝 (0.836,-0.284) 길 가운데 칸
cell = 0.025
mx, my = (1.0 + 0.836) / 2, (-0.62 - 0.284) / 2
env, st, calls = env_nomap(60, cells={(math.floor(mx / cell), math.floor(my / cell)): 3})
rc = env['pick_lying'](first_res(env))
sr = straight_recs(env)
bl = [c for c in calls if c[0] == 'blocked']
check('S3 낮은 장애물 → 대기 1번 → 비면 계속 → grasp_tail', rc == 0 and len(bl) == 1 and sr and sr[0]['lowobs_blocks'] == 1, (rc, bl, sr))
check('S3 대기 판정 거리 기준 stop_x = −lx(.092)', bl and abs(bl[0][2] - 0.092) < 1e-6, bl)

# S4
env, st, calls = env_nomap(60, front=0.30)
rc = env['pick_lying'](first_res(env))
sr = straight_recs(env)
check('S4 앞 라이다 .30 → 도착 못 함 → 14', rc == 14 and not any(c[0] == 'grasp_tail' for c in calls) and sr and sr[0]['end'] == 'front', (rc, sr))

# S5: 보는 각 차 60°(축 30°), .40 m 앞 → 가까운 끝으로 가는 직선이 물품 옆을 지남
env, st, calls = env_nomap(30, start=(1.0, -0.40, math.pi / 2))
rc = env['pick_lying'](first_res(env))
sr = straight_recs(env)
check('S5 물품 지나는 직선 거부(첫 자리)', sr and not sr[0]['ok'] and '물품을 지남' in sr[0]['why'] and sr[0]['item_clear'] < .315, sr)

# S6
env, st, calls = make_env(shape=('cyl', (1.0, 0.0), 60, .02625, .133))
rc = env['pick_lying'](first_res(env))
check('S6 SEEN 있으면 plan(직선 기록 없음)', any(c[0] == 'plan' for c in calls) and not straight_recs(env), (rc, straight_recs(env)))


# S7: SEEN 있음, 두 자리 모두 plan 실패 → 첫 자리 직선
env, st, calls = make_env(shape=('cyl', (1.0, 0.0), 60, .02625, .133), plan_ok=(False, False))
L = dict(on=True, cnt={}, item_r=0.12, n=0, blocks=0, t=0.0, stamp=None, photos=0, tried=set())
env['LOWOBS'], env['lowobs_tick'], env['lowobs_blocked'] = L, (lambda: None), (lambda *x: 'clear')
rc = env['pick_lying'](first_res(env))
sr = straight_recs(env)
check('S7 지도 길 없음 → 직선 → grasp_tail', rc == 0 and any(c[0] == 'plan' for c in calls) and sr and sr[0]['ok'], (rc, sr))
check('S7 직선 기록에 쓸기 최소 ≥ .03', sr and sr[0]['sweep_min'] >= .03 and sr[0]['item_half'] == [.0665, .0262], sr)

# S8
import json  # noqa: E402
Mm = G['M']
ROOT = HERE.parents[4]
for r_, tag in (('20261211T095939', '2612110959'), ('20261211T100027', '2612111000')):
    if not (ROOT / f'artifacts/o4_run_20261211/reports/pick_{r_}.json').exists():   # 실물 기록이 없는 clone
        print(f'SKIP S8 실물 {r_} (artifacts 없음)'); continue
    m = json.load(open(ROOT / f'artifacts/demo_photos/launch_261211095930/cokefound_{tag}.json'))
    x0, y0, yaw0 = m['odom_xyyaw']
    d = json.load(open(ROOT / f'artifacts/o4_run_20261211/reports/pick_{r_}.json'))
    fl = [q for q in d['steps'] if isinstance(q, dict) and 'lying' in q][0]['lying']['flow']['steps'][0]
    sp = fl['spots'][0]
    cxy = (sp[0] + .328 * math.cos(sp[2]), sp[1] + .328 * math.sin(sp[2]))
    sw = Mm['straight_sweep_min']((x0, y0, yaw0), math.atan2(sp[1] - y0, sp[0] - x0), sp[:2], math.atan2(cxy[1] - sp[1], cxy[0] - sp[0]),
                                  cxy, sp[2], .0665, .02625)
    check(f'S8 실물 {r_} 쓸기 최소 {sw:.3f} ≥ .03', sw >= .03, sw)
sw180 = Mm['straight_sweep_min']((0.0, 0.0, math.pi), math.pi, (0.0, 0.0), 0.0, (.328, 0.0), 0.0, .0665, .02625)
check(f'S8 자리에서 180° 돌기 쓸기 최소 {sw180:.3f} < .03(뒤 모서리 .257)', sw180 < .03, sw180)
check('S8 차체 안에 물품 → −1', Mm['foot_item_dist'](0.0, 0.0, 0.0, (0.0, 0.0), 0.0, .0665, .02625) == -1.0)

# S9
txt = Path(os.environ['SS_O4']).read_text()
check('S9 main: 누운 물품 실행에도 SeenFloor', "if a.bin or (a.shape == 'measured' and a.orientation == 'lying'):" in txt and 'SEEN[0] = NS.SeenFloor()' in txt)

print('ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
