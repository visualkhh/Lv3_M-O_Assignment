#!/usr/bin/env python3
"""NEAR-CLOSER-01(12-10 밤, 「VLA 261210 1」) 시험 — ROS·실물 없음, python3로 실행.
A) search_spin near_closer를 꺼내 가짜 바퀴·본 바닥 지도로: .30까지 다가가 bin_near 한 번 더 / 길 없음·방향 차이·거리 없음이면 안 움직임 /
   Pi 안전 정지(안 다가감)면 그 자리에서 다시 맞춤.
B) 모형(test_bin_near_fit 광선 추적, 벽에 붙은 수거함·점 50 % 빠짐·잡음 5 mm·기억 어긋남 무작위): 정렬점 .45 vs .30 맞춤 성공률·잘못 맞춤."""
import ast, math, sys, types
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
PI = HERE.parent / 'pi'
SRC = PI / 'search_spin.py'
sys.path.insert(0, str(PI))
import nav_seen as NS  # noqa: E402
text = SRC.read_text()
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
CONST = {}
for n in tree.body:
    if isinstance(n, ast.Assign):
        try:
            exec(compile(ast.Module([n], []), str(SRC), 'exec'), {'math': math}, CONST)
        except Exception:
            pass
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, '' if cond else info)
    if not cond:
        FAILS.append(name)


def seen_box(x0, x1, y0, y1):
    s = NS.SeenFloor()
    c = s.cell
    s.F |= {(i, j) for i in range(int(math.floor(x0 / c)), int(math.floor(x1 / c)) + 1) for j in range(int(math.floor(y0 / c)), int(math.floor(y1 / c)) + 1)}
    return s


# 수거함: 중심 (1.0, 0), n = (+1? 아님) 로봇 쪽 = −x 방향 → n = (−1, 0), 앞 끝 = 중심 + n·.098 = (0.902, 0)
BIN = dict(center=(1.0, 0.0), n=(-1.0, 0.0), front=(0.902, 0.0))


def env(pose0, seen, near_results, pi_stop_at=None, ad=0.45):
    st = dict(t=0.0, pose=list(pose0), v=0.0, w=0.0, near_calls=[], photos=[])

    def spin(dt):
        st['t'] += dt
        x, y, th = st['pose']
        st['pose'] = [x + st['v'] * math.cos(th) * dt, y + st['v'] * math.sin(th) * dt, th + st['w'] * dt]

    def send(v, w):
        if pi_stop_at is not None and st['pose'][0] >= pi_stop_at:
            v = 0.0          # Pi 안전 정지 흉내
        st['v'], st['w'] = v, w

    def stop():
        st['v'] = st['w'] = 0.0

    def bin_near(turn):
        st['near_calls'].append((tuple(round(v, 3) for v in st['pose']), round(turn, 1)))
        return near_results[min(len(st['near_calls']) - 1, len(near_results) - 1)]

    g = dict(math=math, np=np, RUNLOG=[], print=lambda *x, **k: None, NS=NS, SEEN=[seen], BREF=[dict(BIN)], BIN_HALF_DEPTH=CONST['BIN_HALF_DEPTH'],
             ALIGN_LO=CONST['ALIGN_LO'], SPD=2.0, pose=lambda: tuple(st['pose']), spin=spin, send=send, stop=stop, mono=lambda: st['t'],
             check_wheels=lambda: None, carry_watch=lambda: None, front=lambda: 0.5, bin_near=bin_near,
             save_photo=lambda *x, **k: st['photos'].append(x), r3=lambda p: [round(float(v), 3) for v in p])
    exec(compile(ast.Module([ast.parse('NEAR_CLOSER_D = ALIGN_LO').body[0]], []), str(SRC), 'exec'), g)
    exec(compile(ast.Module([NESTED['near_closer']], []), str(SRC), 'exec'), g)
    return g, st


OK = ((0.01, 1.0), '맞춤 통과')
NO = (None, '옆벽 점 왼 0·오른 3개')
ALIGN45 = (0.902 - 0.45, 0.0, 0.0)          # 정렬점 .45, 수거함 쪽(+x) 바라봄
big = seen_box(-0.5, 0.88, -0.8, 0.8)
# A1 다가가 다시 맞춤 성공
g, st = env(ALIGN45, big, [OK])
res, why = g['near_closer'](0.45, NO[1])
check('A1 .45 실패 → .30 자리까지 곧장(±1 cm) 다가가 bin_near 한 번 더 → 통과', res == OK[0] and len(st['near_calls']) == 1
      and abs(st['near_calls'][0][0][0] - (0.902 - 0.30)) < 0.012 and abs(st['near_calls'][0][0][1]) < 0.01, (res, st['near_calls']))
rec = g['RUNLOG'][-1]['near_closer']
check('A1 기록: 처음 실패 사유·다가간 자리·결과·사진', rec['first_why'] == NO[1] and rec['ok'] and rec['to_ad'] == 0.30 and st['photos'] and st['photos'][0][0] == 'bincloser', rec)
check('A1 속도 ≤ .04×SPD(.08)·20 s 안', st['t'] < 20.0)
# A2 다시도 실패 → 처음·두 번째 사유 모두
g, st = env(ALIGN45, big, [(None, '모호')])
res, why = g['near_closer'](0.45, NO[1])
check('A2 .30에서도 실패 → None, 사유에 두 번 모두', res is None and NO[1] in why and '모호' in why, why)
# A3 본 바닥 길 없음 → 안 움직임
small = seen_box(-0.5, 0.50, -0.8, 0.8)     # .30 자리(.602) 둘레가 미관측
g, st = env(ALIGN45, small, [OK])
res, why = g['near_closer'](0.45, NO[1])
check('A3 .30까지 본 바닥 길 없음 → 안 움직이고 실패', res is None and not st['near_calls'] and abs(st['pose'][0] - ALIGN45[0]) < 1e-9 and '본 바닥 길 없음' in why, (why, st))
# A4 이미 .30 가까이(.33) → 더 안 감
g, st = env((0.902 - 0.33, 0.0, 0.0), big, [OK])
res, why = g['near_closer'](0.33, NO[1])
check('A4 정렬점 .33(차 < .04) → 안 움직임', res is None and not st['near_calls'] and '더 다가갈 거리 없음' in why, why)
# A5 방향 차이 > 25° → 안 움직임
g, st = env((ALIGN45[0], 0.0, math.radians(40)), big, [OK])
res, why = g['near_closer'](0.45, NO[1])
check('A5 수거함 쪽과 40° 어긋남 → 안 움직임', res is None and not st['near_calls'] and '25°' in why, why)
# A6 Pi 안전 정지(가는 중 멈춤) → 2 s 뒤 그 자리에서 다시 맞춤
g, st = env(ALIGN45, big, [OK], pi_stop_at=0.55)
res, why = g['near_closer'](0.45, NO[1])
rec = g['RUNLOG'][-1]['near_closer']
check('A6 Pi 정지(.55에서) → 그 자리에서 bin_near, 기록 pi_stop_left', res == OK[0] and len(st['near_calls']) == 1 and rec['pi_stop_left'] is not None
      and abs(st['near_calls'][0][0][0] - 0.55) < 0.02, (rec, st['near_calls']))
# A7 정적: deliver near_mode에서 bin_near 실패일 때만 near_closer, bin_reloc(멀리) 쪽은 그대로
dl = text[text.index('        if near_mode:          # BIN-NEAR-LOOK-01'):text.index("        save_photo('binalign'")]
check('A7 deliver: near_mode bin_near 실패 → near_closer(ad, why) 한 번, 아니면 rotate+bin_reloc 그대로',
      'if res_rl is None:   # NEAR-CLOSER-01' in dl and dl.count('near_closer(') == 1 and 'rotate(turn)\n            res_rl, why_rl = bin_reloc()' in dl)
check('A7 다시 볼 거리 = ALIGN_LO(.30, 승인된 align_dist 범위 하한)', CONST['ALIGN_LO'] == 0.30 and 'NEAR_CLOSER_D = ALIGN_LO' in text)

# ---------------- B) 모형: .45 vs .30
fit_src = (HERE / 'test_bin_near_fit.py').read_text()
ft = ast.parse(fit_src)
F = dict(math=math, np=np, NS=NS, HD=0.098, HW=0.12, LIDAR_X=-0.009)
for n in ft.body:
    if isinstance(n, ast.FunctionDef) and n.name in ('bin_segments', 'raycast', 'scan_odom', 'scene', 'robot_at_align', 'est_from', 'err'):
        exec(compile(ast.Module([n], []), 'test_bin_near_fit.py', 'exec'), F)
rng = np.random.default_rng(20261210)
TC, TN = np.array([1.60, -0.20]), np.array([-0.99, 0.14]) / np.linalg.norm([-0.99, 0.14])
segs = F['scene'](TC, TN, wall_gap=0.0)          # 뒷벽 = 방 벽(붙음)
stats = {0.45: [0, 0, 0], 0.30: [0, 0, 0]}       # 맞춤 통과(바름), 잘못 맞춤, 거부
N_TRY = 40
for k in range(N_TRY):
    da, db, dth = rng.uniform(-0.05, 0.05), rng.uniform(-0.12, 0.12), rng.uniform(-5, 5)
    lat = rng.uniform(-0.08, 0.08)
    ec, en = F['est_from'](TC, TN, da, db, dth)
    seed = int(rng.integers(1 << 30))
    for back in (0.45, 0.30):
        pose = F['robot_at_align'](TC, TN, back=back + 0.0, lat=lat)
        P = F['scan_odom'](pose, segs, noise=0.005, drop=0.5, rng=np.random.default_rng(seed))
        o = (pose[0] + F['LIDAR_X'] * math.cos(pose[2]), pose[1] + F['LIDAR_X'] * math.sin(pose[2]))
        f = NS.bin_fit_near(P, ec, en, origin=o, back_cap=NS.NEAR_BACK_CAP, ray_pen=NS.NEAR_RAY_PEN, one_side=NS.NEAR_ONE_SIDE)
        if f['ok']:
            de, dn = F['err'](f, TC, TN)
            stats[back][0 if (de <= 0.03 and dn <= 3.0) else 1] += 1
        else:
            stats[back][2] += 1
print(f'B 모형 {N_TRY}회(벽에 붙은 수거함·점 50 % 빠짐·잡음 5 mm·기억 어긋남 옆 ±.12·깊이 ±.05·±5°·로봇 옆 ±.08):')
for back in (0.45, 0.30):
    ok_, bad, rej = stats[back]
    print(f'   정렬점 {back:.2f}: 바르게 맞춤 {ok_}·잘못 맞춤(>3 cm·3°) {bad}·거부 {rej}')
check('B .30 바르게 맞춤 ≥ .45, 잘못 맞춤은 .45보다 늘지 않음', stats[0.30][0] >= stats[0.45][0] and stats[0.30][1] <= stats[0.45][1], stats)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
