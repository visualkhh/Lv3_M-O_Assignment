#!/usr/bin/env python3
"""search_spin.py 12-08 수정 논리 시험(ROS·실물 없음). main() 안의 중첩 함수를 ast로 꺼내 가짜 의존성과 함께 실행한다.
시험: Turn 누적(±180° 넘김), confirm 5/10 기준·그리퍼 자리 허용, face_center, rear_gap, sweep_gap, search_cont(한 장 보이면 멈춰 확인·건너뛰기).
"""
import ast, math, sys, types
from pathlib import Path
import numpy as np

SRC = Path(__file__).resolve().parents[1] / 'pi' / 'search_spin.py'
tree = ast.parse(SRC.read_text())
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
CONST = {}
for n in tree.body:   # 모듈 상수(FOOT 등)
    if isinstance(n, ast.Assign) and all(isinstance(t, ast.Name) and t.id.isupper() for t in n.targets):
        try:
            exec(compile(ast.Module([n], []), str(SRC), 'exec'), {'np': np, 'math': math}, CONST)
        except Exception:
            pass


def ns_with(names, **env):
    g = dict(math=math, np=np, RUNLOG=[], CARRY=[None], TRAIL=[None], time=types.SimpleNamespace(monotonic=env.pop('monotonic', lambda: 0.0)), **CONST)
    g.update(env)
    for nm in names:
        for _k, _v in (('mono', lambda _e=g: _e['time'].monotonic()), ('guard_check', lambda: None), ('guard_tick', lambda: None), ('GATHER', [False]), ('LO_PTS', 250), ('YOLO', [None]), ('LAST_C', [None]), ('GATHER_C', [[]])):   # 12-10 16시 --guard·mono·확인 중 쉼
            g.setdefault(_k, _v)
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    return g


class Abort(Exception):
    pass


FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


# 1) Turn: 10°씩 돌며 yaw는 ±π로 감김
for sign in (1, -1):
    yaw = [0.3]
    g = ns_with(['Turn'], pose=lambda: (0, 0, yaw[0]))
    tr = g['Turn']()
    for _ in range(36):
        yaw[0] = math.remainder(yaw[0] + sign * math.radians(10), 2 * math.pi)
        d = tr.done()
    check(f'Turn {"왼" if sign > 0 else "오른"}쪽 360° 누적', abs(d - sign * 2 * math.pi) < 1e-9, f'{math.degrees(d):.1f}°')

# 2) confirm
def frames(hit_idx, xy=(1.0, 0.0), extra_rej=None):
    out = []
    for i in range(10):
        f = dict(cam_xy=(0.0, 0.0), candidates=[], rejected=[])
        if i in hit_idx:
            f['candidates'].append(dict(xy=(xy[0] + 0.005 * (i % 3), xy[1]), dist=0.5))
        if extra_rej and i in extra_rej:
            f['rejected'].append(dict(xy=xy, dist=0.4, why=['그리퍼 자리']))
        out.append(f)
    return out

for need, hits, want in ((5, range(5), True), (5, range(4), False), (8, range(7), False), (5, [0, 2, 4, 6, 9], True)):
    fr = frames(list(hits))
    g = ns_with(['confirm'], gather=lambda kind, n=10, done=None: fr, a=types.SimpleNamespace(confirm_need=need))
    res, why, _ = g['confirm']('item')
    check(f'confirm 필요 {need}, 같은 자리 {len(list(hits))}장', bool(res) == want, why)
fr = frames([0, 1], extra_rej=range(2, 8))
g = ns_with(['confirm'], gather=lambda kind, n=10, done=None: fr, a=types.SimpleNamespace(confirm_need=5))
check('confirm 그리퍼 자리 불허(기본)', g['confirm']('item', near=(1.0, 0.0))[0] is None)
res, why, _ = g['confirm']('item', near=(1.0, 0.0), allow_grip_zone=True)
check('confirm 그리퍼 자리 허용(near 8 cm)', bool(res), why)
res, why, _ = g['confirm']('item', near=(1.5, 0.0), allow_grip_zone=True)
check('confirm 그리퍼 자리 허용이어도 near 밖은 불허', res is None, why)

# 3) face_center: 중첩(pick 안) 함수 → pick 본문에서 꺼냄
pick = NESTED['pick']
fc = next(n for n in ast.walk(pick) if isinstance(n, ast.FunctionDef) and n.name == 'face_center')
g = dict(np=np, math=math, a=types.SimpleNamespace(item='coke250'), **CONST)
exec(compile(ast.Module([fc], []), str(SRC), 'exec'), g)
t2 = g['face_center']((1.0, 0.0), [dict(cam_xy=(0.0, 0.0))])
want = CONST['ITEM_HALF_DEPTH']['coke250'] * CONST['NEAR_FACE_K']
check('face_center 카메라 반대쪽으로 반지름×.8', abs(t2[0] - 1.0 - want) < 1e-9 and abs(t2[1]) < 1e-9, f'{(t2[0] - 1) * 100:.2f} cm')

# 4) rear_gap
FOOT = CONST['FOOT']
for pts, want in (([(FOOT[0] - 0.20, 0.0)], 0.20), ([(FOOT[0] - 0.40, 0.0)], float('inf')), ([(FOOT[0] - 0.1, 0.30)], float('inf')),
                  ([(0.5, 0.0), (-0.1, 0.0)], float('inf'))):
    X = np.array([p[0] for p in pts]); Y = np.array([p[1] for p in pts])
    g = ns_with(['rear_gap'], scan_xy=lambda X=X, Y=Y: (X, Y))
    got = g['rear_gap'](0.25)
    check(f'rear_gap 점 {pts}', (got == want) if want == float('inf') else abs(got - want) < 1e-9, f'{got}')

# 5) sweep_gap: 앞 .28 m 점, 팔 점 없음
X = np.array([0.28]); Y = np.array([0.0])
g = ns_with(['sweep_gap'], scan_xy=lambda: (X, Y), arm_xy=lambda: [])
g90 = g['sweep_gap'](90)[0]; g180 = g['sweep_gap'](180)[0]
check('sweep_gap 앞 .28 m: 90° 여유 ≥ .03', g90 >= 0.03, f'{g90:.3f}')
check('sweep_gap 앞 .28 m: 180° 여유 < .03', g180 < 0.03, f'{g180:.3f}')

# 6) search_cont: 가짜 시계·odom. 한 장에만 후보(200°) → 멈추고 confirm. 첫 의심(90°)은 confirm 실패 → 건너뛰고 계속.
clock = [0.0]; yaw = [0.0]; wz = [0.0]; log = []
def spin(dt):
    clock[0] += dt; yaw[0] = math.remainder(yaw[0] + wz[0] * dt, 2 * math.pi)
def send(v, w):
    wz[0] = w
def stop():
    wz[0] = 0.0; log.append(('stop', round(math.degrees(acc_yaw[0]))))
acc_yaw = [0.0]; prev = [0.0]
def pose():
    acc_yaw[0] += math.remainder(yaw[0] - prev[0], 2 * math.pi); prev[0] = yaw[0]
    return (0.0, 0.0, yaw[0])
frame_no = [0]
def one_frame(last):
    frame_no[0] += 1
    d = math.degrees(acc_yaw[0]) % 360
    cands = []
    if 89 <= d < 91.5:
        cands = [dict(xy=(0.0, 0.6), dist=0.6, width=.05, top=.13)]       # 가짜(다시 보면 없음)
    if 199 <= d < 201.5:
        cands = [dict(xy=(-0.5, -0.2), dist=0.55, width=.05, top=.13)]    # 진짜(한 장만 보임)
    return dict(candidates=cands, cam_xy=(0, 0)), frame_no[0]
confirms = []; PHOTOS = []
def confirm(kind, **kw):
    d = math.degrees(acc_yaw[0]) % 360
    confirms.append(round(d))
    if 195 <= d <= 206:
        return [dict(ok=True)], '6/10장', []
    return None, '10장 중 같은 자리 1장(필요 5)', []
CUT_ENV = dict(S=dict(info=types.SimpleNamespace(width=640, height=360)),
               OAR=types.SimpleNamespace(WIDTH_MIN=0.025, WIDTH_MAX=0.24, R_MIN=0.35, R_MAX=0.90, TOP_MAX=0.168))
g = ns_with(['search_cont', 'Turn', 'cut_suspect'], monotonic=lambda: clock[0], spin=spin, send=send, stop=stop, pose=pose, check=lambda: None,
            cut_look=lambda *x, **k: (_ for _ in ()).throw(AssertionError('잘린 의심 없음인데 cut_look 호출')), **CUT_ENV,
            guard_turn=lambda r, d: None, with_limits=lambda k, fn: fn(), one_frame=one_frame, confirm=confirm,
            forward=lambda d: True, front=lambda: 2.0, a=types.SimpleNamespace(rounds=2, search_wz=0.15, fwd=0.3, search_turn_deg=400.0), print=lambda *x, **k: None,
            save_photo=lambda *x, **k: PHOTOS.append(x[0]), target_of=lambda r: None)
r = g['search_cont']('item')
check('search_cont 한 장 보이면 멈춰 확인 → 200°에서 찾음', r is not None and len(confirms) == 2 and 195 <= confirms[-1] <= 206, f'confirm 각도 {confirms}')
check('search_cont 회전은 연속(멈춤은 의심 때만)', len([x for x in log if x[0] == 'stop']) == len(confirms), f'{log}')
check('search_cont 사진: 의심·거절·의심·찾음', PHOTOS == ['suspect', 'reject', 'suspect', 'found'], PHOTOS)

# 6b) 12-10 밤 잘린 의심: 후보는 없고 위 가장자리에만 걸린 덩어리(300°) → 멈추고 cut_look. 오른 가장자리(250°)·너무 큰 꼭대기(280°)는 무시.
clock[0] = 0.0; yaw[0] = 0.0; wz[0] = 0.0; log.clear(); acc_yaw[0] = 0.0; prev[0] = 0.0; frame_no[0] = 0
CUTS = []
def one_frame_cut(last):
    frame_no[0] += 1
    d = math.degrees(acc_yaw[0]) % 360
    rej = []
    if 249 <= d < 251.5:
        rej = [dict(xy=(0.3, 0.3), dist=0.7, width=.06, top=.11, roi=(600, 0, 40, 80), why=['화면 가장자리에 걸림'])]       # 오른쪽에도 닿음 → 아님
    if 279 <= d < 281.5:
        rej = [dict(xy=(0.4, 0.3), dist=0.7, width=.06, top=.20, roi=(300, 0, 40, 80), why=['화면 가장자리에 걸림', '높이'])]  # 꼭대기 .20 > .168 → 아님
    if 299 <= d < 301.5:
        rej = [dict(xy=(0.5, -0.4), dist=0.75, width=.07, top=.11, roi=(300, 0, 46, 70), why=['화면 가장자리에 걸림'])]       # 잘린 의심
    return dict(candidates=[], rejected=rej, cam_xy=(0, 0)), frame_no[0]
def cut_look(kind, c0, avoid, deg):
    CUTS.append(round(deg)); return [dict(ok=True)], '7/10장'
g = ns_with(['search_cont', 'Turn', 'cut_suspect'], monotonic=lambda: clock[0], spin=spin, send=send, stop=stop, pose=pose, check=lambda: None,
            cut_look=cut_look, **CUT_ENV, guard_turn=lambda r, d: None, with_limits=lambda k, fn: fn(), one_frame=one_frame_cut, confirm=confirm,
            forward=lambda d: True, front=lambda: 2.0, a=types.SimpleNamespace(rounds=1, search_wz=0.15, fwd=0.3, search_turn_deg=400.0), print=lambda *x, **k: None,
            save_photo=lambda *x, **k: None, target_of=lambda r: None)
r = g['search_cont']('item')
check('search_cont 잘린 의심(위 가장자리만) → 멈추고 카메라 들어 확인 → 찾음, 오른 가장자리·큰 꼭대기는 무시', r is not None and len(CUTS) == 1 and 295 <= CUTS[0] <= 306, CUTS)
clock[0] = 0.0; yaw[0] = 0.0; wz[0] = 0.0; acc_yaw[0] = 0.0; prev[0] = 0.0; CUTS.clear()
r = g['search_cont']('bin')
check('search_cont 수거함 찾기는 잘린 의심 안 씀', r is None and CUTS == [], CUTS)

# 7) save_photo: 폴더(CURRENT)·이름 규칙·같은 분 _2·컬러 BGR·깊이 16비트·메타, 디스크 부족이면 안 씀
import tempfile, os, json as _json
from types import SimpleNamespace as NS
import cv2
tmp = tempfile.mkdtemp(prefix='p3photo-')
os.makedirs(os.path.join(tmp, 'photos', 'launch_x')); open(os.path.join(tmp, 'photos', 'CURRENT'), 'w').write(os.path.join(tmp, 'photos', 'launch_x'))
rgb = np.zeros((4, 5, 3), np.uint8); rgb[..., 0] = 200          # 빨강(rgb8)
dep = (np.arange(20, dtype=np.uint16).reshape(4, 5) * 100)
hdr = NS(stamp=NS(sec=1, nanosec=0))
col = NS(height=4, width=5, step=15, encoding='rgb8', data=rgb.tobytes(), header=hdr)
dm = NS(height=4, width=5, step=10, encoding='16UC1', data=dep.tobytes(), header=hdr)
S = dict(color=[col], depth=[dm], info=NS(k=[1.0] * 9), odom=1, js=NS(name=['joint1'], position=[0.1]))
RL = []
g = dict(math=math, np=np, os=os, json=_json, time=__import__('time'), RUNLOG=RL, S=S, spin=lambda t: None,
         stamp_s=lambda m: 1.0, pose=lambda: (0.1, 0.2, 0.3), PHOTO_N=[0], RUN_ID=['20261210T120000'], PHOTO_SLOW_S=1.0,
         PHOTO_CARRY_TAGS=('carry', 'carrywp', 'blocked', 'binalign', 'binputback', 'bindrop'),
         a=NS(no_photo=False, item='coke250', orientation='standing', photo_dir=None),
         PHOTO_ROOT=os.path.join(tmp, 'photos'), PHOTO_MIN_FREE_MB=1, ITEM_SHORT={'coke250': 'coke'}, print=lambda *x, **k: None)
for nm in ('photo_dir', 'save_photo'):
    for _k, _v in (('mono', lambda _e=g: _e['time'].monotonic()), ('guard_check', lambda: None), ('guard_tick', lambda: None), ('GATHER', [False]), ('LO_PTS', 250), ('YOLO', [None]), ('LAST_C', [None]), ('GATHER_C', [[]])):   # 12-10 16시 --guard·mono·확인 중 쉼
        g.setdefault(_k, _v)
    exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
n1 = g['save_photo']('suspect', 'item', dict(x=1)); n2 = g['save_photo']('suspect', 'item')
d = os.path.join(tmp, 'photos', 'launch_x')
check('save_photo 이름 coke<동작>_YYMMDDHHMM', bool(n1) and n1.startswith('cokesuspect_') and len(n1.split('_')[1]) == 10, n1)
check('save_photo 같은 분이면 _2', n2 == n1 + '_2', n2)
im = cv2.imread(os.path.join(d, n1 + '.jpg')); de = cv2.imread(os.path.join(d, n1 + '_depth.png'), cv2.IMREAD_UNCHANGED)
check('save_photo 컬러 rgb8→BGR 저장(빨강)', im is not None and im[..., 2].mean() > 150 and im[..., 0].mean() < 60)
check('save_photo 깊이 16비트 그대로', de is not None and de.dtype == np.uint16 and int(de[3, 4]) == 1900)
mj = _json.load(open(os.path.join(d, n1 + '.json')))
check('save_photo 메타(tag·odom·관절)', mj['tag'] == 'suspect' and mj['odom_xyyaw'] == [0.1, 0.2, 0.3] and mj['joints'] == {'joint1': 0.1})
check('save_photo 메타 run(RUNLOG·화면 글과 같은 run id, 12-10)', mj.get('run') == '20261210T120000', mj.get('run'))
check('save_photo 걸린 시간: 메타 save_s_before_meta·RUNLOG save_s(Lv3 P1)', isinstance(mj.get('save_s_before_meta'), float)
      and all('save_s' in x for x in RL if 'photo' in x), [x for x in RL if 'photo' in x][:1])
_real_time = g['time']; _tk = [0.0]
def _slow_mono():
    _tk[0] += 0.7; return _tk[0]
g['time'] = NS(monotonic=_slow_mono, strftime=_real_time.strftime)
n0 = len(RL)
g['save_photo']('carrywp', 'item')
g['save_photo']('suspect', 'item')
warn = [x for x in RL[n0:] if 'photo_slow_warning' in x]
check('save_photo 든 채 사진(carrywp) 1 s 넘으면 RUNLOG 경고, 든 채 아닌 사진(suspect)은 경고 없음', len(warn) == 1 and warn[0]['photo_slow_warning']['tag'] == 'carrywp', warn)
g['time'] = _real_time
g['PHOTO_MIN_FREE_MB'] = 10 ** 9
check('save_photo 디스크 부족 → 저장 안 함', g['save_photo']('pick') is None)
g['a'] = NS(no_photo=True, item='coke250', orientation='standing'); g['PHOTO_MIN_FREE_MB'] = 1
check('save_photo --no-photo', g['save_photo']('pick') is None)

# 8) hold_wait (Lv3 H1~H3): 전류 초과·60 s·js 끊김 Abort(내려놓기 없음)·effort 없음 20 s·시작/끝 사진
clock = [0.0]; cur = [300.0]; jsdead = [None]; EFF = [True]; SHOTS = []
def spin2(dt):
    clock[0] += dt
    if jsdead[0] is None or clock[0] < jsdead[0]:
        Sh['t']['js'] = clock[0]
Sh = dict(t={'js': 0.0})
def mk():
    g = dict(math=math, sys=sys, time=NS(monotonic=lambda: clock[0]), RUNLOG=[], EFFORT_OK=[True], spin=spin2, S=Sh, Abort=Abort,
             effort_ma=lambda: [cur[0], 100.0, 100.0, 50.0] if EFF[0] else None, a=NS(hold_max=60.0, hold_ma=850.0),
             save_photo=lambda tag, kind, extra=None: SHOTS.append((tag, extra)), print=lambda *x, **k: None)
    exec(compile(ast.Module([NESTED['hold_wait']], []), str(SRC), 'exec'), g)
    return g
g = mk(); g['hold_wait'](); r = g['RUNLOG'][-1]
check('hold_wait 60 s 지나면 끝', r['hold_end'] == 'timeout' and 59.9 <= r['hold_s'] <= 60.3, r)
check('hold_wait H3 시작·끝 사진에 최대 전류·js 나이', [t for t, _ in SHOTS] == ['pick', 'pickend'] and SHOTS[0][1]['peak_ma'] == 300 and 'js_age_s' in SHOTS[1][1], SHOTS)
clock[0] = 0; cur[0] = 900.0; g = mk(); g['hold_wait'](); r = g['RUNLOG'][-1]
check('hold_wait 전류 900 > 850 → 바로 끝', r['hold_end'].startswith('current') and r['hold_s'] <= 0.3, r)
clock[0] = 0; cur[0] = 300.0; jsdead[0] = 5.0; SHOTS = []; g = mk()
try:
    g['hold_wait'](); got = 'no abort'
except Abort as e:
    got = str(e)
r = g['RUNLOG'][-1]
check('hold_wait H1 js 1 s 끊김 → Abort, 내려놓기 없음(끝 사진 없음)', 'joint_states' in got and r['hold_end'] == 'js_lost' and [t for t, _ in SHOTS] == ['pick'], (got, r))
clock[0] = 0; jsdead[0] = None; EFF[0] = False; g = mk(); g['hold_wait'](); r = g['RUNLOG'][-1]
check('hold_wait H2 effort 없음 → 상한 20 s', r['hold_max_s'] == 20.0 and r['hold_end'] == 'timeout' and 19.9 <= r['hold_s'] <= 20.3, r)

# ── Lv3 MEAS-GRIP-01 (1) 12-09: 고정 A표(SHA)·구간 보간·환산 불가 fail-closed·B 11회 회귀 ──
import hashlib, json, tempfile
for n in tree.body:   # 묶음 대입 상수(GRIP_OPEN, GRIP_CLOSED / GAP_OPEN, GAP_CLOSED 등)도 CONST에
    if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Tuple) and all(isinstance(e, ast.Name) and e.id.isupper() for e in n.targets[0].elts):
        exec(compile(ast.Module([n], []), str(SRC), 'exec'), {}, CONST)
GT = dict(math=math, json=json, hashlib=hashlib, Path=Path, **CONST)
for n in tree.body:
    if isinstance(n, ast.FunctionDef) and n.name in ('load_grip_table', 'table_gap'):
        exec(compile(ast.Module([n], []), str(SRC), 'exec'), GT)
TAB_PATH = SRC.with_name(CONST['GRIP_TABLE_FILE'])
tab = GT['load_grip_table'](TAB_PATH)
check('A표 SHA 대조 통과·8점', len(tab) == 8 and hashlib.sha256(TAB_PATH.read_bytes()).hexdigest() == CONST['GRIP_TABLE_SHA256'], len(tab))
raw = json.loads(TAB_PATH.read_text())
with tempfile.TemporaryDirectory() as d:
    q = Path(d) / 'x.json'
    bad = dict(raw); bad['points'] = [list(x) for x in raw['points']]; bad['points'][3][1] += 0.1
    q.write_text(json.dumps(bad))
    try:
        GT['load_grip_table'](q); got = 'loaded'
    except ValueError as e:
        got = str(e)
    check('A표 내용 바뀌면 SHA 불일치로 거부', 'SHA' in got, got)
    nm = dict(raw); nm['points'] = [list(x) for x in raw['points']]; nm['points'][4][1] = 30.0
    q.write_text(json.dumps(nm)); sha = hashlib.sha256(q.read_bytes()).hexdigest()
    try:
        GT['load_grip_table'](q, sha); got = 'loaded'
    except ValueError as e:
        got = str(e)
    check('단조 증가 아니면(SHA 맞아도) 거부', '단조' in got, got)
tg = GT['table_gap']
VG = CONST['GRIP_TABLE_VALID_G']
check('표 점에서 그대로([-.010, .018] 안의 7점), 끝 점 .01803은 범위 밖이라 None',
      all(abs(tg(tab, g) - t) < 1e-12 for g, t in tab if VG[0] <= g <= VG[1]) and tg(tab, tab[-1][0]) is None, tab[-1])
check('구간 선형 보간(-.004 → 30.5 mm 근처)', abs(tg(tab, -0.004) * 1000 - (27.0 + (-0.004 + 0.00598) / 0.004 * 7.0)) < 0.01, tg(tab, -0.004))
check('범위 밖·None·nan → None(환산 불가)', all(tg(tab, g) is None for g in (-0.0101, -0.009995, 0.0181, None, float('nan'))) and tg(None, 0.0) is None,
      [tg(tab, g) for g in (-0.0101, -0.009995, 0.0181)])
# B 11회(12-09 실측, 정정 반영 실제 폭): (이름, 실제 폭 m, 기록된 접촉 여부, 멈춘 g) → 지금 search_spin 판정 = 접촉 ∧ A표 간격 ∈ [폭-6, 폭+2]
B11 = [('cyl30 가운데', .030, True, -0.00559), ('cyl30 끝', .030, True, -0.00596), ('cyl30 뿌리', .030, True, -0.00541),
       ('뚜껑30', .030, True, -0.00407), ('페트하단57', .057, True, 0.00693),
       ('rect30 끝', .030, True, -0.00548), ('rect30 뿌리', .030, True, -0.00518), ('rect30 가운데', .030, True, -0.00513),
       ('캔 가운데', .0525, False, 0.00458), ('캔 끝', .0525, False, 0.00467), ('캔 뿌리', .0525, True, 0.00614)]
old = lambda g: CONST['GAP_CLOSED'] + (g - CONST['GRIP_CLOSED']) / (CONST['GRIP_OPEN'] - CONST['GRIP_CLOSED']) * (CONST['GAP_OPEN'] - CONST['GAP_CLOSED'])
win = lambda w, gap: w - 0.006 <= gap <= w + 0.002
new_held = [c and win(w, tg(tab, g)) for _, w, c, g in B11]
old_held = [c and win(w, old(g)) for _, w, c, g in B11]
check('B11 회귀: A표 창 안 11/11(접촉 무관 창만)', all(win(w, tg(tab, g)) for _, w, c, g in B11))
check('B11 회귀: 판정(접촉∧창) A표 9/11, 캔 가운데·끝은 timeout이라 그대로 안 잡음(제안 2 보류)',
      new_held == [True] * 8 + [False, False, True], new_held)
check('B11 회귀: 옛 2점 직선은 페트 57을 못 잡음 판정(8/11) → A표로 바뀐 것은 페트 1건',
      old_held == [True] * 4 + [False] + [True] * 3 + [False, False, True], old_held)
# grip_close_g3 전체(가짜 그리퍼): 30 mm 블록처럼 -.0056에서 멈춤 → 접촉·A표 27.7 mm·잡음 / 표 범위 밖 멈춤 → None
def run_g3(stop_g, width, start=0.018):
    clk = [0.0]; st = dict(g=start, tgt=None); pubs = []
    def spin(dt):
        clk[0] += dt
        if st['tgt'] is not None:
            goal = max(st['tgt'], stop_g)
            st['g'] = goal if abs(st['g'] - goal) < 0.0006 else st['g'] + math.copysign(0.0006, goal - st['g'])
    class P:
        def publish(self, m):
            pubs.append(m); st['tgt'] = m['points'][0]['positions'][0]
    env = dict(grip_pub=P(), spin=spin, logical_now=lambda: (None, st['g']), dmsg=lambda s: s,
               JointTrajectory=lambda **k: k, JointTrajectoryPoint=lambda **k: k,
               monotonic=lambda: clk[0], grip_table=tab, table_gap=tg, print=lambda *x, **k: None)
    g = ns_with(['gap_to_joint', 'joint_to_gap', 'grip_close_g3'], **env)
    g['time'] = types.SimpleNamespace(monotonic=lambda: clk[0])
    return g['grip_close_g3'](width), g['RUNLOG'][-1]
ok, r = run_g3(-0.0056, 0.030)
check('grip_close_g3 30 mm: 접촉·A표 간격·잡음, 옛 직선 함께 기록', ok is True and r['contact'] and abs(r['gap_mm'] - 27.7) <= 0.2 and r['gap_basis'] == 'gripper_tip_table_v1.json' and r['gap_old_line_mm'] is not None, r)
ok, r = run_g3(0.0185, 0.070)
check('grip_close_g3 표 범위 밖(.0185) → 환산 불가 None(잡음 아님)', ok is None and r['gap_mm'] is None and r['held'] is None, r)
check('닫기 목표는 옛 2점 직선 그대로(30 mm → -.0084)', abs(ns_with(['gap_to_joint'])['gap_to_joint'](0.020) - (-0.0084)) < 0.0001)

# 12-10 Lv3 d98dcc20 조건: 마지막 카메라 측정 뒤 이동 > .20 m면 14(팔 안 내림)
_g = dict(CONST)
exec(compile(ast.Module([next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'final_move_ok')], []), str(SRC), 'exec'), _g)
check('final_move_ok: 이동 .21 m면 거부(14), .12 m·.20 m는 통과', CONST.get('FINAL_MOVE_MAX') == 0.20 and _g['final_move_ok'](0.21) is False
      and _g['final_move_ok'](0.12) is True and _g['final_move_ok'](0.20) is True)
# 12-10 카메라 기울기 보정: 4.35° 회전, 단위 행렬이면 광학 y·z만 돈다
_g2 = dict(CONST, np=np, math=math)
exec(compile(ast.Module([next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'cam_fix')], []), str(SRC), 'exec'), _g2)
_R = np.array(_g2['cam_fix'](np.eye(4)))
check('cam_fix: 4.35° x축 회전·위치 그대로', CONST.get('CAM_PITCH_FIX_DEG') == 4.35 and abs(math.degrees(math.atan2(_R[2, 1], _R[1, 1])) - 4.35) < 1e-6
      and np.allclose(_R[:3, 3], 0) and np.allclose(_R[0], [1, 0, 0, 0]))
# Lv3 6a74af3b S1·S2: 같은 phi IK 없으면 보정 0, 차이 .031 m면 보정 0
_g3 = dict(CONST, np=np, math=math)
exec(compile(ast.Module([next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'sag_aim')], []), str(SRC), 'exec'), _g3)
_calls = []
def _ikp(x, y, z, phi):
    _calls.append(phi); return [0.0, 0.5, 0.0, 0.2]
j1, _ = _g3['sag_aim']((0.303, 0.006, 0.021), (0.294, 0.006), 0.75, lambda *k: None)
j2, _ = _g3['sag_aim']((0.303, 0.006, 0.021), (0.272, 0.006), 0.75, _ikp)
j3, _ = _g3['sag_aim']((0.303, 0.006, 0.021), (0.294, 0.006), 0.75, _ikp)
j4, _ = _g3['sag_aim']((0.303, 0.006, 0.021), (0.300, 0.006), 0.75, _ikp)
check('sag_aim: ik_phi 없음 → 보정 0(S1), .031 → 보정 0(S2), .009 → 같은 phi로 보정, .003 → 안 함',
      j1 is None and j2 is None and j3 is not None and _calls == [0.75] and j4 is None and CONST.get('SAG_FIX_MAX') == 0.03)
# 12-10 들기 확인: 손가락 사이 깊이가 거의 0이면 들려 있음
_g4 = dict(CONST, np=np, math=math)
exec(compile(ast.Module([next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'lift_held')], []), str(SRC), 'exec'), _g4)
_full = np.full((480, 640), 400, np.uint16); _held = _full.copy(); _held[60:380, 380:620] = 0
check('lift_held: 영역 깊이 다 있으면 빈손, 영역이 0이면 들림', _g4['lift_held'](_full)[0] is False and _g4['lift_held'](_held)[0] is True)
# Lv3 4faf1179 L1: 들기 완료보다 늦은 프레임만, 없으면 unknown → 그리퍼 판정 그대로
_g5 = dict(CONST, np=np, math=math)
exec(compile(ast.Module([n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ('fresh_after', 'held_after_lift')], []), str(SRC), 'exec'), _g5)
_fr = [dict(t=1.0), dict(t=2.0)]
_st = lambda f: f['t']
check('fresh_after·held_after_lift: 오래된 프레임만 → None → 판정 안 바뀜, 새 프레임 → 그것, True만 잡음으로',
      _g5['fresh_after'](_fr, 2.0, _st) is None and _g5['fresh_after'](_fr + [dict(t=2.5)], 2.0, _st)['t'] == 2.5
      and _g5['held_after_lift'](False, None) is False and _g5['held_after_lift'](False, True) is True
      and _g5['held_after_lift'](True, False) is True and _g5['held_after_lift'](None, None) is None)
# 12-10 run 145305: 통로 검사 길이 = min(.35, 남은 거리 + .10)
_g6 = dict(CONST, np=np, math=math)
exec(compile(ast.Module([next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'corridor_len')], []), str(SRC), 'exec'), _g6)
_cl = _g6['corridor_len']
check('corridor_len: 남은 .10 → .20(145305 유령 점 X .425 = 범퍼 앞 .348 제외), 1.0 → .35, −.02 → .10',
      abs(_cl(0.10) - 0.20) < 1e-9 and abs(_cl(1.0) - 0.35) < 1e-9 and abs(_cl(-0.02) - 0.10) < 1e-9 and 0.425 - 0.077 > _cl(0.10))
# Lv3 8b2d3669 H1: --home 운반 → 들기 → 정면 두 단계, 들기 → 정면 한 단계, 그 밖 거부
_g7 = dict(CONST, np=np, math=math)
exec(compile(ast.Module([next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'home_plan')], []), str(SRC), 'exec'), _g7)
_hp = _g7['home_plan']
_k1, _s1 = _hp([0.0, 0.242, 0.134, 0.282])
_k2, _s2 = _hp([0.011, 0.23, 0.03, 0.26])
_k3, _s3 = _hp([0.0, -0.273, 1.11, -0.808])
check('home_plan: 운반 → 들기·정면 두 단계, 들기 → 정면 한 단계, 정면·그 밖 → 거부',
      _k1 == '운반' and [n for n, _ in _s1] == ['들기', '정면'] and _s1[0][1] == list(CONST['HOME_FROM']['들기'])
      and _k2 == '들기' and [n for n, _ in _s2] == ['정면'] and _s2[0][1] == list(CONST['FRONT_Q']) and _k3 is None and _s3 == [])
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
