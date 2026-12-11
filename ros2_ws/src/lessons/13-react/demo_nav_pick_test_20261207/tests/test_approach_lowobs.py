#!/usr/bin/env python3
"""APPROACH-LOWOBS-01 시험(ROS·실물 없음). SS_FILE(기본: 공유 pi/search_spin.py)의 순수 함수와 main 안 lowobs_blocked·drive_to를
ast로 꺼내 가짜 의존성으로 실행. 재생(R1)은 auto_teach_data가 있을 때만.
사용: SS_FILE=<후보 search_spin> python3 test_approach_lowobs.py"""
import ast, math, os, sys, time, types, importlib.util, json, subprocess
from pathlib import Path
import numpy as np

R = Path(os.path.expanduser('~/waffle-mpx-lyrical'))
PI = R / 'lessons/13-react/demo_nav_pick_test_20261207/pi'
_HERE_PI = Path(__file__).resolve().parent.parent / 'pi'   # 설치 뒤·복사 트리 tests/ 안이면 ../pi
SRC = Path(os.environ.get('SS_FILE') or ((_HERE_PI if (_HERE_PI / 'search_spin.py').exists() else PI) / 'search_spin.py')).resolve()
sys.path.insert(0, str(PI)); sys.path.insert(0, str(R / 'lessons/13-react'))
import nav_seen as NS   # noqa: E402

FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


text = SRC.read_text(encoding='utf-8')
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
ALL = {}
for n in ast.walk(main):
    if isinstance(n, ast.FunctionDef):
        ALL.setdefault(n.name, n)
# 모듈 수준: 상수 + lowobs_* 순수 함수
MOD = dict(np=np, math=math, NS=NS)
for n in tree.body:
    if isinstance(n, ast.Assign) and all(isinstance(t, ast.Name) and t.id.isupper() for t in n.targets):
        try:
            exec(compile(ast.Module([n], []), str(SRC), 'exec'), MOD)
        except Exception:
            pass
    if isinstance(n, ast.FunctionDef) and n.name.startswith('lowobs_'):
        exec(compile(ast.Module([n], []), str(SRC), 'exec'), MOD)

# ---------- S: 소스 ----------
check('S1 --no-lowobs 인자', "ap.add_argument('--no-lowobs'" in text)
check('S2 기본 켬', "LOWOBS['on'] = not a.no_lowobs" in text)
check('S3 LO 고침 → 칸 옮김', "LOWOBS['cnt'] = lowobs_rekey(LOWOBS['cnt'], G)" in text)
check('S4 drive_to 호출 1곳(다시 재기 전 접근)', text.count('drive_to(t, a.premeasure_x') == 1 and len([1 for n in ast.walk(main) if isinstance(n, ast.Call) and getattr(n.func, 'id', None) == 'drive_to']) == 1)
check('S5 상수', MOD['LOWOBS_CROP_FRAC'] == 0.0375 and MOD['LOWOBS_NEED'] == 2 and MOD['LOWOBS_MARGIN'] == 0.03 and MOD['LOWOBS_CELL'] == 0.025)
check('S6 lowobs_tick은 spin()에 안 들어감(접근 중에만)', 'lowobs_tick' not in ast.unparse(NESTED['spin']))

# ---------- L1 대상 제외 반경 ----------
ir = MOD['lowobs_item_r']
check('L1 대상 제외 반경', abs(ir('coke250', 'standing') - 0.12625) < 1e-9 and abs(ir('pokeball_soda220_label', 'lying') - 0.185) < 1e-9
      and abs(ir('chocoemong190_choco', 'standing') - 0.131) < 1e-9 and ir(None, 'standing') == 0.15,
      [round(ir(k, o), 4) for k, o in (('coke250', 'standing'), ('pokeball_soda220_label', 'lying'), ('chocoemong190_choco', 'standing'))])

# ---------- 가짜 카메라(바닥 + 상자) ----------
K = [454.39, 0, 320.0, 0, 454.39, 180.0, 0, 0, 1]
H_, W_ = 360, 640


def cam_T(x=0.0, y=0.0, th=0.0, h=0.35, pitch=55.0):
    """odom ← 카메라 광학(z 앞, x 오른쪽, y 아래). 차체 (x,y,th)에서 높이 h, 아래로 pitch°."""
    p = math.radians(pitch)
    Rb = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)   # 광학 → 차체(앞 x, 왼 y, 위 z), pitch 0
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(th), -math.sin(th), 0], [math.sin(th), math.cos(th), 0], [0, 0, 1]])
    T = np.eye(4); T[:3, :3] = Rz @ Ry @ Rb; T[:3, 3] = [x + 0.10 * math.cos(th), y + 0.10 * math.sin(th), h]
    return T


def render(T, boxes=()):
    vv, uu = np.mgrid[0:H_, 0:W_].astype(float)
    d = np.stack([(uu - K[2]) / K[0], (vv - K[5]) / K[4], np.ones_like(uu)], -1) @ T[:3, :3].T
    o = T[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        tf = np.where(d[..., 2] < -1e-6, -o[2] / d[..., 2], np.inf)
    z = tf.copy()
    for (x0, x1, y0, y1, h) in boxes:
        lo = np.array([x0, y0, 0.0]); hi = np.array([x1, y1, h])
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (lo - o) / d; t2 = (hi - o) / d
        tmin = np.nanmax(np.minimum(t1, t2), -1); tmax = np.nanmin(np.maximum(t1, t2), -1)
        hit = (tmax >= tmin) & (tmax > 0)
        tb = np.where(tmin > 0, tmin, tmax)
        z = np.where(hit & (tb < z), tb, z)
    dep = np.where(np.isfinite(z) & (z < 6), z * 1000, 0).astype(np.uint16)
    return dep


T0 = cam_T()
lf, band, cf, rk = MOD['lowobs_frame'], MOD['lowobs_band'], MOD['lowobs_clear_foot'], MOD['lowobs_rekey']
BOX = (0.55, 0.616, -0.033, 0.033, 0.053)   # 누운 캔 크기, 차체 중심 앞 .55~.62
cnt = {}
r1 = lf(cnt, render(T0, [BOX]), K, T0)
inbox = [k for k in cnt if BOX[0] - .03 <= (k[0] + .5) * .025 <= BOX[1] + .03 and BOX[2] - .03 <= (k[1] + .5) * .025 <= BOX[3] + .03]
check('L2 상자 칸 +1(한 장)', r1 is not None and len(inbox) > 0 and all(cnt[k] == 1 for k in inbox) and len(cnt) == len(inbox), (r1, len(inbox), len(cnt)))
hits1 = band(cnt, 0.0, 0.0, (2.0, 0.0), 1.0, 0.12)
check('L3 한 장만이면 막힘 아님(2장 확인)', hits1 == [])
lf(cnt, render(T0, [BOX]), K, T0)
hits2 = band(cnt, 0.0, 0.0, (2.0, 0.0), 1.0, 0.12)
check('L4 두 장 → 막힘, 가까운 칸 앞 끝 거리', len(hits2) > 0 and abs(hits2[0][3] - (BOX[0] - 0.077)) < 0.04 and hits2[0][2] == 2, hits2[:1])
lf(cnt, render(T0, []), K, T0)
check('L5 치우면(바닥만 보임) 칸 지움', band(cnt, 0.0, 0.0, (2.0, 0.0), 1.0, 0.12) == [] and not any(cnt.get(k) for k in inbox))
# 가장자리 버림: 화면 왼쪽 끝 24 px 안에만 보이는 상자
cnt = {}
u_edge, v_edge = 10.0, 150.0   # 화면 왼쪽 끝 화소의 바닥 점에 작은 상자(화면 0~23 px에만 보임)
dray = T0[:3, :3] @ np.array([(u_edge - K[2]) / K[0], (v_edge - K[5]) / K[4], 1.0])
Po = T0[:3, 3] + (-T0[2, 3] / dray[2]) * dray
EB = (Po[0] - .01, Po[0] + .01, Po[1] - .01, Po[1] + .01, 0.06)
dep_e = render(T0, [EB])
cols = np.where((dep_e != render(T0, [])).any(0))[0]
lf(cnt, dep_e, K, T0); lf(cnt, dep_e, K, T0)
cnt_nocrop = {}
lf(cnt_nocrop, dep_e, K, T0, crop_frac=0); lf(cnt_nocrop, dep_e, K, T0, crop_frac=0)
check('L6 화면 좌우 24 px 안에만 보이는 것은 안 셈(버리지 않으면 셈)', cols.size > 0 and cols.max() < 24 and not any(v >= 2 for v in cnt.values())
      and any(v >= 2 for v in cnt_nocrop.values()),
      (int(cols.min()) if cols.size else None, int(cols.max()) if cols.size else None))
# 띠 기하
cnt = {(math.floor(0.40 / .025), math.floor(0.0 / .025)): 2,      # 앞 .40 가운데
       (math.floor(0.40 / .025), math.floor(0.20 / .025)): 5,      # 옆 .20(띠 밖 .185)
       (math.floor(0.90 / .025), math.floor(0.0 / .025)): 5,       # 띠 끝(.077+.6) 너머
       (math.floor(0.30 / .025), math.floor(0.17 / .025)): 3,      # 옆 .17(띠 안)
       (math.floor(1.95 / .025), 0): 9}                             # 대상 원 안
hb = band(cnt, 0.0, 0.0, (2.0, 0.0), 0.6, 0.12)
got = sorted(((round(h[0], 4), round(h[1], 4)) for h in hb))
ctr = lambda k: (round((k[0] + .5) * .025, 4), round((k[1] + .5) * .025, 4))
want = sorted([ctr((math.floor(0.40 / .025), math.floor(0.0 / .025))), ctr((math.floor(0.30 / .025), math.floor(0.17 / .025)))])
check('L7 띠 폭 ±.185·길이·대상 원(옆 .20·띠 끝 너머·대상 원 안은 빠짐)', got == want, (got, want))
hb2 = band(cnt, 0.0, 0.0, (2.0, 0.0), 2.0, 0.12)
check('L8 대상 원 안 칸 제외(띠가 대상까지 가도)', all(math.hypot(h[0] - 2.0, h[1]) > 0.08 for h in hb2) and any(abs(h[0] - 0.9125) < 1e-6 for h in hb2))
check('L9 ahead ≤ 0이면 빈 목록', band(cnt, 0.0, 0.0, (2.0, 0.0), 0.0, 0.12) == [])
# 차체 아래 지움·LO 옮김
cnt = {(math.floor(0.0 / .025), 0): 3, (math.floor(0.05 / .025), 0): 3, (math.floor(0.30 / .025), 0): 3}
n = cf(cnt, 0.0, 0.0, 0.0)
check('L10 차체 아래 칸 지움(앞 .30은 남음)', n == 2 and list(cnt) == [(math.floor(0.30 / .025), 0)], (n, cnt))
G = np.array([[1, 0, 0.05], [0, 1, 0.0], [0, 0, 1]], float)
check('L11 LO 고침(+5 cm) → 칸 옮김', rk({(12, 0): 3}, G) == {(14, 0): 3}, rk({(12, 0): 3}, G))
# 처리 시간(정보)
t_ = time.perf_counter()
for _ in range(20):
    lf({}, render(T0, [BOX]), K, T0)
print(f'INFO lowobs_frame 640x360 PC 한 장 {(time.perf_counter() - t_) / 20 * 1000:.1f} ms(렌더 포함)')

# ---------- B: lowobs_blocked ----------
class Blocked(Exception):
    def __init__(self, msg, detail=None):
        super().__init__(msg); self.detail = detail


def mk_blocked(seen=None, guard=False, guard_wait=120.0, clear_after=None, plan=None):
    clock = [0.0]
    st = dict(follow=[], photos=[], stops=0, marks=[])
    g = dict(math=math, np=np, NS=types.SimpleNamespace(ROBOT_R=0.25, START_FREE_R=0.20, OBST_H=(0.03, 0.40)), RUNLOG=[],
             LOWOBS=dict(on=True, cnt={(16, 0): 3}, t=0.0, stamp=None, n=7, photos=0, tried=set(), item_r=0.126, blocks=0),
             LOWOBS_CELL=0.025, LOWOBS_NEED=2, LOWOBS_MARGIN=0.03, LOWOBS_CROP_FRAC=0.0375, LOWOBS_SAY=30.0, FOOT=(-0.205, 0.077, -0.155, 0.155),
             a=types.SimpleNamespace(guard=guard, guard_wait=guard_wait), Blocked=Blocked, FAR=(1e9, 1e9), ROUTE=[None],
             time=types.SimpleNamespace(monotonic=lambda: clock[0]), print=lambda *x, **k: None)

    def spin(dt):
        clock[0] += dt
    g.update(spin=spin, check=lambda: None, stop=lambda: st.__setitem__('stops', st['stops'] + 1),
             pose=lambda: (0.0, 0.0, 0.0), save_photo=lambda tag, kind, extra: st['photos'].append(tag) or 'p',
             tf_pt=lambda tgt, src, p: (p[0] + 0.092, p[1], p[2]) if tgt == 'link1' else (-0.092, 0.0, 0.0),
             follow_route=lambda route, label, goal: st['follow'].append((route, label)),
             block_report=lambda *x, **k: dict(what=x[0], tag=x[1]), SEEN=[seen])

    def tick():
        if clear_after is not None and clock[0] >= clear_after:
            g['LOWOBS']['cnt'].clear()
    g['lowobs_tick'] = tick
    g['lowobs_band'] = lambda cnt, x, y, t, ahead, item_r: [(0.4125, 0.0125, 3, 0.335)] if cnt else []
    exec(compile(ast.Module([NESTED['lowobs_blocked']], []), str(SRC), 'exec'), g)
    return g, st, clock


class FakeSeen:
    def __init__(self, route):
        self.route = route; self.marked = []; self.planned = []

    def mark_obstacles(self, xy):
        self.marked.append(list(xy)); return len(xy)

    def plan(self, s, gl, r, start_free_r, goal_heading):
        self.planned.append((s, gl, goal_heading)); return (self.route, 0.62) if self.route is not None else (None, '길 없음')


HITS = [(0.4125, 0.0125, 3, 0.335)]
fs = FakeSeen([(0.3, 0.2), (0.6, 0.1)])
g, st, clock = mk_blocked(seen=fs)
how = g['lowobs_blocked'](HITS, lambda: (2.0, 0.0), 0.42, '다시 재기 전 접근')
sp = fs.planned[0][1] if fs.planned else None
check('B1 본 바닥 지도 있음 → 칸 넣고 우회', how == 'detour' and fs.marked and st['follow'] and st['follow'][0][1] == '낮은 장애물 우회'
      and sp is not None and abs(sp[0] - (2.0 - (0.42 - 0.092))) < 1e-6 and st['stops'] >= 1 and st['photos'] == ['lowobs']
      and any('lowobs_detour' in r and r['lowobs_detour']['found'] for r in g['RUNLOG']), (how, sp))
g['LOWOBS']['cnt'] = {(16, 0): 3}
clock[0] = 0.0
g2_clear = [False]
g['lowobs_tick'] = lambda: g['LOWOBS']['cnt'].clear() if clock[0] > 5 else None
how2 = g['lowobs_blocked'](HITS, lambda: (2.0, 0.0), 0.42, '다시 재기 전 접근')
check('B2 같은 칸으로 다시 막힘 → 우회 안 하고 기다렸다 비면 계속', how2 == 'clear' and len(st['follow']) == 1 and len(fs.planned) == 1
      and any(r.get('lowobs_wait') and r.get('cleared') for r in g['RUNLOG']), how2)
g, st, clock = mk_blocked(seen=FakeSeen(None), clear_after=3.0)
how = g['lowobs_blocked'](HITS, lambda: (2.0, 0.0), 0.42, 'x')
check('B3 우회 길 없음 → 기다림 → 비면 clear', how == 'clear' and not st['follow'] and any('lowobs_detour' in r and not r['lowobs_detour']['found'] for r in g['RUNLOG']))
g, st, clock = mk_blocked(seen=None, guard=True, guard_wait=120.0)
try:
    g['lowobs_blocked'](HITS, lambda: (2.0, 0.0), 0.42, 'x'); ok = False; e = None
except Blocked as e_:
    ok = True; e = e_
check('B4 자동 교사(--guard): 120 s 안 비면 Blocked(종료 5, 상세 기록)', ok and 120.0 < clock[0] < 121.0 and e.detail and e.detail['tag'] == 'blocklowobs'
      and any(r.get('lowobs_wait') and r.get('cleared') is False for r in g['RUNLOG']), clock[0])
g, st, clock = mk_blocked(seen=None, guard=False, clear_after=5000.0)
how = g['lowobs_blocked'](HITS, lambda: (2.0, 0.0), 0.42, 'x')
check('B5 평소(--guard 없음): 무한 대기(5000 s 뒤 비어도 계속)', how == 'clear' and clock[0] >= 5000.0)
g, st, clock = mk_blocked(seen=None, clear_after=1.0)
for _ in range(4):
    g['LOWOBS']['cnt'] = {(16, 0): 3}; clock[0] = 0.0
    g['lowobs_blocked'](HITS, lambda: (2.0, 0.0), 0.42, 'x')
check('B6 막힘 사진 한 실행 3장까지', st['photos'] == ['lowobs'] * 3, st['photos'])

# ---------- D: drive_to(접근 루프) ----------
def mk_drive(on=True, obstacle_at=None, blocked_ret='clear'):
    P = dict(x=0.0, y=0.0, yaw=0.0)
    clock = [0.0]; cmds = []; calls = dict(tick=0, blocked=[])
    g = dict(math=math, np=np, RUNLOG=[], ITEM_T=[(1.20, 0.0)], SPD=2.0, a=types.SimpleNamespace(vx=0.12),
             LOWOBS=dict(on=on, cnt={}, n=0, blocks=0, item_r=0.126), LOWOBS_MARGIN=0.03, LOWOBS_NEED=2, FOOT=(-0.205, 0.077, -0.155, 0.155),
             print=lambda *x, **k: None, float=float)
    v = [0.0, 0.0]

    def spin(dt):
        clock[0] += dt
        assert clock[0] < 600, '가짜 시간 600 s 넘음(무한 반복)'
        P['x'] += v[0] * math.cos(P['yaw']) * dt; P['y'] += v[0] * math.sin(P['yaw']) * dt; P['yaw'] += v[1] * dt

    def send(vx, wz):
        v[0], v[1] = vx, wz; cmds.append((vx, wz))

    def tf_pt(tgt, src, p):
        dx, dy = p[0] - P['x'], p[1] - P['y']
        c, s = math.cos(P['yaw']), math.sin(P['yaw'])
        return (c * dx + s * dy + 0.092, -s * dx + c * dy, 0.0)

    def tick():
        calls['tick'] += 1
        if nonlocal_ob[0] is not None:
            g['LOWOBS']['cnt'] = {'o': 1}

    def bandf(cnt, x, y, t, ahead, item_r):
        ob = nonlocal_ob[0]
        if cnt and ob is not None and ob - (x + 0.077) <= ahead:
            return [(ob, 0.0, 2, ob - (x + 0.077))]
        return []

    def blocked(hits, t_of, stop_x, label):
        calls['blocked'].append((P['x'], hits[0][3])); v[0] = v[1] = 0.0
        g['LOWOBS']['cnt'] = {}
        nonlocal_ob[0] = None
        return blocked_ret
    nonlocal_ob = [obstacle_at]
    g.update(af_stage=lambda s: None, rotate=lambda deg: None, pose=lambda: (P['x'], P['y'], P['yaw']), mono=lambda: clock[0],
             spin=spin, check=lambda: None, tf_pt=tf_pt, send=send, stop=lambda: send(0, 0), front=lambda: 9.0,
             lowobs_tick=tick, lowobs_band=bandf, lowobs_blocked=blocked)
    exec(compile(ast.Module([ALL['drive_to']], []), str(SRC), 'exec'), g)
    return g, P, calls, clock


g, P, calls, clock = mk_drive(on=True, obstacle_at=None)
g['drive_to']((1.20, 0.0), 0.42, '다시 재기 전 접근')
p1 = 1.20 - P['x'] + 0.092   # link1은 차체 중심 뒤 .092 → 대상의 link1 앞 거리 = 중심 앞 거리 + .092
check('D1 장애물 없음 → 멈출 자리까지 감(link1 앞 .42)', abs(p1 - 0.42) < 0.01 and calls['tick'] > 5 and not calls['blocked']
      and any('lowobs_summary' in r for r in g['RUNLOG']), round(p1, 4))
g, P, calls, clock = mk_drive(on=True, obstacle_at=0.40)
g['drive_to']((1.20, 0.0), 0.42, '다시 재기 전 접근')
check('D2 띠 안 낮은 장애물 → 앞 끝 닿기 전 lowobs_blocked, 비면 이어서 멈출 자리까지', len(calls['blocked']) == 1 and calls['blocked'][0][1] > 0.25
      and abs(1.20 - P['x'] + 0.092 - 0.42) < 0.01, calls['blocked'])
g, P, calls, clock = mk_drive(on=False, obstacle_at=0.40)
g['drive_to']((1.20, 0.0), 0.42, '다시 재기 전 접근')
check('D3 --no-lowobs → 검사 안 함(이전 동작)', calls['tick'] == 0 and not calls['blocked'] and not any('lowobs_summary' in r for r in g['RUNLOG']))

# ---------- R: 실제 접근 6회차 재생(자료 있을 때) ----------
DATA = R / 'artifacts/auto_teach_data'
RP = Path(__file__).resolve().parent / 'replay_cand.py'
EPS = ['20261210T205910/ep_001', 'run_1210/ep_190911', 'run_1210/ep_194610', 'run_1210/ep_202247', 'run_1210/ep_211023', 'run_1210/ep_222416']
if DATA.is_dir() and RP.exists() and all((DATA / e / 'approach/frames.jsonl').exists() for e in EPS):
    mx, mi = [], []
    for e in EPS:
        o = json.loads(subprocess.run([sys.executable, str(RP), str(SRC), e + '/approach'], cwd=DATA, capture_output=True, text=True).stdout.strip().splitlines()[-1])
        mx.append(o['max_hits'])
        o2 = json.loads(subprocess.run([sys.executable, str(RP), str(SRC), e + '/approach', '--stop-x', '0.20'], cwd=DATA, capture_output=True, text=True).stdout.strip().splitlines()[-1])
        mi.append(o2['max_hits'])
    check('R1 실제 6회차 거짓 막힘 0', mx == [0] * 6, mx)
    check('R2 대상 물품 덩어리 안 셈(띠를 대상 앞 .03 m까지 늘려도, stop_x .20)', mi == [0] * 6, mi)
else:
    print('SKIP R1·R2 (auto_teach_data 또는 replay_cand.py 없음)')

print('ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
