"""BIN-RELOC-02 시험(12-11, 「VLA 261210 1」, Lv3 설계 승인 Q1~Q4·코드 조건 (a)~(d)).
사용: python3 test_bin_reloc2.py [search_spin.py] [artifacts 폴더] [기준 75cd37fe search_spin.py]
인자 없으면 ../pi/search_spin.py(복사 트리 tests/ 안), 기준은 BIGRELOC_BASE 또는 artifacts/bin_reloc2_v1/on_d75a72ab/base_d75a72ab.py(설치 직전 판)."""
import ast, json, math, os, sys, textwrap, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
SS = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / 'pi' / 'search_spin.py'
ART = Path(sys.argv[2]) if len(sys.argv) > 2 else Path.home() / 'waffle-mpx-lyrical' / 'artifacts'
BASE = Path(sys.argv[3]) if len(sys.argv) > 3 else Path(os.environ.get('BIGRELOC_BASE', str(ART / 'bin_reloc2_v1' / 'on_d75a72ab' / 'base_d75a72ab.py')))
for _p in (Path.home() / 'waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi', HERE.parent / 'pi', SS.parent):
    sys.path.insert(0, str(_p))
import nav_seen as NS  # noqa: E402
SRC = SS.read_text(encoding='utf-8')
tree = ast.parse(SRC)
MOD_FN = ('reloc_front_check', 'se2_gap', 'ms_inits', 'ms_others', 'thin_near_groups', 'lidar_cluster_keep')
MOD_AS = ('FOOT', 'BIN_REF_MIN', 'RELOC_MAX_D', 'RELOC_MAX_TH', 'RELOC_FRONT_DEG', 'RELOC_BIG_D', 'RELOC_BIG_TH', 'RELOC_MS_STARTS',
          'RELOC_MS_D', 'RELOC_MS_TH', 'THIN_NEAR_R', 'THIN_NEAR_KEEP', 'THIN_CLOSE_R', 'LIDAR_LINK_D', 'LIDAR_MIN_PTS', 'ALIGN_LO', 'ALIGN_TRY_STEP')
nodes = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name in MOD_FN) or
         (isinstance(n, ast.Assign) and any(getattr(t, 'id', '') in MOD_AS for t in n.targets))]
M = dict(np=np, math=math)          # NS 없이: 모듈 함수가 NS를 안 쓰는지도 같이 봄(test_bin_deliver M과 같은 조건)
exec(compile(ast.Module(nodes, []), 'search_spin', 'exec'), M)
FAIL = []


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


def nested(name, t=tree):
    for n in ast.walk(t):
        if isinstance(n, ast.FunctionDef) and n.name == name:
            return n
    raise KeyError(name)


def nested_src(name):
    return textwrap.dedent(ast.get_source_segment(SRC, nested(name)))


def calls_in(fn_node):
    out = []
    for n in ast.walk(fn_node):
        if isinstance(n, ast.Call):
            f = n.func
            out.append(f.id if isinstance(f, ast.Name) else (f.attr if isinstance(f, ast.Attribute) else None))
    return out


def judge(A, B, T, rms, frac, Pr, c, n, D):
    """bin_reloc·reloc_big과 같은 판정: 정면 짝 품질 + 수거함 상자 짝 ≥ BIN_REF_MIN."""
    fc = M['reloc_front_check'](A, B, T, Pr, c, n, pair_d=NS.ICP_PAIR_D)
    q, why = NS.icp_ok(T, rms, fc['frac_front'], D, check_odom=False)
    if q and fc['n_bin_ok'] < M['BIN_REF_MIN']:
        q, why = False, '옮겨졌을'
    return q, why, fc


def load(run):
    d = ART / 'mission_run_v2' / f'run_20261211T{run}'
    r = json.loads((d / f'binref_20261211T{run}.json').read_text())
    c = json.loads((d / f'binreloc_20261211T{run}.json').read_text())
    P0, Pr = np.array(r['P']), np.array(c['ref_P'])
    Gc = Pr @ NS.se2_inv(P0)
    center = np.array(NS.apply_pt(Gc, r['B']['center']))
    n = np.array(NS.apply_dir(Gc, r['B']['n']))
    return np.array(r['pts'])[:, :2], np.array(c['pts'])[:, :2], Pr, np.array(c['P']), center, n


# ---- 상수 (Lv3 Q1·Q2, Claude 제안값)·순수 함수
ok(M['RELOC_BIG_D'] == 0.50 and abs(math.degrees(M['RELOC_BIG_TH']) - 25) < 1e-9, 'K1 큰 보정 상한 .50 m·25°')
ok(len(M['RELOC_MS_STARTS']) == 8 and M['RELOC_MS_D'] == 0.03 and abs(math.degrees(M['RELOC_MS_TH']) - 1.0) < 1e-9, 'K2 시작점 8개·3 cm·1°')
Ta, Tb = NS.se2(0.4, -0.2, 0.7), NS.se2(0.43, -0.16, 0.72)
g_ = M['se2_gap'](Ta, Tb)
x_, y_, t_ = NS.se2_xyth(NS.se2_inv(Tb) @ Ta)
ok(abs(g_[0] - math.hypot(x_, y_)) < 1e-12 and abs(g_[1] - abs(t_)) < 1e-12, 'K3 se2_gap(numpy만) = NS 계산과 같음')
ini = M['ms_inits'](NS.se2(0.3, 0.1, 0.2))
ok(len(ini) == 8 and abs(ini[0][2] - (0.2 + math.radians(10))) < 1e-12 and abs(ini[4][0] - 0.45) < 1e-12, 'K4 ms_inits: odom 시작값 + (±10°·±20°·±.15 m)')
T0 = NS.se2(0.5, 0.1, 0.2)
ok(M['ms_others']([(NS.se2(0.51, 0.1, 0.205), True), (NS.se2(1.5, 0.1, 0.9), False)], T0) == [], 'M1 같은 답(1 cm·.3°)과 품질 미달 다른 답 → 모호 아님')
ok(M['ms_others']([(NS.se2(0.5, 0.1, 0.2), True), (NS.se2(0.6, 0.1, 0.2), True)], T0) == [1], 'M2 품질 통과인데 10 cm 다른 답 → 모호(번호 1)')
ok(M['ms_others']([(NS.se2(0.5, 0.1, 0.2 + math.radians(1.5)), True)], T0) == [0], 'M3 품질 통과인데 1.5° 다른 답 → 모호')

# ---- 실물 재생 105913(큰 보정)·112820(작은 보정)
A, B, Pr, Pc, center, nv = load('105913')
D = NS.se2_inv(Pr) @ Pc
T, rms, frac = NS.icp2d(A, B, init=NS.se2_xyth(D))
q, why, fc = judge(A, B, T, rms, frac, Pr, center, nv, D)
Gd = NS.drift_G(Pr, D, T)
sh = math.dist(NS.apply_pt(Gd, center), center); th = NS.se2_xyth(Gd)[2]
print(f'   105913: rms {rms:.4f} 정면 짝 {fc["frac_front"]:.3f} 상자 안 짝 {fc["n_bin_ok"]}/{fc["n_bin_now"]} 보정 {sh:.3f} m·{math.degrees(th):.1f}°')
ok(q and sh > M['RELOC_MAX_D'] and sh <= M['RELOC_BIG_D'] and abs(th) <= M['RELOC_BIG_TH'], 'R1 105913: 품질 통과·Q4 초과·큰 보정 상한 안')
res = []
for ini_ in M['ms_inits'](D):
    Ti, ri, fi = NS.icp2d(A, B, init=ini_)
    res.append((Ti, judge(A, B, Ti, ri, fi, Pr, center, nv, D)[0]))
ok(M['ms_others'](res, T) == [], f'R2 105913: 여러 시작점 8개 중 품질 통과 다른 답 0(통과 {sum(q_ for _, q_ in res)}개)')
A2, B2, Pr2, Pc2, c2, n2 = load('112820')
D2 = NS.se2_inv(Pr2) @ Pc2
T2, r2, f2 = NS.icp2d(A2, B2, init=NS.se2_xyth(D2))
q2, _, _ = judge(A2, B2, T2, r2, f2, Pr2, c2, n2, D2)
G2 = NS.drift_G(Pr2, D2, T2)
sh2 = math.dist(NS.apply_pt(G2, c2), c2)
ok(q2 and sh2 <= M['RELOC_MAX_D'], f'R3 112820: 품질 통과·Q4 안(보정 {sh2:.3f} m) → 큰 보정 경로 안 탐')

# ---- (a) 수거함이 옮겨진 경우·두 번째 재고정
P_ = B @ T[:2, :2].T + T[:2, 2]
P_ = P_ @ Pr[:2, :2].T + Pr[:2, 2]
v = P_ - center
inb = (np.abs(v @ nv) <= 0.098 + 0.03 + 0.05) & (np.abs(v @ np.array([-nv[1], nv[0]])) <= 0.13 + 0.03 + 0.05)
Bm = B[~inb]
Tm, rm, fm = NS.icp2d(A, Bm, init=NS.se2_xyth(D))
qm, whym, fcm = judge(A, Bm, Tm, rm, fm, Pr, center, nv, D)
ok((not qm) and whym == '옮겨졌을', f'A1 수거함 점 {int(inb.sum())}개 사라짐 → 상자 안 짝 {fcm["n_bin_ok"]} < 8 → 거부(bin_reloc·reloc_big 같은 판정)')
br_src = ast.get_source_segment(SRC, nested('bin_reloc'))
ok("fc['n_bin_ok'] < BIN_REF_MIN" in br_src and "ref.pop('big', None)" in br_src and br_src.count("ref['big'] = ") == 1
   and br_src.index("ref['big'] = ") > br_src.index('if sh > RELOC_MAX_D or abs(th) > RELOC_MAX_TH:'),
   'A2 bin_reloc: 상자 짝 막이 그대로, 큰 보정 후보는 품질 통과 뒤 Q4 초과일 때만 남기고 부를 때마다 지움')
rb_src = ast.get_source_segment(SRC, nested('reloc_big'))
ok("fci['n_bin_ok'] >= BIN_REF_MIN" in rb_src and "pair_d=NS.ICP_PAIR_D" in rb_src and 'check_odom=False' in rb_src,
   'A3 reloc_big 시작점 판정도 정면 짝·상자 짝 ≥ 8(bin_reloc와 같음)')
ra = nested('realign_big')
ok(calls_in(ra).count('bin_reloc') == 1 and 'reloc_big' not in calls_in(ra) and 'realign_big' not in calls_in(ra),
   'A4 다시 간 정렬점은 bin_reloc() 1번(Q4·품질·상자 안 점 그대로), 또 크면 큰 보정 다시 안 함 → 실패')


# ---- reloc_big 동작(B)
class _LT:
    def __init__(self, log):
        self.log = log

    def reset(self, *a_):
        self.log['reset'].append(1)


def make_reloc_big(icp_fn, ref, log, front_check=None):
    g = dict(M)
    g.update(NS=NS, RUNLOG=log['runlog'], REF=[ref], BREF=[dict(center=center, n=nv)], icp_remote=icp_fn,
             lo_apply=lambda G_: log['apply'].append(G_), LT=_LT(log), S=dict(scan=None), stamp_s=lambda s_: 0.0,
             mono=time.monotonic, lo_quiet=lambda: log['quiet'].append(1), LO=dict(pause=True))
    if front_check is not None:
        g['reloc_front_check'] = front_check
    exec(nested_src('reloc_big'), g)
    return g


def big_ref(sh_=sh, th_=th):
    return dict(pts=A, P=Pr, ok=True, big=dict(pts=B, P=Pc, D=D, T=T, G=Gd, sh=sh_, th=th_))


log = dict(runlog=[], apply=[], reset=[], quiet=[])
ref = big_ref()
g = make_reloc_big(lambda a_, b_, ini_, timeout=6.0: NS.icp2d(a_, b_, init=ini_), ref, log)
out = g['reloc_big']('보정이 큼(…)')
rec = log['runlog'][-1]['bin_reloc_big']
ok(out[0] is not None and out[0][0] == 'big' and len(log['apply']) == 1 and log['reset'] and g['LO']['pause'] is False and 'big' not in ref,
   'B1 105913 큰 보정 받음 → lo_apply 1번·LT.reset·LO 쉼 풀림·후보 지움')
ok('ms_dt' in rec and len(rec['starts']) == 8 and rec['n_other'] == 0, f'B2 RUNLOG bin_reloc_big에 8회 ICP 시간 ms_dt {rec["ms_dt"]} s(Lv3 (b))')
log = dict(runlog=[], apply=[], reset=[], quiet=[])
g = make_reloc_big(lambda a_, b_, ini_, timeout=6.0: NS.icp2d(a_, b_, init=ini_), big_ref(0.60), log)
out = g['reloc_big']('보정이 큼')
ok(out[0] is None and not log['apply'] and '상한' in out[1] and not log['quiet'], 'B3 상한(.50 m) 넘음 → 거부, lo_apply 0, ICP 안 돌림')
log = dict(runlog=[], apply=[], reset=[], quiet=[])
g = make_reloc_big(lambda a_, b_, ini_, timeout=6.0: NS.icp2d(a_, b_, init=ini_), big_ref(0.30, math.radians(26)), log)
out = g['reloc_big']('보정이 큼')
ok(out[0] is None and not log['apply'], 'B4 회전 26° > 25° → 거부')
AMB = NS.se2(0.05, 0.0, 0.0) @ T
cnt = [0]


def icp_amb(a_, b_, ini_, timeout=6.0):   # 첫 시작점만 진짜 답을 5 cm 옮긴 곳(대칭 벽 흉내)
    cnt[0] += 1
    if cnt[0] == 1:
        return AMB, 0.005, 0.95
    return NS.icp2d(a_, b_, init=ini_)


def fc_amb(A_, B_, T_, *a_, **k_):
    if np.allclose(T_, AMB):
        return dict(frac_front=0.95, n_front=100, n_all=100, frac_all=0.95, n_bin_now=20, n_bin_ok=20)
    return M['reloc_front_check'](A_, B_, T_, *a_, **k_)


log = dict(runlog=[], apply=[], reset=[], quiet=[])
g = make_reloc_big(icp_amb, big_ref(), log, front_check=fc_amb)
out = g['reloc_big']('보정이 큼')
ok(out[0] is None and not log['apply'] and '모호' in out[1] and log['runlog'][-1]['bin_reloc_big']['n_other'] == 1 and g['LO']['pause'] is False,
   'B5 품질 통과 다른 답 1개(5 cm) → 모호 → 거부, lo_apply 0, LO 쉼 풀림')
log = dict(runlog=[], apply=[], reset=[], quiet=[])
g = make_reloc_big(lambda *a_, **k_: (_ for _ in ()).throw(AssertionError), dict(pts=A, P=Pr, ok=True), log)
ok(g['reloc_big']('x') == (None, 'x') and not log['runlog'], 'B6 후보 없으면 아무것도 안 함')


# ---- realign_big 동작(C)
def make_realign(plan_fn, reloc_ret, log):
    g = dict(M)
    Bd = dict(front=(1.0, 0.0), n=(-1.0, 0.0), sight=(0.0, 0.0), center=(1.1, 0.0))
    g.update(B=Bd, pose=lambda: (0.2, 0.3, 0.0), SEEN=[object()], align_dist=lambda f_, n_, s_: 0.40,
             NS=type('NSx', (), {'plan_carry': staticmethod(plan_fn), 'START_FREE_R': 0.20}),
             r3=lambda v_: [round(float(t_), 3) for t_ in v_], ROUTE=[], RUNLOG=log['runlog'],
             follow_route=lambda face, use_seen: log['follow'].append((face, use_seen)) or 0,
             rotate=lambda deg: log['rot'].append(deg), save_photo=lambda *a_, **k_: log['photo'].append(a_[0]),
             bin_reloc=lambda: (log['reloc'].append(1), reloc_ret)[1])
    exec(nested_src('realign_big'), g)
    return g['realign_big']


def rlog():
    return dict(runlog=[], follow=[], rot=[], reloc=[], photo=[])


log = rlog()
out = make_realign(lambda *a_, **k_: (None, '칸 없음', None), ((0.01, 0.5), 'ok'), log)(('big', 0.354, 15.0), '큰 보정')
ok(out[0] is None and not log['follow'] and not log['reloc'] and len(log['runlog'][-1]['bin_realign']['align_tries']) == 5,
   'C1 고친 정렬점까지 본 바닥 길 없음(.40→.30, 5번 당겨 봄) → 거부, 이동·재고정 0')
log = rlog()
out = make_realign(lambda *a_, **k_: ([(0.5, 0.2), (0.6, 0.0)], 0.45, 0.2), (None, '보정이 큼(…)'), log)(('big', 0.354, 15.0), '큰 보정')
ok(out[0] is None and log['follow'] and log['reloc'] == [1] and '다시 간 정렬점' in out[1], 'C2 다시 가서 두 번째 재고정 실패(두 번째도 큼) → 거부')
log = rlog()
out = make_realign(lambda *a_, **k_: ([(0.5, 0.2), (0.6, 0.0)], 0.45, 0.2), ((0.02, 1.0), '정합 rms .009'), log)(('big', 0.354, 15.0), '큰 보정')
ok(out[0] == (0.02, 1.0) and log['reloc'] == [1] and len(log['follow']) == 1 and log['follow'][0][1] is True
   and abs(log['follow'][0][0] - 0.0) < 1e-9 and log['photo'] == ['binrealign'], 'C3 다시 가서(본 바닥 길·정면 방향 = −n 쪽 0 rad) 두 번째 재고정 통과 → 넣기로·사진 binrealign')

# ---- (c) 정적: 다시 가기도 운반과 같은 follow_route
fr = nested('follow_route')
cg = nested('carry_goto')
ok('carry_goto' in calls_in(fr) and any(isinstance(h.type, ast.Name) and h.type.id == 'Detour' for h in ast.walk(fr) if isinstance(h, ast.ExceptHandler)),
   'S1 follow_route: carry_goto + Detour(본 바닥 칸 안 우회)')
ok({'check_wheels', 'carry_watch', 'carry_blocked', 'carry_turn'} <= set(calls_in(cg)), 'S2 carry_goto: 센서 끊김·물품 감시·막힘/Pi 정지·회전 처리')
dv = nested('deliver')
fcalls = [n for n in ast.walk(dv) if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'follow_route']
ok(len(fcalls) == 2 and 'follow_route' in calls_in(ra) and 'carry_goto' not in calls_in(ra) and 'send' not in calls_in(ra),
   'S3 운반·다시 가기 둘 다 follow_route(다시 가기에 따로 만든 이동 없음)')
rcalls = [n for n in ast.walk(dv) if isinstance(n, ast.Call) and getattr(n.func, 'id', '') in ('realign_big', 'reloc_big')]
loops = [n for n in ast.walk(dv) if isinstance(n, (ast.While, ast.For))]
in_loop = any(c in list(ast.walk(l)) for l in loops for c in rcalls)
ok(len(rcalls) == 2 and not in_loop, 'S4 reloc_big·realign_big 호출 각 1곳·반복문 밖(Lv3 Q3 한 실행 1번)')
dsrc = ast.get_source_segment(SRC, dv)
ok('rotate(turn)\n            res_rl, why_rl = bin_reloc()\n            if res_rl is None and REF[0] and REF[0].get(\'big\') is not None:' in dsrc,
   'S5 비근접 분기: rotate+bin_reloc 그대로, 그 뒤에만 큰 보정(근접 bin_near·near_closer는 안 바뀜)')
if BASE.exists():
    BT = ast.parse(BASE.read_text(encoding='utf-8'))
    bm = next(n for n in BT.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
    cm = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
    fb = {m.name: ast.dump(m) for m in bm.body if isinstance(m, ast.FunctionDef)}
    fn = {m.name: ast.dump(m) for m in cm.body if isinstance(m, ast.FunctionDef)}
    ROAM_FNS = {'lo_apply', 'frame_result', 'search_cont', 'done', 'roam_bin_items', 'roam_collect', 'roam_visit', 'roam_tag_turn', 'roam_approach', 'roam_mark', 'roam_seen_now', 'roam_free', 'roam_explore'}   # ROAM-SEARCH-01 (a)(12-11, 4): 뒤에 얹은 판
    ROAM_FNS = ROAM_FNS | {'pick_lying'}   # J1-DIAG-01(12-11, 「VLA 261211 3」): 뒤에 얹은 --lying-j1(pick_lying 안, 기본 꺼짐)
    ok(sorted(k for k in fn if fb.get(k) != fn[k] and k not in ROAM_FNS) == ['bin_reloc', 'deliver'], 'S6 기준 판 대비 main 안 바뀐 함수 = bin_reloc·deliver뿐(새 함수는 deliver 안, 뒤에 얹은 ROAM 함수 제외)')
    mb = {n.name: ast.dump(n) for n in BT.body if isinstance(n, ast.FunctionDef)}
    mc = {n.name: ast.dump(n) for n in tree.body if isinstance(n, ast.FunctionDef)}
    ok(sorted(k for k in mc if mb.get(k) != mc[k]) == ['main', 'ms_inits', 'ms_others', 'se2_gap', 'thin_near_groups'], 'S7 모듈 함수: main(위 S6) + 새 3개 + thin_near_groups만')
    sb = ast.dump(nested('scan_xy', BT)); sc = ast.dump(nested('scan_xy'))
    ok(sb == sc, 'D2 scan_xy는 기준과 같음(판단 입력·돌려주는 점 그대로)')
else:
    ok(False, f'S6 기준 파일 없음 {BASE}')

# ---- (d) FOOT 빼기는 기록만
x = np.array([-0.05, -0.08, 0.30, 0.31, 0.50]); y = np.array([-0.105, -0.095, 0.0, 0.0, 0.40])
keep = np.array([False, False, False, False, True])
gs = M['thin_near_groups'](x, y, keep)
gs0 = M['thin_near_groups'](x, y, keep, foot=None)
F_ = M['FOOT']
ok(all(not (F_[0] <= g_['x'] <= F_[1] and F_[2] <= g_['y'] <= F_[3]) for g_ in gs) and len(gs0) == 3 and len(gs) == 1,
   f'D1 차체 FOOT 안 점(112820 r .116~.126 꼴) 묶음에서 빠짐({len(gs0)}→{len(gs)})')
tng = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'thin_near_groups')
dflt = ast.literal_eval(tng.args.defaults[-1])
ok(tuple(dflt) == tuple(F_), f'D3 thin_near_groups 기본 foot {dflt} = FOOT {F_}')
lk = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'lidar_cluster_keep')
ok('foot' not in ast.get_source_segment(SRC, lk).lower(), 'D4 lidar_cluster_keep(판단)은 FOOT와 무관')

print(f'FAILS {len(FAIL)}')
sys.exit(1 if FAIL else 0)
