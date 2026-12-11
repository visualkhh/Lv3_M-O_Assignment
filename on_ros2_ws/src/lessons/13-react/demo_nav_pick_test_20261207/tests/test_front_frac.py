"""FRONT-FRAC-01 시험(12-11, 「VLA 261210 4」): search_spin의 reloc_front_check와 bin_reloc 연결.
사용: python3 test_front_frac.py [search_spin.py] [artifacts 폴더] — 인자 없으면 ../pi/search_spin.py(복사 트리 tests/ 안)."""
import ast, json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
SS = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / 'pi' / 'search_spin.py'
ART = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE.parents[3] / 'artifacts'   # 저장소 뿌리 artifacts(PC 원본·팀 clone 모두): tests→데모→13-react→lessons→뿌리
if not (ART / 'mission_run_v2').is_dir():   # 시험 복사 트리에서 돌릴 때는 PC 원본을 씀
    ART = Path.home() / 'waffle-mpx-lyrical' / 'artifacts'
for _p in (Path.home() / 'waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi', HERE.parent / 'pi', SS.parent):
    sys.path.insert(0, str(_p))   # nav_seen: 후보와 같은 폴더(복사 트리)가 있으면 그것, 없으면 공유 pi/
import nav_seen as NS  # noqa: E402
SRC = SS.read_text(encoding='utf-8')
tree = ast.parse(SRC)
nodes = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name == 'reloc_front_check') or
         (isinstance(n, ast.Assign) and any(getattr(t, 'id', '') in ('BIN_REF_MIN', 'RELOC_MAX_D', 'RELOC_MAX_TH', 'RELOC_FRONT_DEG') for t in n.targets))]
G = dict(np=np, math=math, NS=NS)
exec(compile(ast.Module(nodes, []), 'search_spin', 'exec'), G)
F = G['reloc_front_check']
FAIL = []


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


def judge(A, B, Pr, Pc, center, n):
    """bin_reloc와 같은 순서: 전체 정합 → 정면 짝 품질 → 수거함 상자 짝 → 보정 크기."""
    D = NS.se2_inv(Pr) @ Pc
    T, rms, frac = NS.icp2d(A, B, init=NS.se2_xyth(D))
    fc = F(A, B, T, Pr, center, n)
    q, why = NS.icp_ok(T, rms, fc['frac_front'], D, check_odom=False)
    if q and fc['n_bin_ok'] < G['BIN_REF_MIN']:
        q, why = False, 'bin'
    Gd = NS.drift_G(Pr, D, T)
    sh = math.dist(NS.apply_pt(Gd, center), center)
    th = abs(NS.se2_xyth(Gd)[2])
    size = sh <= G['RELOC_MAX_D'] and th <= G['RELOC_MAX_TH']
    return dict(q=q, why=why, frac=frac, fc=fc, sh=sh, th=math.degrees(th), accept=q and size)


def load(run):
    d = ART / 'mission_run_v2' / f'run_20261211T{run}'
    r = json.loads((d / f'binref_20261211T{run}.json').read_text())
    c = json.loads((d / f'binreloc_20261211T{run}.json').read_text())
    P0 = np.array(r['P'])
    Pr = np.array(c['ref_P'])
    Gc = Pr @ NS.se2_inv(P0)   # 기준 뒤 LO 누적 보정(lo_apply가 REF P와 수거함에 같은 G를 곱함)
    center = np.array(NS.apply_pt(Gc, r['B']['center']))
    n = np.array(NS.apply_dir(Gc, r['B']['n']))
    return np.array(r['pts'])[:, :2], np.array(c['pts'])[:, :2], Pr, np.array(c['P']), center, n


ok(G['RELOC_FRONT_DEG'] == 90.0, 'C1 RELOC_FRONT_DEG 90')
M0 = {'math': math, 'np': np}   # C2: NS 없이 모듈 문장만 실행해도 정의돼야 함(test_bin_deliver 방식)
for _n in nodes:
    exec(compile(ast.Module([_n], []), 'search_spin', 'exec'), M0)
ok('reloc_front_check' in M0, 'C2 NS 없이도 reloc_front_check 정의됨(기본값에 NS 안 씀)')
import inspect  # noqa: E402
_d = {k: v.default for k, v in inspect.signature(F).parameters.items() if v.default is not inspect._empty}
_n = {k: v.default for k, v in inspect.signature(NS.bin_box_count).parameters.items() if v.default is not inspect._empty}
_hd = [n for n in tree.body if isinstance(n, ast.Assign) and any(getattr(t, 'id', '') == 'BIN_HALF_DEPTH' for t in n.targets)]
_M1 = {}
exec(compile(ast.Module(_hd, []), 'search_spin', 'exec'), _M1)
ok(_d['half_depth'] == _n['half_depth'] == _M1.get('BIN_HALF_DEPTH') and _d['half_w'] == _n['half_w'] and _d['pad'] == _n['pad'],
   f"C3 상자 치수 = NS.bin_box_count·BIN_HALF_DEPTH(깊이 반 {_d['half_depth']}·폭 반 {_d['half_w']}·pad {_d['pad']})(Lv3 작은 것)")
ok(_d['pair_d'] == NS.ICP_PAIR_D, f"C4 기본 pair_d {_d['pair_d']} = NS.ICP_PAIR_D")
try:
    A, B, Pr, Pc, c, n = load('112820')
    j = judge(A, B, Pr, Pc, c, n)
    ok(j['frac'] < NS.ICP_PAIR_MIN, f"R1 112820 전체 짝 {j['frac']:.3f} < .85(실물에서 거부된 값 재현)")
    ok(j['fc']['frac_front'] > NS.ICP_PAIR_MIN and j['q'], f"R2 112820 정면 짝 {j['fc']['frac_front']:.3f} > .85 → 품질 통과")
    ok(j['fc']['n_bin_ok'] >= G['BIN_REF_MIN'], f"R3 112820 수거함 상자 짝 점 {j['fc']['n_bin_ok']}(상자 안 {j['fc']['n_bin_now']}) ≥ 8")
    ok(j['accept'] and j['sh'] < 0.03, f"R4 112820 받아들임, 보정 {j['sh']:.3f} m·{j['th']:.2f}°")
    # 수거함이 옮겨진 경우: 지금 scan에서 기억한 수거함 상자 안 점을 .40 m 옆으로 옮김
    D = NS.se2_inv(Pr) @ Pc
    T0, _, _ = NS.icp2d(A, B, init=NS.se2_xyth(D))
    P = NS.se2_apply_pts(Pr @ T0, B)
    nv = n / np.linalg.norm(n)
    v = P - c
    inb = (np.abs(v @ nv) <= 0.128) & (np.abs(v @ np.array([-nv[1], nv[0]])) <= 0.16)
    tv = np.array([-nv[1], nv[0]]) * 0.40
    Bm = B.copy()
    Bm[inb] = NS.se2_apply_pts(NS.se2_inv(Pr @ T0), P[inb] + tv)
    jm = judge(A, Bm, Pr, Pc, c, n)
    ok(not jm['accept'], f"R5 수거함 .40 m 옮김 → 거부({jm['why'][:40]}, 상자 짝 {jm['fc']['n_bin_ok']}, 정면 짝 {jm['fc']['frac_front']:.3f})")
    # 정면에 사람: 로봇과 수거함 사이 왼쪽 앞(.35, .30) 30점 덩어리 → 정면 짝이 모자라 거부
    th = np.linspace(-0.25, 0.25, 30)
    Bp = np.vstack([B, np.c_[0.35 + 0.05 * np.cos(th * 6), 0.30 + 0.15 * th / 0.25]])
    jp = judge(A, Bp, Pr, Pc, c, n)
    ok(not jp['q'] and jp['fc']['frac_front'] < NS.ICP_PAIR_MIN, f"R6 정면 왼쪽 앞 30점 덩어리 → 정면 짝 {jp['fc']['frac_front']:.3f} < .85로 거부")
    # 수거함 가까이(.60~.70 m) 덩어리는 정합 rms가 커져(> .012) 거부된다(짝은 수거함·벽 점과 섞여 높게 나옴)
    Bq = np.vstack([B, np.c_[0.70 + 0.05 * np.cos(th * 6), 0.15 * th / 0.25]])
    jq = judge(A, Bq, Pr, Pc, c, n)
    ok(not jq['q'] and 'rms' in jq['why'], f"R6b 수거함 앞 .70 m 덩어리 → 거부({jq['why'][:30]})")
except FileNotFoundError as e:
    print(f'SKIP R1~R6 112820 기록 없음 {e}')
try:
    A, B, Pr, Pc, c, n = load('105913')
    j = judge(A, B, Pr, Pc, c, n)
    ok(j['q'] and not j['accept'] and j['sh'] > G['RELOC_MAX_D'],
       f"R7 105913 정면 짝 {j['fc']['frac_front']:.3f} 품질 통과, 보정 {j['sh']:.3f} m·{j['th']:.1f}°는 한계 밖이라 그대로 거부(13)")
except FileNotFoundError as e:
    print(f'SKIP R7 105913 기록 없음 {e}')
# 가짜: 뒤쪽 점만 다르면 정면 짝은 그대로
rng = np.random.default_rng(3)
A = np.c_[np.linspace(0.5, 2.0, 120), np.full(120, 0.8)]
A = np.vstack([A, np.c_[np.linspace(0.5, 2.0, 120), np.full(120, -0.8)], np.c_[np.full(80, 2.0), np.linspace(-0.8, 0.8, 80)]])
B = A + rng.normal(0, 0.003, A.shape)
Bb = np.vstack([B, np.c_[-0.7 + rng.normal(0, 0.02, 40), rng.normal(0, 0.05, 40)]])
f1 = F(A, Bb, np.eye(3), np.eye(3), (2.1, 0.0), (-1.0, 0.0))
ok(f1['frac_front'] > 0.99 and f1['frac_all'] < 0.92 and f1['n_all'] == len(Bb), f"S1 뒤쪽 40점: 전체 {f1['frac_all']:.3f}, 정면 {f1['frac_front']:.3f}")
ok(f1['n_bin_now'] > 0 and f1['n_bin_ok'] == f1['n_bin_now'], f"S2 상자 안 점 {f1['n_bin_now']}개 모두 짝")
f2 = F(A, np.zeros((0, 2)), np.eye(3), np.eye(3), (2.1, 0.0), (-1.0, 0.0))
ok(f2['frac_front'] == 0.0 and f2['n_bin_ok'] == 0, 'S3 지금 점 0개 → 짝 0(거부 쪽)')
# 연결
i0 = SRC.index('    def bin_reloc():')
blk = SRC[i0:SRC.index('    def bin_near(', i0)]
ok("fc = reloc_front_check(ref['pts'], pts, T, ref['P'], BREF[0]['center'], BREF[0]['n'], pair_d=NS.ICP_PAIR_D)" in blk, 'L1 bin_reloc가 전체 정합 T로 reloc_front_check를 부름')
ok("NS.icp_ok(T, rms, fc['frac_front'], D, check_odom=False)" in blk, 'L2 품질 판정 짝 = 정면 짝')
ok("fc['n_bin_ok'] < BIN_REF_MIN" in blk, 'L3 수거함 상자 짝 점 막이')
ok('icp_remote(ref[\'pts\'], pts, NS.se2_xyth(D))' in blk, 'L4 정합은 전체 scan 그대로')
ok("frac_front=round(fc['frac_front'], 3)" in blk and "n_bin_ok=fc['n_bin_ok']" in blk, 'L5 RUNLOG에 전체·정면 짝과 상자 점 기록')
ok('if sh > RELOC_MAX_D or abs(th) > RELOC_MAX_TH:' in blk, 'L6 보정 크기 한계 그대로')
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
