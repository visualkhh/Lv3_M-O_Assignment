"""BIN-RELOC-02 끝까지 가짜 시험(12-11, Lv3 코드 조건 1): 큰 보정 받음 → 고친 정렬점으로 다시 감 → 두 번째 재고정 작은 보정 통과 → 넣기(0).
공유 test_bin_deliver.py의 하네스(run_deliver 정의까지)를 그대로 읽어 쓰고, 가짜 정합만 '시작값을 따르지 않는' 참 수거함 세계로 바꾼다.
  가짜 정합: 첫 정합 때 기억한 수거함 + (dx, dy, dθ) = 참 수거함(고정). 정합 답 T는 지금 차체 자리(odom)와 지금 기억값으로만 정해지고
  시작값(init)은 안 씀 → 시작점 8개가 같은 답. lo_apply로 기억값이 참으로 고쳐지면 다음 정합은 보정 0.
확인: ① 큰 보정 lo_apply 1번(두 번째 재고정의 작은 보정 lo_apply는 기존 Q4 경로) ② 큰 보정 뒤 두 번째 정합 전까지 바퀴 명령은
모두 carry_goto(follow_route) 또는 rotate 안 ③ 넣기 전 bin_final 판정이 그대로 돌고 넣기·0.
사용: python3 test_bin_reloc2_e2e.py [search_spin.py] [test_bin_deliver.py] — 인자 없으면 같은 폴더(복사 트리 tests/)의 test_bin_deliver.py와 ../pi/search_spin.py."""
import ast, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
TBD = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / 'test_bin_deliver.py'
if not TBD.exists():
    TBD = Path.home() / 'waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/tests/test_bin_deliver.py'
SS = Path(sys.argv[1]) if len(sys.argv) > 1 else None
FAIL = []


def ok(c, msg, info=''):
    print(('PASS ' if c else 'FAIL ') + msg, info)
    if not c:
        FAIL.append(msg)


text = TBD.read_text(encoding='utf-8')
t0 = ast.parse(text)
rd = next(n for n in t0.body if isinstance(n, ast.FunctionDef) and n.name == 'run_deliver')
lines = text.split('\n')
pre = '\n'.join(lines[:rd.end_lineno])
# 1) 가짜 정합 바꾸기
i0 = pre.index('    def fake_icp(')
i1 = pre.index('    FNS = types.SimpleNamespace(', i0)
FAKE = '''    def fake_icp(A, Bp, init=(0.0, 0.0, 0.0), **k):   # BIN-RELOC-02 e2e: 시작값을 따르지 않는 가짜 정합(참 수거함 세계)
        st['rechecked'] = True
        if E2E is not None:
            E2E['ev'].append(('icp',))
        if reloc[0] == 'fail':
            st['icp_frac'] = 0.0
            return NS.se2(*init), float('inf'), 0.0
        _, dx, dy, dth, piv = reloc
        Bm = env['BREF'][0]
        if 'true_bin' not in st:          # 첫 정합 때 기억값 + (dx, dy, dθ) = 참 수거함(이후 고정)
            st['true_bin'] = ((Bm['center'][0] + dx, Bm['center'][1] + dy), math.atan2(Bm['n'][1], Bm['n'][0]) + math.radians(dth))
        (cx, cy), a_t = st['true_bin']
        a_m = math.atan2(Bm['n'][1], Bm['n'][0])
        Gd = NS.se2(cx, cy, a_t - a_m) @ NS.se2(-Bm['center'][0], -Bm['center'][1], 0.0)   # 기억 중심 → 참 중심, 방향도 참으로
        Pr = env['REF'][0]['P']
        Dn = NS.se2_inv(Pr) @ NS.se2(st['x'], st['y'], st['yaw'])   # 지금 자리(시작값 아님)
        st['icp_frac'] = 0.95
        return NS.se2_inv(Pr) @ NS.se2_inv(Gd) @ Pr @ Dn, 0.005, 0.95

'''
pre = pre[:i0] + FAKE + pre[i1:]
# 2) 계측(lo_apply·carry_goto·rotate·send 순서 기록)
j = pre.index('    front_pt = bin_front\n')
HOOK = '''    if E2E is not None:   # BIN-RELOC-02 e2e 계측
        _lo0, _cg0, _rot0, _send0 = env['lo_apply'], env['carry_goto'], env['rotate'], env['send']
        _depth = [0]

        def _lo(G_):
            c_ = env['BREF'][0]['center']
            E2E['ev'].append(('lo_apply', math.dist(NS.apply_pt(G_, c_), c_), abs(math.degrees(math.atan2(G_[1][0], G_[0][0])))))
            return _lo0(G_)

        def _cg(*a_, **k_):
            E2E['ev'].append(('carry_goto', a_[1] if len(a_) > 1 else k_.get('label')))
            _depth[0] += 1
            try:
                return _cg0(*a_, **k_)
            finally:
                _depth[0] -= 1

        def _rot(deg):
            E2E['ev'].append(('rotate', round(deg, 1)))
            _depth[0] += 1
            try:
                return _rot0(deg)
            finally:
                _depth[0] -= 1

        def _send(vx, wz):
            if vx or wz:
                E2E['ev'].append(('send', round(vx, 3), round(wz, 3), _depth[0]))
            return _send0(vx, wz)
        env.update(lo_apply=_lo, carry_goto=_cg, rotate=_rot, send=_send)
'''
pre = pre[:j] + HOOK + pre[j:]
pre = pre.replace('class Abort(Exception):', 'E2E = None\n\n\nclass Abort(Exception):', 1)
G = dict(__file__=str(TBD), __name__='tbd_prefix')
tree = ast.parse(pre)
for n in tree.body:
    if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call) and getattr(n.value.func, 'id', '') in ('check', 'print'):
        continue
    if isinstance(n, ast.For) and n.lineno > 56:   # 하네스에 필요 없는 미리 계산(B1 예측 등)
        continue
    exec(compile(ast.Module([n], []), str(TBD), 'exec'), G)
    if SS is not None and isinstance(n, ast.Assign) and any(getattr(t_, 'id', '') == 'SRC' for t_ in n.targets):
        G['SRC'] = SS   # 후보 파일로
print('search_spin', G['SRC'])
NS = G['NS']
run_deliver = G['run_deliver']
tr = [(0.0, 0.0)] + [(0.05 * k, 0.0) for k in range(1, 13)]
sf_area = (np.arange(-0.45, 1.2, 0.01), np.arange(-0.8, 0.9, 0.01))


def seen_full():
    sf = NS.SeenFloor()
    gx_, gy_ = np.meshgrid(*sf_area)
    P_ = np.c_[gx_.ravel(), gy_.ravel(), np.zeros(gx_.size)]
    sf.add_points(P_, np.zeros(len(P_)))
    return sf


def case(name, reloc, seen):
    E2E = dict(ev=[])
    G['E2E'] = E2E
    rc, log, rl, st, p1 = run_deliver(trail=tr, reloc=reloc, seen=seen)
    G['E2E'] = None
    ev = E2E['ev']
    big = next((r['bin_reloc_big'] for r in rl if 'bin_reloc_big' in r), None)
    ra = next((r['bin_realign'] for r in rl if 'bin_realign' in r), None)
    rels = [r['bin_reloc'] for r in rl if 'bin_reloc' in r]
    fin = next((r['bin_final'] for r in rl if 'bin_final' in r), None)
    los = [(i, e) for i, e in enumerate(ev) if e[0] == 'lo_apply']
    return dict(rc=rc, log=log, rl=rl, st=st, ev=ev, big=big, ra=ra, rels=rels, fin=fin, los=los)


# ---- E1: 참 수거함이 기억값보다 옆으로 .30 m(Q4 .20 초과, 상한 .50 안)
for name, reloc in (('옆 .30 m', ('ok', 0.0, 0.30, 0.0, None)), ('옆 .25 m·12°', ('ok', 0.0, 0.25, 12.0, None))):
    R = case(name, reloc, seen_full())
    rc, ev, big, ra, rels, fin, los = R['rc'], R['ev'], R['big'], R['ra'], R['rels'], R['fin'], R['los']
    print(f'   {name}: rc {rc}, 정합 {len(rels)}번 shift {[r["shift"] for r in rels]}, big {big and (big["ok"], big["n_other"], big["ms_dt"])}, '
          f'realign {ra and (ra["ok"], ra.get("len"), ra.get("align_d"))}, lo_apply {[(round(e[1], 3), round(e[2], 1)) for _, e in los]}')
    ok(rc == 0 and R['log']['grip'][-1][0] == '넣기/놓기', f'E0 {name}: 큰 보정 → 다시 감 → 넣기·종료 0', dict(rc=rc, grip=R['log']['grip'][-1:]))
    ok(big is not None and big['ok'] and big['n_other'] == 0 and len(big['starts']) == 8 and all(s_['ok'] for s_ in big['starts']),
       f'E1 {name}: 시작점 8개 모두 같은 답(시작값을 따르지 않는 정합)·큰 보정 받음')
    nbig = [e for _, e in los if e[1] > 0.20 or e[2] > 10.0]
    ok(len(nbig) == 1 and len(los) == 2 and los[1][1][1] < 0.02 and los[1][1][2] < 1.0,
       f'E2 {name}: 큰 보정 lo_apply 1번 + 두 번째 재고정(기존 Q4 경로) 작은 보정 1번뿐', [(round(e[1], 3), round(e[2], 2)) for _, e in los])
    ok(len(rels) == 2 and rels[0]['ok'] and rels[0]['shift'] > 0.20 and rels[1]['ok'] and rels[1]['shift'] < 0.02,
       f'E3 {name}: 첫 재고정 품질 통과·Q4 초과, 다시 간 정렬점 두 번째 재고정 작은 보정 통과', [(r['ok'], r['shift'], r['rot_deg']) for r in rels])
    ib = next(i for i, e in los if e[1] > 0.20 or e[2] > 10.0)
    i2 = next(i for i, e in enumerate(ev) if i > ib and e[0] == 'icp')
    win = ev[ib + 1:i2]
    sends = [e for e in win if e[0] == 'send']
    cg = [e for e in win if e[0] == 'carry_goto']
    ok(ra is not None and ra['ok'] and cg and sends and all(e[3] > 0 for e in sends),
       f'E4 {name}: 큰 보정 뒤 두 번째 정합 전까지 바퀴 명령 {len(sends)}개 모두 carry_goto(follow_route)·rotate 안, carry_goto {len(cg)}번',
       dict(outside=[e for e in sends if e[3] == 0][:3], cg=[e[1] for e in cg]))
    ok(fin is not None and abs(fin['lateral']) <= fin['lateral_limit'] and fin['inside'] >= 0.06 and fin.get('bin_half_w') == 0.12,
       f'E5 {name}: 넣기 전 bin_final 판정 그대로(옆 {fin and round(fin["lateral"], 3)} ≤ {fin and round(fin["lateral_limit"], 3)}, 안쪽 {fin and round(fin["inside"], 3)} ≥ .06)')
    tb = R['st']['true_bin'][0]
    used = next(r['bin_reloc_used'] for r in R['rl'] if 'bin_reloc_used' in r)
    ok(math.dist(used['center'], tb) < 0.005, f'E6 {name}: 넣을 때 쓴 수거함 중심 = 참 수거함({[round(v, 3) for v in used["center"]]} vs {[round(v, 3) for v in tb]})')
    ok('binrealign' in R['log']['photos'], f'E7 {name}: 사진 binrealign')

# ---- E8: 본 바닥 지도 없음 → 다시 갈 길 없음 → 13, 큰 보정 뒤 바퀴 0
R = case('지도 없음', ('ok', 0.0, 0.30, 0.0, None), NS.SeenFloor())
ib = next((i for i, e in R['los'] if e[1] > 0.20), None)
after = [e for e in R['ev'][ib + 1:] if e[0] == 'send' and e[1] > 0] if ib is not None else []
ok(R['rc'] == 13 and R['ra'] is not None and not R['ra']['ok'] and not any('bin_final' in r for r in R['rl']) and not after,
   'E8 본 바닥 길 없음 → 13·넣기 없음·큰 보정 뒤 전진 0', dict(rc=R['rc'], why=R['ra'] and R['ra'].get('why')))
# ---- E9: .55 m(상한 밖) → ICP 8번 안 돌리고 13
R = case('옆 .55 m', ('ok', 0.0, 0.55, 0.0, None), seen_full())
ok(R['rc'] == 13 and R['big'] is not None and not R['big']['ok'] and 'starts' not in R['big'] and len(R['los']) == 0,
   'E9 옆 .55 m(상한 .50 밖) → 13·lo_apply 0·시작점 ICP 0')
# ---- E10: 작은 보정(.10)은 큰 보정 경로 안 탐(기존과 같음)
R = case('옆 .10 m', ('ok', 0.0, 0.10, 0.0, None), seen_full())
ok(R['rc'] == 0 and R['big'] is None and R['ra'] is None and len(R['los']) == 1, 'E10 옆 .10 m → 기존 Q4 경로(큰 보정·다시 가기 없음)·0')
print(f'FAILS {len(FAIL)}')
sys.exit(1 if FAIL else 0)
