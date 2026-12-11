"""ROAM-SEARCH-02 시험. 사용: python3 test_roam2.py [search_spin.py] [roam_mem.py 폴더]
R  roam_mem v2 순수 계산(합집합·blob_fits·mark_not·화면 안(FK·공장 K·±.8°)·물품 없음 칸·경기장·안 본 칸·보기 자리·길 자르기·v1/v2 파일)
A  search_spin 후보의 roam_visit·roam_approach·roam_mark·roam_explore를 떼어 가짜 로봇으로(다가가며 확인·대상 아님·판정 못 함·투명·탐색)
P  문장 확인(--mem 없으면 새 이름 안 거침·search_cont 바퀴·LO G)
W  realmap A/B/C 가짜 세계(광선 깊이·실제 nav_seen.SeenFloor·실제 후보 함수): 콜라 세움→포켓볼 눕힘→초코 눕힘 미션 한 번(기억 이어 씀)
   지표: 찾음, 거짓 '대상 아님' 0, 낮은 누운 물품 칸이 '물품 없음'(E)이 안 됨, 보기 자리 수, 길 길이, 남은 안 본 칸.
결과 JSON: 이 파일 옆 test_roam2_result.json."""
import ast, json, math, os, sys, tempfile, types
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
IN_TREE = (HERE.parent / 'pi' / 'roam_mem.py').exists()
ROOT = next((q for q in HERE.parents if (q / 'artifacts' / 'realmap_world_v1').is_dir()), Path('/home/pa4/waffle-mpx-lyrical'))
PI = HERE.parent / 'pi' if IN_TREE else ROOT / 'lessons/13-react/demo_nav_pick_test_20261207/pi'
SS = Path(sys.argv[1]) if len(sys.argv) > 1 else (PI / 'search_spin.py' if IN_TREE else HERE / 'merged_search_spin.py')
sys.path.insert(0, str(Path(sys.argv[2]) if len(sys.argv) > 2 else (PI if IN_TREE else HERE)))
import roam_mem as RM  # noqa: E402
sys.path.insert(1, str(PI))
import nav_seen as NS  # noqa: E402
CAM = json.load(open(ROOT / 'artifacts/roam_v2/cam_fixture.json'))
K = np.asarray(CAM['K']); W_, H_ = CAM['W'], CAM['H']
FAIL, OUT = [], {}


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


def rx(deg):
    return RM._rx(deg)


def se3(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.0]])


TB = {k: np.asarray(CAM['T_base_cam_' + k]) @ rx(4.35) for k in ('front', 'look')}   # cam_fix(4.35°) 적용(search_spin과 같음)
ITEM_TOP = {'coke250': dict(standing=0.133, lying=0.0525), 'pokeball_soda220_label': dict(standing=0.170, lying=0.0528),
            'pokeball_soda220_nolabel': dict(standing=0.170, lying=0.0528), 'chocoemong190_choco': dict(standing=0.118, lying=0.045)}
HALF_W = {'coke250': 0.02625, 'pokeball_soda220_label': 0.0264, 'pokeball_soda220_nolabel': 0.0264, 'chocoemong190_choco': 0.031}


def item_cyl(k, o):
    t = ITEM_TOP.get(k, {})
    if t.get(o) is None:
        return None
    return (t['standing'] / 2 if o == 'lying' else HALF_W.get(k, 0.031)), t[o]


def top_lim(k, o, tol=0.035, smin=0.062):
    e = ITEM_TOP.get(k, {}).get(o)
    if e is None:
        return None
    lo = e - tol
    if o == 'standing':
        lo = min(lo, smin)
    return max(0.02, lo), e + tol


# ================= R: 순수 계산 =================
kinds = RM.parse_kinds('coke250,pokeball_soda220_label:lying,chocoemong190_choco:lying')
ok(kinds == [('coke250', 'standing'), ('pokeball_soda220_label', 'lying'), ('chocoemong190_choco', 'lying')] and
   RM.parse_kinds('', 'coke250', 'standing') == [('coke250', 'standing')], 'R1 --mem-kinds 읽기(비면 실행 물품 하나)')
ut = RM.union_top(kinds, top_lim)
ok(abs(ut[0] - 0.02) < 1e-9 and abs(ut[1] - 0.168) < 1e-9, f'R2 꼭대기 합집합 {ut}')
cyl = RM.biggest_cyl(kinds, item_cyl)
ok(abs(cyl[0] - 0.085) < 1e-9 and abs(cyl[1] - 0.133) < 1e-9, f'R3 화면 안 원기둥 = (누운 포켓볼 길이 절반, 세운 콜라 높이) {cyl}')
it = dict(xy=(0, 0), n=3, top=0.05, top_lo=0.045, top_hi=0.055, red=0.02, cut=False)
ok(RM.blob_fits(it, top_lim('pokeball_soda220_label', 'lying')) and not RM.blob_fits(it, top_lim('coke250', 'standing')),
   'R4 blob_fits: 누운 높이 덩어리는 누운 포켓볼 실행엔 맞고 세운 콜라 실행엔 안 맞음')
ok(RM.blob_fits(dict(it, top=0.05, top_lo=0.05, top_hi=0.05, cut=True), top_lim('coke250', 'standing')),
   'R5 위가 잘린 적 있으면 하한은 안 봄(멀리서 꼭대기가 화면 밖)')
ok(not RM.blob_fits(dict(it, top_lo=.13, top_hi=.13, red=0.02), top_lim('coke250', 'standing'), 0.08) and
   RM.blob_fits(dict(it, top_lo=.13, top_hi=.13, red=None), top_lim('coke250', 'standing'), 0.08), 'R6 빨강은 잰 값이 있을 때만 거름')
m = RM.Mem()
for _ in range(3):
    m.add_blob((1.0, 0.0), 1.2, 0.05, 0.13, 'bin_look', red=0.3)
m.add_blob((1.0, 0.01), 1.2, 0.05, 0.10, 'item_far', cut=True)
b = m.items[0]
ok(b['n'] == 4 and b['top_lo'] == 0.10 and b['top_hi'] == 0.13 and b['red'] == 0.3 and b['cut'], 'R7 add_blob: 꼭대기 범위·빨강 최댓값·잘림 누적')
ok(m.mark_not((1.0, 0.0), 'coke250') == 1 and m.hints(kind='coke250') == [] and len(m.hints(kind='pokeball_soda220_label')) == 1,
   'R8 대상 아님: 지우지 않고 그 종류만 뺌(다른 종류 실행엔 힌트)')
m.mark_not((1.0, 0.0), 'pokeball_soda220_label')
ok(m.prune_not({'coke250', 'pokeball_soda220_label', 'chocoemong190_choco'}) == 0 and m.prune_not({'coke250', 'pokeball_soda220_label'}) == 1 and not m.items,
   'R8b 미션 물품 모두가 대상 아님이면 그 덩어리를 지움(Lv3 판정 1), 하나라도 남으면 둠')
for _ in range(3):
    m.add_blob((1.0, 0.0), 1.2, 0.05, 0.13, 'bin_look', red=0.3)
m.add_blob((1.0, 0.01), 1.2, 0.05, 0.10, 'item_far', cut=True)
m.mark_not((1.0, 0.0), 'coke250')
# 화면 안
T0 = TB['front']
d_ok = [round(d, 2) for d in np.arange(0.2, 1.6, 0.01) if RM.in_view(T0, K, W_, H_, (d, 0.0), 0.02625, 0.133)]
OUT['in_view_coke_front'] = [min(d_ok), max(d_ok)]
ok(0.25 < min(d_ok) < 0.50 and 0.75 < max(d_ok) < 1.05, f'R9 정면 자세 세운 콜라 전체 화면 안 거리 {OUT["in_view_coke_front"]}(fov.txt 위 잘림 1.0과 맞음)')
ok(RM.in_view(T0, K, W_, H_, (0.6, 0.0), 0.0265, 0.133, tilts=(0,)) and not RM.in_view(T0, K, W_, H_, (0.6, 0.6), 0.0265, 0.133),
   'R10 옆으로 벗어난 물품은 화면 밖')
vr = RM.view_ring(T0, K, W_, H_, *cyl)
OUT['view_ring'] = vr
ok(vr is not None and vr[0] >= 0.35 and vr[1] <= 0.90, f'R11 보기 고리 {vr}')
# 물품 없음 칸
chk = RM.Checked()
Tw = se3(0, 0, 0) @ T0
P = np.array([[x, y, 0.0] for x in np.arange(0.3, 1.0, 0.01) for y in np.arange(-0.3, 0.3, 0.01)])
h = np.zeros(len(P))
lying = (np.hypot(P[:, 0] - 0.6, P[:, 1]) < 0.03)
h[lying] = 0.045
ne, nj = chk.mark(P, h, (0, 0), Tw, K, W_, H_, cyl)
kl = chk.key((0.6, 0.0))
ok(ne > 50 and nj >= 1 and kl in chk.J and kl not in chk.E, f'R12 누운 초코(.045) 칸은 물품 없음(E)이 아니고 판정 칸(J), 빈 바닥 칸 E {ne}')
ok(all(math.hypot(*c) >= 0.35 - 0.02 and math.hypot(*c) <= 0.90 + 0.02 for c in chk.centers(chk.E)), 'R13 E는 고리 .35~.90 안만')
ok(chk.mark(P, None, (0, 0), Tw, K, W_, H_, cyl) == (0, 0), 'R14 바닥 평면 못 맞춘 장(h None)은 표시 안 함')
G = NS.se2(0.05, -0.02, math.radians(3))
c0 = chk.centers([kl])[0]; chk.drift(G)
ok(np.allclose(chk.centers([kl])[0], NS.apply_pt(G, c0)), 'R15 LO 보정 G로 칸도 같이 옮김')
# 경기장
ar = RM.Arena.from_start()
L = ar.to_layout([(0.0, 0.0)])[0]
ok(np.allclose(L, (0.55, 0.55)), 'R16 출발 ▶ = odom 원점 = 설치도 (.55,.55)')
ok(ar.inside([(0.0, 0.0)])[0] and not ar.inside([(-0.48, 0.0)])[0], 'R17 서벽(x .075)+.10 안쪽만 경기장')
wallW = np.array([(0.075 - 0.55 - 0.15, y - 0.55) for y in np.arange(0.3, 1.7, 0.02)])   # 서벽이 15 cm 바깥에
sc = ar.side_check(wallW)
ok(sc['W']['status'] == '다름' and abs(ar.excl['W'] - 0.25) < 0.01 and sc['E']['status'] == '안 보임', f'R18 라이다 서벽 15 cm 다름 → 그 띠 뺌 {sc["W"]}')
ok(not ar.inside([(0.075 - 0.55 + 0.20, 0.3)])[0], 'R19 뺀 띠(.25) 안은 탐색 안 함')
ar2 = RM.Arena.from_start(); ar2.side_check(wallW + [0.15, 0])
ok(ar2.sides['W']['status'] == 'ok' and not ar2.excl, 'R20 라이다 벽이 설치도와 맞으면 그대로')
# 안 본 칸·보기 자리
chk2 = RM.Checked(); ar3 = RM.Arena.from_start()
keys, todo = RM.todo_cells(chk2, ar3)
ok(len(todo) > 4000 and ar3.inside(todo).all(), f'R21 처음 안 본 칸 = 경기장 전체 {len(todo)}')
spots = RM.spot_candidates(ar3, lambda p: True, (0, 0))
sc2 = RM.score_spots(spots, todo, (0.4, 0.8), None, (0, 0))
ok(len(spots) > 20 and sc2[0]['gain'] >= sc2[-1]['gain'] and sc2[0]['gain'] > RM.GAIN_MIN, f'R22 보기 자리 점수(최고 {sc2[0]["gain"]})')
wall = np.array([(1.0, y) for y in np.arange(-1, 1, 0.01)])
vm = RM.visible_mask((0, 0), np.array([[0.8, 0], [1.2, 0]]), wall, 2.0)
ok(vm.tolist() == [True, False], 'R23 라이다 벽 뒤 칸은 안 보임')
seg, last = RM.route_prefix((0, 0), [(1.0, 0.0), (1.0, 1.0)], 0.30)
ok(not last and np.allclose(seg[-1], (0.30, 0)) and RM.route_prefix((0, 0), [(0.3, 0)], 0.30)[1], 'R24 길 STEP(.30)씩 자르기')
seg, last = RM.route_prefix((0.8, 0), [(1.0, 0.0), (1.0, 1.0)], 0.30)
ok(np.allclose(seg, [(1.0, 0), (1.0, 0.1)]), 'R25 꺾이는 길도 길이로 자름')
tmp = tempfile.mkdtemp(dir=os.environ.get('TMPDIR', '/tmp'))
fp = os.path.join(tmp, 'm.json')
m.chk = chk; m.arena = ar
m.save(fp, 'L1')
mm, why = RM.Mem.load(fp, 'L1')
ok(mm.chk is not None and mm.chk.E == chk.E and mm.arena.excl == ar.excl and mm.items[0]['not_for'] == ['coke250'] and '물품 없음 칸' in why,
   'R26 v2 파일: 물품 없음 칸·경기장·대상 아님 표시 그대로 읽음')
d1 = json.load(open(fp)); d1['v'] = 1
for k in ('chk', 'arena'):
    d1.pop(k)
for itx in d1['items']:
    for k in ('top_lo', 'top_hi', 'red', 'cut', 'not_for'):
        itx.pop(k, None)
json.dump(d1, open(fp, 'w'))
mm, why = RM.Mem.load(fp, 'L1')
ok(mm.chk is None and len(mm.hints(crit=lambda it: RM.blob_fits(it, top_lim('coke250', 'standing')), kind='coke250')) == 1,
   'R27 v1 파일(17a65a71이 쓴 것)도 읽음(새 칸은 없이)')

# ================= 후보 함수 떼기 =================
SRC = SS.read_text()
mod = ast.parse(SRC)
main = next(n for n in mod.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
FN = {q.name: q for q in main.body if isinstance(q, ast.FunctionDef)}
need = ['roam_visit', 'roam_approach', 'roam_mark', 'roam_explore', 'roam_free', 'roam_seen_now', 'roam_collect']
ok(all(n in FN for n in need), f'P0 후보에 새 함수 {need}')
CODE = {n: compile(ast.Module([FN[n]], []), n, 'exec') for n in need}


class Blocked(Exception):
    pass


# ================= 가짜 세계(광선 깊이) =================
class World:
    """odom 평면. blocked(p)=벽·칸막이. items=[dict(kind, ori, xy, top, r, red)]. 광선: 화면 4 px 간격(depth_to_odom step 4) → 처음 닿는 바닥·벽·물품."""

    def __init__(self, blocked, items):
        self.blocked = blocked
        self.items = items

    def frame(self, pose, pose_kind='front', step=4, rng=3.0):   # search_spin depth_to_odom step 4(정렬 깊이 640×360)
        T = se3(*pose) @ TB[pose_kind]
        us, vs = np.meshgrid(np.arange(step / 2, W_, step), np.arange(step / 2, H_, step))
        d = np.stack([(us.ravel() - K[0, 2]) / K[0, 0], (vs.ravel() - K[1, 2]) / K[1, 1], np.ones(us.size)], 1)
        D = d @ T[:3, :3].T
        O = T[:3, 3]
        dxy = np.hypot(D[:, 0], D[:, 1])
        hd = np.arange(0.05, rng, 0.015)
        t = hd[None, :] / dxy[:, None]
        X = O[0] + t * D[:, 0:1]; Y = O[1] + t * D[:, 1:2]; Z = O[2] + t * D[:, 2:3]
        ev = np.zeros(X.shape, np.int8)
        ev[Z <= 0] = 1
        bl = self.blocked(X, Y)
        ev[(ev == 0) & bl & (Z <= 0.45)] = 2
        hit_id = -np.ones(X.shape, int)
        for i, itm in enumerate(self.items):
            if itm.get('gone'):
                continue
            inside = (np.hypot(X - itm['xy'][0], Y - itm['xy'][1]) <= itm['r']) & (Z <= itm['top']) & (Z > 0) & (ev == 0)
            ev[inside] = 3; hit_id[inside] = i
        first = np.argmax(ev > 0, 1)
        has = ev[np.arange(len(ev)), first] > 0
        rows = np.nonzero(has)[0]
        f = first[rows]
        e = ev[rows, f]
        Pt = np.stack([X[rows, f], Y[rows, f], Z[rows, f]], 1)
        fl = e == 1
        tf = -O[2] / D[rows[fl], 2]
        Pt[fl] = O + tf[:, None] * D[rows[fl]]
        Pt[fl, 2] = np.random.default_rng(len(Pt)).normal(0, 0.002, fl.sum())
        keep = np.linalg.norm(Pt - O, axis=1) <= rng
        Pt, e, hid = Pt[keep], e[keep], hit_id[rows, f][keep]
        seen_items = {}
        for i in set(hid[e == 3].tolist()):
            msk = (e == 3) & (hid == i)
            if msk.sum() >= 3:
                seen_items[i] = float(Pt[msk, 2].max())
        return T, Pt, Pt[:, 2].copy(), seen_items


def make_blocked(mp):
    RW = ROOT / 'artifacts/realmap_world_v1'
    man = json.load(open(RW / mp / 'manifest.json'))
    grid = np.load(RW / mp / 'collision_grid.npy')
    res_, (ox, oy, _) = man['resolution'], man['origin']
    deg, dx, dy = man['fit']['deg'], man['fit']['dx'], man['fit']['dy']
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    sx, sy = man['start_layout'][:2]

    def blocked(X, Y):
        Lx, Ly = np.asarray(X) + sx - dx, np.asarray(Y) + sy - dy
        mx, my = c * Lx + s_ * Ly, -s_ * Lx + c * Ly
        i = np.floor((my - oy) / res_).astype(int); j = np.floor((mx - ox) / res_).astype(int)
        out = np.ones(np.shape(i), bool)
        okk = (i >= 0) & (i < grid.shape[0]) & (j >= 0) & (j < grid.shape[1])
        out[okk] = grid[i[okk], j[okk]]
        return out
    zones = {z: (v['centre_layout'][0] - sx, v['centre_layout'][1] - sy) for z, v in man['zones'].items()}
    return blocked, zones


class Robot:
    """search_spin 후보 함수를 이 가짜 로봇 위에서 돌림."""

    def __init__(self, world, mem, run_item, run_ori, kinds_s, pose=(0.0, 0.0, 0.0), roam_views=RM.N_VIEW):
        self.w = world
        self.P = list(pose)
        self.log = dict(path=0.0, hits=0, confirms=[], looks=0, photos=[], rot=[])
        self.SEEN = NS.SeenFloor()
        self.mem = mem
        self.a = types.SimpleNamespace(item=run_item, orientation=run_ori, mem='x', roam_views=roam_views, mem_kinds=kinds_s)
        kinds_m = RM.parse_kinds(kinds_s, run_item, run_ori)
        self.ROAM = dict(visits=[])
        self.ROAM2 = dict(views=0, explore=[], not_target=[], undecided=[], chk_calls=0, chk_ms=0.0)
        self.CHK_CYL = [RM.biggest_cyl(kinds_m, item_cyl)]
        self.RUN_CYL = [item_cyl(run_item, run_ori)]
        lim = top_lim(run_item, run_ori)
        red = 0.08 if run_item == 'coke250' else None
        self.RUN_CRIT = [lambda it: RM.blob_fits(it, lim, red)]
        self.UNION = RM.union_top(kinds_m, top_lim)
        if mem.chk is None:
            mem.chk = RM.Checked()
        if mem.arena is None:
            mem.arena = RM.Arena.from_start()
        self.RUNLOG = []
        self.S = {'info': types.SimpleNamespace(k=K.ravel().tolist(), width=W_, height=H_), 'depth': []}
        self.clock = [0.0]
        g = dict(math=math, np=np, RM=RM, NS=NS, MEM=[mem], SEEN=[self.SEEN], ITEM_R_FAR=1.40, a=self.a, S=self.S, CARRY=[None],
                 OAR=types.SimpleNamespace(R_MAX=0.90, R_MIN=0.35, WIDTH_MIN=0.025, WIDTH_MAX=0.24), ROAM=self.ROAM, ROAM2=self.ROAM2,
                 RUNLOG=self.RUNLOG, RUN_CRIT=self.RUN_CRIT, RUN_CYL=self.RUN_CYL, CHK_CYL=self.CHK_CYL, CHK_T=[0.0, None], VIEW_RING=[None],
                 ROAM_FAR=(1e9, 1e9), ROUTE=[None], Blocked=Blocked, print=lambda *x, **k: None,
                 pose=lambda: tuple(self.P), follow_route=self.follow_route, rotate=self.rotate, confirm=self.confirm, cut_look=self.cut_look,
                 roam_seen_now=self.seen_now, save_photo=lambda *x, **k: self.log['photos'].append(x[0]), target_of=lambda r: r[0]['candidates'][0]['xy'],
                 stop=lambda: None, spin=lambda s: None, scan_xy=self.scan_xy, cam_fix=lambda T: T, tf_to_mat=lambda T: T,
                 buf=types.SimpleNamespace(lookup_transform=lambda *x, **k: TB['front']), Time=lambda: 0, Duration=lambda **k: 0,
                 time=types.SimpleNamespace(monotonic=self.mono))
        g['S']['info'].header = types.SimpleNamespace(frame_id='cam')
        for n in ('roam_visit', 'roam_approach', 'roam_mark', 'roam_explore', 'roam_free'):
            exec(CODE[n], g)
        self.g = g

    def mono(self):
        self.clock[0] += 1.0
        return self.clock[0]

    # --- 가짜 원시 동작 ---
    def follow_route(self, route, label, goal):
        for p in route:
            a_ = self.P[:2]
            n = max(2, int(math.dist(a_, p) / 0.01))
            xs = np.linspace(a_[0], p[0], n); ys = np.linspace(a_[1], p[1], n)
            for xx, yy in zip(xs, ys):   # 차체 원 .155 안 막힌 칸·물품 = 닿음
                ang = np.linspace(0, 2 * math.pi, 16, endpoint=False)
                if self.w.blocked(xx + 0.15 * np.cos(ang), yy + 0.15 * np.sin(ang)).any() or any(
                        not it.get('gone') and math.dist((xx, yy), it['xy']) < 0.155 + it['r'] for it in self.w.items):
                    self.log['hits'] += 1
                    break
            self.log['path'] += math.dist(a_, p)
            self.P[0], self.P[1] = p
            self.SEEN.mark_rect(self.P[0], self.P[1], math.atan2(p[1] - a_[1], p[0] - a_[0]))
        self.P[2] = goal[1]

    def rotate(self, deg):
        ang = np.linspace(0, 2 * math.pi, 24, endpoint=False)
        if self.w.blocked(self.P[0] + 0.20 * np.cos(ang), self.P[1] + 0.20 * np.sin(ang)).any():
            raise Blocked('회전 궤적 막힘')
        self.P[2] += math.radians(deg); self.log['rot'].append(round(deg))

    def look_frame(self, kind='front', mark=True):
        T, Pt, h, seen = self.w.frame(self.P, kind)
        for dth in (0.0, -5.0):   # search_spin seen_mark: 회전 5° 넘을 때마다 차체 칸(10° 간격 장 사이도)
            self.SEEN.mark_rect(self.P[0], self.P[1], self.P[2] + math.radians(dth))
        self.SEEN.add_points(Pt, NS.floor_heights(Pt) if len(Pt) > 200 else None)
        if mark:
            self.mem.chk.mark(Pt, h, self.P[:2], T, K, W_, H_, self.CHK_CYL[0])
        return T, seen

    def seen_now(self, wait=1.0):
        return self.look_frame()[0]

    def visible_run(self, T, near, near_r, rmax):
        for i, it in enumerate(self.w.items):
            if it.get('gone') or it['kind'] != self.a.item or it['ori'] != self.a.orientation:
                continue
            d = math.dist(self.P[:2], it['xy'])
            if near is not None and math.dist(it['xy'], near) >= near_r:
                continue
            if 0.35 <= d <= rmax and RM.in_view(T, K, W_, H_, it['xy'], it['r'] * 0.5, it['top'], tilts=(0,)):
                return i
        return None

    def confirm(self, kind, near=None, near_r=0.10, avoid=None, allow_grip_zone=False):
        T, _ = self.look_frame()
        i = self.visible_run(T, near, near_r, 0.90)
        self.log['confirms'].append((tuple(round(v, 2) for v in self.P[:2]), i))
        if i is None:
            return None, '10장 중 같은 자리 0장', []
        return [dict(ok=True, candidates=[dict(xy=self.w.items[i]['xy'], idx=i)])], '5/10장', []

    def cut_look(self, kind, c0, avoid, deg):
        self.log['looks'] += 1
        T, _ = self.look_frame('look')
        i = self.visible_run(T, c0['xy'], 0.10, 1.40)
        if i is None:
            return None, '보기 자세 10장 중 0장'
        return [dict(ok=True, candidates=[dict(xy=self.w.items[i]['xy'], idx=i)])], '보기 자세 5/10장'

    def scan_xy(self, raw=False):
        th = np.radians(np.arange(0, 360, 1.0)) + self.P[2]
        X, Y = [], []
        for a_ in th:
            for r in np.arange(0.12, 3.5, 0.02):
                x, y = self.P[0] + r * math.cos(a_), self.P[1] + r * math.sin(a_)
                if self.w.blocked(np.array([x]), np.array([y]))[0]:
                    X.append(r * math.cos(a_ - self.P[2])); Y.append(r * math.sin(a_ - self.P[2])); break
        return np.array(X), np.array(Y)

    # --- 회전 찾기(search_cont 한 바퀴를 줄여: 10°마다 한 장) ---
    def spin_search(self, pose_kind='front', every=10):
        """→ 찾은 물품 번호 또는 None. 기억: 합집합 덩어리(이 실행 물품 후보는 1.40 밖만, 보기 자세는 .50~2.0)."""
        rng = np.random.default_rng(int(1000 * (self.P[0] + 3 * self.P[1])) & 0xffff)
        for k in range(0, 360, every):
            self.P[2] += math.radians(every)
            T, seen = self.look_frame(pose_kind)
            for i, top_seen in seen.items():
                it = self.w.items[i]
                d = math.dist(self.P[:2], it['xy'])
                run = it['kind'] == self.a.item and it['ori'] == self.a.orientation
                lim = top_lim(self.a.item, self.a.orientation)
                cand = lim[0] <= it['top'] <= lim[1]
                if pose_kind == 'front' and run and 0.35 <= d <= 0.90 and RM.in_view(T, K, W_, H_, it['xy'], it['r'] * 0.5, it['top'], tilts=(0,)):
                    return i
                lo, hi = (0.50, RM.HINT_MAX) if pose_kind == 'look' else (0.35, RM.HINT_MAX)
                if not (lo <= d <= hi) or not (self.UNION[0] <= top_seen <= self.UNION[1] or top_seen < it['top'] - 0.01):
                    continue
                if pose_kind == 'front' and cand and d <= 1.40:
                    continue
                xy = (it['xy'][0] + rng.normal(0, 0.015), it['xy'][1] + rng.normal(0, 0.015))
                self.mem.add_blob(xy, d, 2 * it['r'], top_seen, 'bin_look' if pose_kind == 'look' else 'item_far', red=it['red'],
                                  cut=top_seen < it['top'] - 0.01)
            if k % 60 == 0:   # 깊이 잡음 한 장 덩어리(힌트가 되면 안 됨)
                th = self.P[2]; r = rng.uniform(0.6, 1.8)
                self.mem.add_blob((self.P[0] + r * math.cos(th) + rng.normal(0, .5), self.P[1] + r * math.sin(th) + rng.normal(0, .5)), r, .05, .1, 'item_far')
        return None

    def run(self, rounds=3):
        """search_cont 흐름: 보기 자세 한 바퀴(수거함 찾기) → 물품 찾기 바퀴 → 힌트 → 다음 보기 자리 …"""
        self.spin_search('look', 15)
        dismissed = []
        n_rounds = rounds + self.a.roam_views
        for rnd in range(n_rounds):
            i = self.spin_search('front')
            if i is not None:
                return i, 'spin', rnd
            res, moved = self.g['roam_visit']('item', dismissed, None)
            if res:
                return res[0]['candidates'][0]['idx'], 'hint', rnd
            if not moved and rnd + 1 < n_rounds:
                moved = self.g['roam_explore']('item', dismissed, None)
                if not moved and rnd + 1 >= rounds:
                    break
        return None, 'none', rnd


# ================= A: 가짜 로봇 단위 =================
def open_world(items):
    return World(lambda X, Y: (np.abs(np.asarray(X)) > 3.0) | (np.abs(np.asarray(Y)) > 3.0), items)


def itm(kind, ori, xy, red=0.0):
    r, top = item_cyl(kind, ori)
    if ori == 'standing':
        r = HALF_W[kind]
    else:
        r = top / 2 + 0.01   # 누운 물품 바닥 원(광선 시험용 근사: 지름 ≈ 높이)
    return dict(kind=kind, ori=ori, xy=xy, top=top, r=r, red=red)


def hint_robot(w, hxy, run=('coke250', 'standing'), kinds='coke250', n=3, top=0.13, red=0.3, P0=(0.0, 0.0, 0.0)):
    mem = RM.Mem()
    for _ in range(n):
        mem.add_blob(hxy, 1.6, .05, top, 'bin_look', red=red)
    rb = Robot(w, mem, run[0], run[1], kinds, pose=P0)
    for k in range(0, 360, 10):   # 출발 둘레 본 바닥(한 바퀴)
        rb.P[2] = math.radians(k); rb.look_frame()
    rb.P[2] = 0.0
    return rb, mem


w = open_world([itm('coke250', 'standing', (1.6, 0.0), red=0.3)])
rb, mem = hint_robot(w, (1.6, 0.0))
res, moved = rb.g['roam_visit']('item', [], None)
v = rb.ROAM['visits'][0]
ok(res is not None and moved and v['status'] == 'found' and len(v['steps']) >= 2 and rb.log['hits'] == 0,
   f'A1 먼 힌트(1.6 m) STEP씩 다가가며 확인해 찾음(멈춤 {len(v["steps"])}번, 보기 자세 {rb.log["looks"]}번)')
ok(v['steps'][0]['why'].startswith('아직 멂') and any(s['look'] for s in v['steps']), 'A2 1.40 밖은 확인 안 하고 다가감, .90~1.40은 보기 자세로 확인')
w = open_world([itm('chocoemong190_choco', 'standing', (1.6, 0.0), red=0.15)])
rb, mem = hint_robot(w, (1.6, 0.0), top=0.118, red=0.15)
res, moved = rb.g['roam_visit']('item', (dis := []), None)
v = rb.ROAM['visits'][0]
ok(res is None and v['status'] == 'not' and v['last_d'] <= RM.D_NOT and mem.items[0]['not_for'] == ['coke250'] and len(dis) == 1
   and rb.RUNLOG and 'roam_not_target' in rb.RUNLOG[0] and 'roamnot' in rb.log['photos'],
   f'A3 빨강 통과 초코(세움)를 다가가 D_NOT 안({v["last_d"]} m)·화면 안에서 확인 안 됨 → 확인 결과 대상 아님(기억은 둠, 콜라만 뺌)')
w = open_world([])
rb, mem = hint_robot(w, (1.6, 0.0))
rb.RUN_CYL[0] = (0.40, 0.133)   # 화면 안에 다 안 들어가는 크기(판정 못 하는 경우를 흉내)
res, moved = rb.g['roam_visit']('item', [], None)
v = rb.ROAM['visits'][0]
ok(v['status'] == 'undecided' and mem.items[0]['not_for'] == [] and '화면 안이 아님' in v['why'], 'A4 물품 전체가 화면 안 아니면 판정 못 함(기억 그대로)')
rb, mem = hint_robot(open_world([]), (1.6, 0.0), run=('pokeball_soda220_nolabel', 'standing'), kinds='pokeball_soda220_nolabel', top=0.17, red=None)
res, moved = rb.g['roam_visit']('item', [], None)
v = rb.ROAM['visits'][0]
ok(v['status'] == 'undecided' and '투명' in v['why'] and mem.items[0]['not_for'] == [], 'A5 투명 nolabel은 대상 아님 판정 안 함')
rb, mem = hint_robot(open_world([]), (1.6, 0.0), top=0.05)
res, moved = rb.g['roam_visit']('item', [], None)
ok(res is None and not moved and not rb.ROAM['visits'], 'A6 실행 물품 기준(높이)에 안 맞는 덩어리는 힌트로 안 감(누운 높이 → 세운 콜라 실행)')
rb, mem = hint_robot(open_world([]), (1.6, 0.0), red=0.02)
ok(rb.g['roam_visit']('item', [], None) == (None, False), 'A7 콜라 실행: 잰 빨강 < .08 덩어리는 힌트 아님')
mem.items[0]['red'] = 0.3; mem.mark_not((1.6, 0.0), 'coke250')
ok(rb.g['roam_visit']('item', [], None) == (None, False), 'A8 이미 콜라 대상 아님 표시된 덩어리는 다시 안 감')
wb = World(lambda X, Y: (np.abs(np.asarray(X) - 1.0) < 0.05) & (np.abs(np.asarray(Y)) < 1.5) | (np.abs(np.asarray(X)) > 3) | (np.abs(np.asarray(Y)) > 3), [])
rb, mem = hint_robot(wb, (1.6, 0.0))
res, moved = rb.g['roam_visit']('item', [], None)
v = rb.ROAM['visits'][0]
ok(v['status'] == 'noroute' and not moved and rb.log['hits'] == 0, 'A9 벽 뒤 힌트: 본 바닥 길 없음 → 안 움직이고 건너뜀')
# roam_mark 떼어
g = dict(MEM=[types.SimpleNamespace(chk=RM.Checked())], CHK_CYL=[cyl], CARRY=[None], S={'info': types.SimpleNamespace(k=K.ravel().tolist(), width=W_, height=H_)},
         pose=lambda: (0.0, 0.0, 0.0), time=types.SimpleNamespace(monotonic=lambda: 10.0), math=math, NS=NS, CHK_T=[0.0, None],
         ROAM2=dict(chk_calls=0, chk_ms=0.0), print=print)
exec(CODE['roam_mark'], g)
dep = np.full((240, 424), 0, np.uint16)
called = []
g['NS'] = types.SimpleNamespace(finger_mask=lambda d, s: np.zeros(1), depth_to_odom=lambda d, k, T, s, drop=None: P, floor_heights=lambda P_: h)
g['roam_mark'](dep, Tw)
n1 = len(g['MEM'][0].chk.E)
g['roam_mark'](dep, Tw)
ok(n1 > 50 and g['ROAM2']['chk_calls'] == 1, f'A10 roam_mark: 표시({n1}칸)·같은 자세 다시 부르면 건너뜀(Pi CPU)')
g['CARRY'][0] = 'coke250'; g['CHK_T'][:] = [0.0, None]; g['MEM'][0].chk = RM.Checked(); g['roam_mark'](dep, Tw)
ok(len(g['MEM'][0].chk.E) == 0, 'A11 운반 중엔 물품 없음 칸 표시 안 함')
# roam_explore
w = open_world([])
rb, mem = hint_robot(w, (5.0, 5.0), n=0)
mv = rb.g['roam_explore']('item', [], None)
e0 = rb.ROAM2['explore'][0]
ok(mv and rb.ROAM2['views'] == 1 and e0['gain'] >= RM.GAIN_MIN and rb.log['hits'] == 0 and mem.arena.inside([rb.P[:2]])[0],
   f'A12 다음 보기 자리: 안 본 칸 {e0["gain"]}개 자리로 본 바닥 길 {e0["len"]} m')
rb.a.roam_views = 1
ok(rb.g['roam_explore']('item', [], None) is False, 'A13 --roam-views 상한이면 안 감')

# ================= P: 문장 =================
ok("n_rounds = a.rounds + (int(getattr(a, 'roam_views', 0) or 0) if getattr(a, 'mem', None) and kind == 'item' else 0)" in SRC
   and 'if rnd + 1 < a.rounds and not moved:' in SRC and SRC.count('= roam_visit(') == 1, 'P1 --mem 없으면 바퀴 수·relocate 그대로')
ok('MEM[0].chk.drift(G)' in SRC and "if getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-02" in SRC, 'P2 LO G·frame_result는 --mem일 때만')
ok("ap.add_argument('--mem-kinds', default=''" in SRC and "ap.add_argument('--roam-views', type=int, default=RM.N_VIEW" in SRC, 'P3 새 인자')
ok("confirm(kind, near=hxy, near_r=RM.ARRIVE_R, avoid=avoid)" in SRC and "follow_route(seg, '힌트 보러'" in SRC, 'P4 집기 판단은 그 자리에서 다시 본 값')

# ================= W: realmap 미션 =================
MISSION = [('coke250', 'standing', 'T1', 0.30), ('pokeball_soda220_label', 'lying', 'T2', 0.02), ('chocoemong190_choco', 'lying', 'T3', 0.15)]
KS = ','.join(f'{k}:{o}' for k, o, _, _ in MISSION)
W_OUT = {}
FAR = dict(T1=(1.85, 1.65), T2=(1.30, 1.75), T3=(1.95, 0.25))   # 설치도 좌표: 출발(.55,.55)에서 먼 쪽(경기장 안·벽·수거함 밖)
for mp, scen in [(m_, s_) for m_ in ('A', 'B', 'C') for s_ in ('zones', 'far')]:
    blocked, zones = make_blocked(mp)
    if scen == 'far':
        zones = {z: (v[0] - 0.55, v[1] - 0.55) for z, v in FAR.items()}
        for z, q in zones.items():
            ang = np.linspace(0, 2 * math.pi, 16, endpoint=False)
            assert not blocked(q[0] + 0.07 * np.cos(ang), q[1] + 0.07 * np.sin(ang)).any(), (mp, z, '배치가 막힌 칸')
    items = [itm(k, o, zones[z], red) for k, o, z, red in MISSION]
    w = World(blocked, items)
    mem = RM.Mem()
    pose = (0.0, 0.0, 0.0)
    rows = []
    for k, o, z, _ in MISSION:
        rb = Robot(w, mem, k, o, KS, pose=pose)
        i, how, rnd = rb.run()
        true_xy = [it['xy'] for it in items if it['kind'] == k and not it.get('gone')]
        false_not = [n['hint'] for n in rb.ROAM2['not_target'] if any(math.dist(n['hint'], t) <= RM.ARRIVE_R + 0.05 for t in true_xy)]
        low_in_E = [it['kind'] for it in items if not it.get('gone') and it['ori'] == 'lying' and mem.chk.key(it['xy']) in mem.chk.E]
        _, todo = RM.todo_cells(mem.chk, mem.arena)
        row = dict(item=f'{k}:{o}', zone=z, found=i is not None and items[i]['kind'] == k, how=how, rounds=rnd + 1, views=rb.ROAM2['views'],
                   hint_visits=[(v['status'], v.get('last_d')) for v in rb.ROAM['visits']], not_target=len(rb.ROAM2['not_target']),
                   false_not=len(false_not), low_lying_in_E=low_in_E, path_m=round(rb.log['path'], 2), hits=rb.log['hits'],
                   todo_cells=int(len(todo)), E=len(mem.chk.E), J=len(mem.chk.J), sides={s: v.get('status') for s, v in mem.arena.sides.items()},
                   excl=dict(mem.arena.excl))
        rows.append(row)
        print(mp, scen, json.dumps(row, ensure_ascii=False))
        ok(row['false_not'] == 0, f'W1 {mp} {scen} {k}: 진짜 물품 자리에 대상 아님 0')
        ok(not low_in_E, f'W2 {mp} {scen} {k}: 누운 물품 칸이 물품 없음(E)이 아님')
        ok(row['hits'] == 0, f'W3 {mp} {scen} {k}: 다가가기·보기 자리 이동 중 벽·물품 닿음 0')
        if i is not None:
            items[i]['gone'] = True
            pose = tuple(rb.P)
        else:
            pose = tuple(rb.P)
    W_OUT[mp + ' ' + scen] = rows
    print(f'W4 {mp} {scen}: 세 물품 중 찾은 수 {sum(r["found"] for r in rows)}(기록만)')
OUT['W'] = W_OUT
OUT['fail'] = FAIL
json.dump(OUT, open(HERE / 'test_roam2_result.json', 'w'), indent=1, ensure_ascii=False, default=str)
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
