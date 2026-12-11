"""ROAM-SEARCH-01 (a) 시험(12-11 ROAM-SEARCH-02 판: S는 roam_visit+roam_approach, 다가가며 확인). 사용: python3 test_roam.py [search_spin.py] [roam_mem.py 폴더]
M  roam_mem 순수 계산(묶기·NEED_N·drift(G)·도착 지움·파일 launch 확인·view_spot·item_like·빠진 덩어리 요약)
S  search_spin 후보의 roam_visit을 떼어 가짜 로봇으로(힌트 순서·지움·길 없음·회전 거부·far_only·--mem 없으면 안 움직임)
P  search_spin 후보 문장 확인(LO G·저장·기본 꺼짐·바퀴 앞/뒤 순서·relocate 유지)
F  realmap A/B/C 가짜 장면(실제 nav_seen.SeenFloor.plan): 첫 보기 자리에서 본 바닥·물품 T1~T3 → 힌트 → 본 바닥 길로 앞 자리 도달
기록: 결과 JSON을 이 파일 옆 test_roam_result.json에."""
import ast, json, math, os, sys, tempfile, textwrap
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
IN_TREE = (HERE.parent / 'pi' / 'roam_mem.py').exists()   # 복사 트리·설치 뒤(tests/ 옆 pi/에 roam_mem.py)면 그 pi/를 씀
ROOT = next((q for q in HERE.parents if (q / 'artifacts' / 'realmap_world_v1').is_dir()), Path('/home/pa4/waffle-mpx-lyrical'))   # 저장소 뿌리(팀 clone에서도 그 안을 씀)
PI = HERE.parent / 'pi' if IN_TREE else ROOT / 'lessons/13-react/demo_nav_pick_test_20261207/pi'
SS = Path(sys.argv[1]) if len(sys.argv) > 1 else (PI / 'search_spin.py' if IN_TREE else HERE / 'merged' / 'search_spin.py')
sys.path.insert(0, str(Path(sys.argv[2]) if len(sys.argv) > 2 else (PI if IN_TREE else HERE)))
import roam_mem as RM  # noqa: E402
sys.path.insert(1, str(PI))
import nav_seen as NS  # noqa: E402
FAIL = []
OUT = {}


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


# ---------------- M ----------------
m = RM.Mem()
for k in range(3):
    m.add_blob((1.0 + 0.01 * k, 0.5), 1.2, 0.05, 0.13, 'bin_look')
m.add_blob((0.2, 0.2), 0.9, 0.05, 0.13, 'bin_look')
ok(len(m.items) == 2 and m.items[0]['n'] == 3, 'M1 같은 자리(±.08) 3장은 한 덩어리, 떨어진 1장은 따로')
ok(len(m.hints()) == 1, 'M2 힌트는 NEED_N(2)장 넘게 본 것만(한 장 잡음은 힌트 아님)')
m.add_blob((1.2, 0.5), 1.3, 0.05, 0.13, 'item_far'); m.add_blob((1.2, 0.51), 1.3, 0.05, 0.13, 'item_far')
ok([round(h['xy'][0], 2) for h in m.hints(here=(1.3, 0.5))] == [1.2, 1.01], 'M3 힌트는 가까운 순')
ok(len(m.hints(avoid=((1.0, 0.5), 0.30))) == 0, 'M4 수거함 원(avoid) 안 힌트는 뺌')
ok(len(m.hints(dismissed=[(1.2, 0.5)])) == 1, 'M5 이미 아니라고 본 자리(dismissed ±.08)는 뺌')
G = NS.se2(0.05, -0.02, math.radians(3))
before = m.items[0]['xy']
m.add_tag(30, (2.0, 0.5))
m.drift(lambda p: NS.apply_pt(G, p))
ok(np.allclose(m.items[0]['xy'], NS.apply_pt(G, before)) and np.allclose(m.tags[30]['xy'], NS.apply_pt(G, (2.0, 0.5))),
   'M6 LO 보정 G로 덩어리·태그 위치를 옮김(Lv3 Q4)')
n0 = len(m.items); d = m.drop_near(m.items[0]['xy'])
ok(d == 1 and len(m.items) == n0 - 1, 'M7 도착해서 없으면 ±.10 안 덩어리를 지움(Lv3 Q4)')
m.add_tag(30, (2.02, 0.5)); m.add_tag(30, (3.0, 0.5))
ok(m.tags[30]['xy'] == (3.0, 0.5), 'M8 같은 번호 태그가 .30 m 넘게 다르면 새 값으로 바꿈')
tmp = tempfile.mkdtemp(dir=os.environ.get('TMPDIR', '/tmp'))
fp = os.path.join(tmp, 'mem', 'm.json')
m.save(fp, 'launch_A')
m2, why2 = RM.Mem.load(fp, 'launch_A')
ok(len(m2.items) == len(m.items) and 30 in m2.tags and '같은 launch' in why2, 'M9 같은 launch면 파일에서 그대로 읽음')
m3, why3 = RM.Mem.load(fp, 'launch_B')
ok(len(m3.items) == 0 and not m3.tags and '다른 launch' in why3, 'M10 다른 launch(odom 원점 다름)면 빈 표')
open(fp, 'w').write('{깨짐')
m4, why4 = RM.Mem.load(fp, 'launch_A')
ok(len(m4.items) == 0 and '모양 틀림' in why4, 'M11 깨진 파일은 빈 표(실행은 그대로)')
ok(RM.Mem.load(os.path.join(tmp, 'none.json'), 'x')[1].startswith('기억 파일 없음'), 'M12 파일 없으면 빈 표')
sps = RM.view_spots((0.0, 0.0), (2.0, 0.0)); sp = sps[0]
ok(abs(sp[0] - 1.4) < 1e-9 and abs(sp[2]) < 1e-9 and len(sps) == len(RM.VIEW_ANGLES) * len(RM.STANDOFFS)
   and abs(sps[1][0] - 1.2) < 1e-9 and all(min(abs(math.dist(q[:2], (2.0, 0.0)) - so) for so in RM.STANDOFFS) < 1e-9 for q in sps),
   'M13 view_spots: 첫 자리는 직선 쪽 힌트 앞 .60, 다음 .80, 그다음 힌트 둘레 옆 자리(30° 간격)')
ok(RM.view_spots((0.0, 0.0), (0.85, 0.0)) == [], 'M14 이미 .90(정면 자세 R_MAX) 안이면 가지 않고 서서 돌기만')
f = dict(candidates=[dict(xy=(1, 0), dist=1.0, width=.05, top=.13)],
         rejected=[dict(xy=(1.5, 0), dist=1.5, width=.05, top=.13, why=['거리'], roi=[100, 50, 20, 40]),
                   dict(xy=(1.6, 0), dist=1.6, width=.05, top=.09, why=['거리', '화면 가장자리에 걸림', '높이'], roi=[200, 0, 20, 30]),
                   dict(xy=(1.6, 0.3), dist=1.6, width=.05, top=.09, why=['거리', '화면 가장자리에 걸림'], roi=[0, 40, 20, 30]),
                   dict(xy=(1.2, 0), dist=1.2, width=.05, top=.30, why=['높이']),
                   dict(xy=(1.1, 0), dist=1.1, width=.30, top=.13, why=['폭']),
                   dict(xy=(1.7, 0), dist=1.7, width=.05, top=.13, why=['거리', '색'])]
         )
got = RM.item_like(f, 0.35, 2.0, 640, 360, top_max=0.20, w_lim=(0.03, 0.12))
ok(sorted(round(c['dist'], 1) for c in got) == [1.0, 1.5, 1.6],
   'M15 item_like: 후보·거리만·위 가장자리 잘림(높이 봐줌)은 받고, 옆 가장자리·다 보이는데 높이·폭·색은 뺌')
rs = RM.RejStats(); rs.add(f); sm = rs.summary()
ok(sm['rejected_by_why'].get('거리') == 4 and len(sm['nearest']) == 5 and sm['nearest'][0]['dist'] == 1.1,
   'M16 빠진 덩어리 요약: 이유별 수·가까운 5개(3 제안, 기록만)')

# ---------------- S: roam_visit 떼어 돌림 ----------------
SRC = SS.read_text()
mod = ast.parse(SRC)
main = next(n for n in mod.body if isinstance(n, ast.FunctionDef) and any(isinstance(q, ast.FunctionDef) and q.name == 'roam_visit' for q in n.body))
FNS = [q for q in main.body if isinstance(q, ast.FunctionDef) and q.name in ('roam_visit', 'roam_approach')]   # ROAM-02: roam_visit이 roam_approach를 부름
CODE = compile(ast.Module(FNS, []), 'roam_visit', 'exec')


class Blocked(Exception):
    pass


def world(hints, truth, route_ok=lambda sp: True, rot_block=False, mem=True, seen=True, start=(0.0, 0.0, 0.0)):
    P = list(start)
    log = dict(routes=[], rot=[], confirm=[], photos=[])
    M = RM.Mem()
    for h in hints:
        for _ in range(3):
            M.add_blob(h, 1.5, .05, .13, 'bin_look')

    class Seen:
        def plan(self, s, g, **kw):
            if not route_ok(g):
                return None, '본 빈 바닥 안에 길 없음'
            return [tuple(g)], math.dist(s, g)

    def follow_route(route, label, goal):
        log['routes'].append(route[-1]); P[0], P[1] = route[-1]; P[2] = goal[1]

    def rotate(deg):
        if rot_block:
            raise Blocked('회전 궤적 막힘')
        log['rot'].append(round(deg)); P[2] += math.radians(deg)

    def confirm(kind, near=None, near_r=0.10, avoid=None):
        log['confirm'].append(near)
        hit = [t for t in truth if math.dist(t, near) < near_r and math.dist(t, P[:2]) <= 0.95]
        return (dict(xy=hit[0]), '같은 자리 3/3', None) if hit else (None, '후보 0', None)

    def cut_look(kind, c0, avoid, deg):   # ROAM-02: .90~1.40은 보기 자세 확인
        log['confirm'].append(c0['xy'])
        hit = [t for t in truth if math.dist(t, c0['xy']) < 0.10 and math.dist(t, P[:2]) <= 1.45]
        return (dict(xy=hit[0]), '보기 자세 같은 자리') if hit else (None, '보기 자세 후보 0')

    import types
    g = dict(math=math, RM=RM, NS=NS, MEM=[M if mem else None], SEEN=[Seen() if seen else None], ITEM_R_FAR=1.40,
             pose=lambda: tuple(P), follow_route=follow_route, rotate=rotate, confirm=confirm, ROUTE=[None],
             save_photo=lambda *a_, **k: log['photos'].append(a_[0]), target_of=lambda r: r['xy'], ROAM=dict(visits=[]),
             ROAM_FAR=(1e9, 1e9), Blocked=Blocked, print=lambda *a_, **k: None,
             a=types.SimpleNamespace(item='coke250'), RUN_CRIT=[None], RUN_CYL=[None], RUNLOG=[], S={'info': None},   # ROAM-02(RUN_CYL 없음 → '대상 아님' 판정 안 함)
             ROAM2=dict(not_target=[], undecided=[]), OAR=types.SimpleNamespace(R_MAX=0.90), cut_look=cut_look,
             roam_seen_now=lambda: None, stop=lambda: None, spin=lambda s: None)
    exec(CODE, g)
    return g, M, log, P


g, M, log, P = world([(1.0, 0.0), (2.0, 0.5)], truth=[(2.0, 0.5)])
dis = []
res, moved = g['roam_visit']('item', dis, None, far_only=False)
vs = g['ROAM']['visits']
ok(res is not None and moved and [v['status'] for v in vs] == ['undecided', 'found'] and len(M.items) == 2 and len(dis) == 0,
   'S1 가까운 힌트(가짜)부터 STEP씩 다가가 확인 — 화면 안 판정 못 하면 지우지 않고 건너뜀(ROAM-02), 다음 힌트(진짜)에서 찾음')
ok(all(math.dist(v['arrived'], v['hint']) > 0.55 for v in vs) and len(log['confirm']) > 2,
   'S2 힌트 위가 아니라 앞 자리(STANDOFF)까지만 감, 가는 길에 여러 번 멈춰 확인')
g, M, log, P = world([(2.0, 0.0)], truth=[], route_ok=lambda sp: False)
res, moved = g['roam_visit']('item', [], None, far_only=False)
ok(res is None and not moved and len(M.items) == 1 and g['ROAM']['visits'][0]['route'] is None,
   'S3 본 바닥 길이 없으면 그 힌트는 건너뜀(기억은 둠, 안 움직임)')
g, M, log, P = world([(1.0, 0.0), (2.0, 0.0)], truth=[(1.0, 0.0)])
res, moved = g['roam_visit']('item', [], None, far_only=True)
ok(res is None and log['confirm'] and all(abs(c[0] - 2.0) < 1e-6 for c in log['confirm']) and len(g['ROAM']['visits']) == 1,
   'S4 far_only: 1.40 m 안 힌트(회전 찾기가 봄)는 안 가고 1.40 밖만')
g, M, log, P = world([(0.0, 0.7)], truth=[(0.0, 0.7)], rot_block=True)
res, moved = g['roam_visit']('item', [], None, far_only=False)
ok(res is None and not moved and len(M.items) == 1 and '회전 거부' in g['ROAM']['visits'][0]['why'],
   'S5 힌트 쪽 회전 전 검사 거부 → 그 힌트 건너뜀(기억은 둠, 실행은 계속)')
for mem, seen, kind, tag in ((False, True, 'item', '--mem 없음'), (True, False, 'item', '본 바닥 지도 없음'), (True, True, 'bin', '수거함 찾기')):
    g, M, log, P = world([(2.0, 0.0)], truth=[(2.0, 0.0)], mem=mem, seen=seen)
    r = g['roam_visit'](kind, [], None, far_only=False)
    ok(r == (None, False) and not log['routes'] and not log['rot'], f'S6 {tag}이면 roam_visit은 아무것도 안 함')
g, M, log, P = world([(1.0, 0.0), (1.0, 0.3)], truth=[])
g['roam_visit']('item', [], ((1.0, 0.3), 0.30), far_only=False)
ok(all(math.dist(c, (1.0, 0.3)) > 0.05 for c in log['confirm']) and len(g['ROAM']['visits']) == 1, 'S7 수거함 원(avoid) 안 힌트는 안 감')

# ---------------- P: 문장 확인 ----------------
ok('MEM[0].drift(lambda p: NS.apply_pt(G, p))' in SRC, 'P1 lo_apply가 기억에도 같은 G(Lv3 Q4)')
ok("ap.add_argument('--mem', default=None," in SRC, 'P2 --mem 기본 None(안 주면 지금과 같음)')
i_t = SRC.index("tr = Turn(); last = None; t0 = mono(); frames = 0")
i_v2 = SRC.index("res, moved = roam_visit(kind, dismissed, avoid, far_only=False)", i_t)
i_r = SRC.index("relocate(a.fwd)   # 12-10 사용자", i_v2)
ok(i_t < i_v2 < i_r and SRC.count('= roam_visit(') == 1 and 'if rnd + 1 < a.rounds and not moved:' in SRC,
   'P3 힌트 보러는 한 바퀴 뒤에만(그 자리 둘레를 정면 자세로 본 뒤), 안 움직였으면 relocate 그대로')
ok("MEM[0].save(os.path.expanduser(a.mem), MEM_KEY[0])" in SRC[SRC.index('    def done(code):'):], 'P4 종료(done)마다 기억 저장')
ok('roam_tag_turn()   # ROAM' in SRC and SRC.index('roam_tag_turn()   # ROAM') < SRC.index('bres, code = find_bin_with_look()\n            if code is not None'),
   'P5 기억한 태그 쪽 회전은 수거함 찾기 바로 앞')
ok("follow_route(seg, '힌트 보러'" in SRC and 'SEEN[0].plan(here, cand[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R' in SRC,
   'P6 빈손 이동도 본 바닥 길(SEEN.plan + follow_route, Lv3 Q4)')
ok('confirm(kind, near=hxy, near_r=RM.ARRIVE_R, avoid=avoid)' in SRC, 'P7 집기 판단은 도착 뒤 다시 본 값(confirm, Lv3 Q1)')

# ---------------- F: realmap 가짜 장면 ----------------
RW = ROOT / 'artifacts/realmap_world_v1'
F_OUT = {}
for mp in ('A', 'B', 'C'):
    man = json.load(open(RW / mp / 'manifest.json'))
    grid = np.load(RW / mp / 'collision_grid.npy')   # True=막힘, [row(y), col(x)]
    res_, (ox, oy, _) = man['resolution'], man['origin']
    deg, dx, dy = man['fit']['deg'], man['fit']['dx'], man['fit']['dy']
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))

    def to_map(p):   # layout → map (layout = R(deg)·map + [dx, dy])
        x, y = p[0] - dx, p[1] - dy
        return (c * x + s_ * y, -s_ * x + c * y)

    def blocked(p):
        i, j = int(math.floor((p[1] - oy) / res_)), int(math.floor((p[0] - ox) / res_))
        if not (0 <= i < grid.shape[0] and 0 <= j < grid.shape[1]):
            return True
        return bool(grid[i, j])

    SPOTS = {'첫보기(1.05,.85)': (1.05, 0.85), '출발(.55,.55)': (0.55, 0.55),   # layout 좌표
             '캔통앞(1.75,.5)': (1.75, 0.5), '페트통앞(1.75,1.0)': (1.75, 1.0), '팩통앞(1.75,1.5)': (1.75, 1.5)}   # 넣은 뒤 서 있는 자리(수거함 x 2.2 앞 .45)
    for vname, vl in SPOTS.items():
        V = to_map(vl)
        items = {z: tuple(man['zones'][z]['centre_map']) for z in ('T1', 'T2', 'T3')}
        SF = NS.SeenFloor()
        item_r = 0.03
        nF = 0
        for k in range(720):   # 보기 자세(.37 m~)·정면 자세(.27 m~) 한 바퀴씩: 바닥 .27~2.0 m 보임, 처음 막힌 칸·물품에서 멈춤
            th = 2 * math.pi * k / 720
            for r in np.arange(0.27, 2.0, SF.cell / 2):
                p = (V[0] + r * math.cos(th), V[1] + r * math.sin(th))
                hit_item = any(math.dist(p, q) < item_r for q in items.values())
                if blocked(p) or hit_item:
                    SF.O |= SF._cells(np.array([p]))
                    break
                SF.F |= SF._cells(np.array([p])); nF += 1
        SF.R.update(SF._disc_cells(V, 0.26))   # 제자리 회전으로 차체가 쓴 자리(mark_rect, 앞 모서리 .26)
        rng = np.random.default_rng(7)
        M = RM.Mem()
        vis = {}
        for z, q in items.items():
            d = math.dist(V, q)
            th = math.atan2(q[1] - V[1], q[0] - V[0])
            los = not any(blocked((V[0] + t * math.cos(th), V[1] + t * math.sin(th))) for t in np.arange(0.30, d - item_r, 0.01))
            vis[z] = dict(dist=round(d, 3), los=los, in_range=RM.HINT_MAX >= d >= 0.50)
            if los and vis[z]['in_range']:
                for _ in range(3):   # 회전 중 같은 물품이 3장(ROAM_BIN_EVERY=3 간격, .3 rad/s·약 9°/장에서 보수적)
                    M.add_blob((q[0] + rng.normal(0, 0.02), q[1] + rng.normal(0, 0.02)), d, .052, .13, 'bin_look')
        false_n = 0
        noise = []
        while len(noise) < 20:   # 깊이 잡음 덩어리 20개(한 장씩, 서로 2×MERGE_R 넘게 떨어진 자리) → 힌트가 되면 안 됨
            th, r = rng.uniform(0, 2 * math.pi), rng.uniform(0.6, 2.0)
            q = (V[0] + r * math.cos(th), V[1] + r * math.sin(th))
            if all(math.dist(q, w) > 2 * RM.MERGE_R for w in noise) and all(math.dist(q, w) > 2 * RM.MERGE_R for w in items.values()):
                noise.append(q); M.add_blob(q, r, .05, .1, 'bin_look')
        hints = M.hints(here=V)
        false_h = [h for h in hints if min(math.dist(h['xy'], q) for q in items.values()) > RM.ARRIVE_R]
        reach = {}
        for z, q in items.items():
            h = next((h for h in hints if math.dist(h['xy'], q) <= RM.ARRIVE_R), None)
            if h is None:
                reach[z] = dict(hint=False)
                continue
            sps = RM.view_spots(V, h['xy'])
            if not sps:
                reach[z] = dict(hint=True, spot=None, note='이미 .90 안 → 서서 돌아 봄')
                continue
            route, ln, sp, k_try = None, None, None, 0
            for cand in sps:
                k_try += 1
                route, ln = SF.plan(V, cand[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=cand[2])
                if route is not None:
                    sp = cand; break
            sp = sp or sps[0]
            clear = None if route is None else min(math.dist(p, qq) for p in [V] + route for qq in items.values() if qq != q)
            reach[z] = dict(hint=True, spot=[round(v, 3) for v in sp], tried=k_try, route=None if route is None else len(route),
                            len=None if route is None else round(float(ln), 3), why=None if route is not None else ln,
                            hint_err=round(math.dist(h['xy'], q), 3), min_dist_other_items=None if clear is None else round(clear, 3))
        F_OUT[mp + ' ' + vname] = dict(view_map=[round(v, 3) for v in V], seen_F=len(SF.F), seen_O=len(SF.O), items=vis, hints=len(hints),
                         false_hints=len(false_h), reach=reach)
        print(mp, vname, json.dumps(F_OUT[mp + ' ' + vname], ensure_ascii=False))
        ok(len(false_h) == 0, f'F1 {mp} {vname}: 한 장 깊이 잡음 20개는 힌트가 안 됨(거짓 힌트 0)')
        seen_items = [z for z in items if vis[z]['los'] and vis[z]['in_range']]
        ok(all(reach[z].get('hint') for z in seen_items), f'F2 {mp} {vname}: 보이는 물품({seen_items})은 모두 힌트')
        for z in seen_items:
            r = reach[z]
            if r.get('spot') is None:
                continue
            ok(r.get('route') is not None or r.get('why'), f'F3 {mp} {vname} {z}: 앞 자리 길 계산 결과가 있음({r.get("len") or r.get("why")})')
OUT['F'] = F_OUT
OUT['fail'] = FAIL
json.dump(OUT, open(HERE / 'test_roam_result.json', 'w'), indent=1, ensure_ascii=False)
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
