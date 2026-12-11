"""THIN-NEAR-01 시험(가까이서 뺀 라이다 점 따로 세기·위치 남기기 — 기록만). python3로 실행.
G1~G5 thin_near_groups 단위(1.5 m 안만, 이어진 묶음, 떨어진 두 점은 따로, 남긴 점 제외, 빈 배열).
F1~F6 진짜 scan_xy를 가짜 scan·TF로 실행: 반환 점은 패치 전과 같음, .3 m 외톨이 1점 → dropped_near·dropped_close 1·위치 기록, 2.5 m 벽은 near에 안 들어감, 묶음 40개 상한, odom 없음, 가까운 순 유지.
R1 094957 막힘 scan(사진 폴더): 막은 점 1개가 near 묶음 n=1로 그 자리에 기록됨. 없으면 SKIP.
S1 done의 thin_lidar 기록에 near_r·near_last, 화면 글 요약 줄.
사용: python3 test_thin_near.py [search_spin.py] [artifacts 폴더]"""
import ast, glob, json, math, sys, time, types
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
SS = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / 'pi' / 'search_spin.py'
ART = Path(sys.argv[2]) if len(sys.argv) > 2 else Path.home() / 'waffle-mpx-lyrical' / 'artifacts'
SRC = SS.read_text()
mod = ast.parse(SRC)
FAIL = []


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


names = ('lidar_cluster_keep', 'thin_near_groups')
consts = ('LIDAR_MIN_PTS', 'LIDAR_LINK_D', 'THIN_NEAR_R', 'THIN_NEAR_KEEP', 'THIN_CLOSE_R')
nodes = [n for n in mod.body if (isinstance(n, ast.FunctionDef) and n.name in names) or
         (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in consts for t in n.targets))]
G = dict(np=np, math=math)
exec(compile(ast.Module(nodes, []), 'search_spin', 'exec'), G)
TG, K = G.get('thin_near_groups'), G.get('lidar_cluster_keep')
ok(TG is not None and G.get('THIN_NEAR_R') == 1.5 and G.get('THIN_NEAR_KEEP') == 40 and G.get('THIN_CLOSE_R') == 0.6, 'S0 함수·상수(1.5 m·.6 m·40개) 있음')

if TG:
    x = np.array([0.3, 0.5, 0.51, 2.0, 0.8, 0.8]); y = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.5])
    keep = np.array([False, False, False, False, True, False])
    g = TG(x, y, keep)
    ok([(d['n'], d['x']) for d in g] == [(1, 0.3), (2, 0.505), (1, 0.8)], f'G1~G3 1.5 m 안만·이어진 두 점 한 묶음·떨어진 점 따로 {g}')
    ok(all(d['x'] != 2.0 for d in g), 'G4 1.5 m 밖(2.0 m) 뺀 점은 안 셈')
    ok(TG([], [], []) == [], 'G5 빈 배열')

# F: 진짜 scan_xy를 가짜 환경에서
fn = next((n for n in ast.walk(mod) if isinstance(n, ast.FunctionDef) and n.name == 'scan_xy'), None)
ok(fn is not None, 'F0 scan_xy 있음')


def make_scan(objs, inc=0.01567, wall=2.5):
    rs = []
    n = int(round(2 * math.pi / inc))
    for k in range(n):
        a = -math.pi + k * inc; dx, dy = math.cos(a), math.sin(a); best = wall
        for cx, cy, rad in objs:
            b = cx * dx + cy * dy; c = cx * cx + cy * cy - rad * rad; disc = b * b - c
            if disc >= 0 and b - math.sqrt(disc) > 0:
                best = min(best, b - math.sqrt(disc))
        rs.append(best)
    return types.SimpleNamespace(ranges=rs, angle_min=-math.pi, angle_increment=inc, range_min=0.12, range_max=3.5,
                                 header=types.SimpleNamespace(frame_id='base_scan'))


if fn is not None and TG:
    env = dict(G, S={}, buf=types.SimpleNamespace(lookup_transform=lambda *a, **k: None),
               tf_to_mat=lambda t: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
               Time=lambda: None, Duration=lambda seconds: None, time=time, pose=lambda: (1.0, 2.0, 0.5))
    exec(compile(ast.Module([fn], []), 'search_spin', 'exec'), env)

    def fresh():
        env['THIN'] = dict(calls=0, dropped=0, max_dropped=0, dropped_near=0, max_dropped_near=0, calls_with_near=0, dropped_close=0)
        env['THIN_NEAR'] = []
    fresh()
    # .3 m에 3 mm 철사(빔 하나 위에 둠 → 1점) + .5 m 왼쪽 4 cm 봉(남김) + 2.5 m 벽(간격 3.9 cm → 다 뺌)
    a200 = -math.pi + 200 * 0.01567
    env['S']['scan'] = make_scan([(0.3015 * math.cos(a200), 0.3015 * math.sin(a200), 0.0015), (0.0, 0.52, 0.02)])
    X, Y = env['scan_xy']()
    RX, RY = env['scan_xy'](raw=True)
    kp = K(RX, RY)
    ok(np.allclose(X, RX[kp]) and np.allclose(Y, RY[kp]), 'F1 반환 점 = 패치 전과 같음(덩어리 기준 남긴 점)')
    T, N = env['THIN'], env['THIN_NEAR']
    ok(T['dropped_near'] == 1 and T['dropped_close'] == 1 and T['calls_with_near'] == 1 and len(N) == 1 and abs(N[0]['x'] - 0.3) < 0.005 and N[0]['n'] == 1
       and N[0]['odom'] == [1.0, 2.0, 0.5] and 't' in N[0], f'F2 .3 m 외톨이 1점 → dropped_near 1·위치·odom·시각 {N}')
    ok(T['dropped'] > 300 and T['dropped_near'] == 1, f'F3 2.5 m 벽 점(전체 뺀 점 {T["dropped"]})은 near에 안 들어감')
    for _ in range(60):
        env['scan_xy']()
    ok(len(env['THIN_NEAR']) == 40 and env['THIN']['dropped_near'] == 61, f'F4 묶음 40개 상한·수는 계속 셈 ({len(env["THIN_NEAR"])}, {env["THIN"]["dropped_near"]})')
    # F6 가까운 순: .3 m 철사 + 1.2 m 철사(.6 밖) → 30번이면 60묶음 중 .3 m 30개가 모두 남음
    fresh()
    a300 = -math.pi + 300 * 0.01567
    env['S']['scan'] = make_scan([(0.3015 * math.cos(a200), 0.3015 * math.sin(a200), 0.0015), (1.2015 * math.cos(a300), 1.2015 * math.sin(a300), 0.0015)])
    for _ in range(30):
        env['scan_xy']()
    rs = [q['r'] for q in env['THIN_NEAR']]
    ok(len(rs) == 40 and sum(r < 0.31 for r in rs) == 30 and rs == sorted(rs) and env['THIN']['dropped_close'] == 30 and env['THIN']['dropped_near'] == 60,
       f'F6 가까운 순 40개(.3 m 30개 다 남음)·.6 m 안 30·1.5 m 안 60 ({sum(r < 0.31 for r in rs)}, {env["THIN"]["dropped_close"]}, {env["THIN"]["dropped_near"]})')
    env['S']['scan'] = make_scan([(0.3015 * math.cos(a200), 0.3015 * math.sin(a200), 0.0015), (0.0, 0.52, 0.02)])
    env['pose'] = lambda: (_ for _ in ()).throw(RuntimeError('odom 없음'))
    fresh(); env['scan_xy']()
    ok(env['THIN']['dropped_near'] == 1 and env['THIN_NEAR'][0]['odom'] is None, 'F5 odom 못 얻어도 세기는 계속(odom None)')


# R: 실물 막힘 scan
def find(name):
    c = glob.glob(str(ART / '**' / name), recursive=True)
    return Path(c[0]) if c else None


f = find('cokeblockrot_2612110951_scan.json')
if f is None or not TG:
    print('SKIP R1 094957 scan 없음')
else:
    d = json.loads(f.read_text()); P = np.array([p[:2] for p in d['points']]); m = d['mark']
    g = TG(P[:, 0], P[:, 1], K(P[:, 0], P[:, 1]))
    hit = [q for q in g if math.hypot(q['x'] - m[0], q['y'] - m[1]) < 0.06]   # 사진 scan은 막힘 뒤 다음 scan(앞선 분석: 막은 자리에서 .052 m에 1점)
    ok(len(hit) == 1 and hit[0]['n'] == 1, f'R1 094957 막은 점 근처 1점 → near 묶음 n=1로 기록 {hit} (그 scan near 묶음 {len(g)}개)')

i0 = SRC.index('        RUNLOG.append(dict(thin_lidar=')
blk = SRC[i0:i0 + 900]
ok('near_r=THIN_NEAR_R' in blk and 'near_closest=list(THIN_NEAR)' in blk and 'close_r=THIN_CLOSE_R' in blk and '[라이다] 가늘어서 장애물로 안 본 점' in blk, 'S1 끝 기록 near_r·close_r·near_closest·화면 글 요약')
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
