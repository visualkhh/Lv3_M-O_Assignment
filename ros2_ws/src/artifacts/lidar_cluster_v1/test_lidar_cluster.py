"""LIDAR-CLUSTER-01 시험(가는 라이다 점은 장애물로 안 봄).
C1~C7 lidar_cluster_keep 단위(외톨이·2점·3점·한 바퀴 이음·모두 이어짐·빈 배열·min_pts 1).
P1~P4 물리: 라이다 .0157 rad/점으로 봉·전선을 찍어 봄 — 2 cm 봉 .3·.5 m 남김, 3 mm 전선 .25 m 뺌, 벽 남김.
R1~R2 실물 막힘 scan 재생(사진 폴더의 *_scan.json): 094957 회전 막힘 점 1개 → 뺌, 092512 사람 다가옴(15점) → 남김. 없으면 SKIP.
S1~S4 소스: sweep_gap·rear_gap은 거른 점, corridor_hits·scan_snapshot은 모든 점(raw), 정렬점 기록 저장.
사용: python3 test_lidar_cluster.py [search_spin.py] [artifacts 폴더]"""
import ast, glob, json, math, sys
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


nodes = [n for n in mod.body if (isinstance(n, ast.FunctionDef) and n.name == 'lidar_cluster_keep') or
         (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in ('LIDAR_MIN_PTS', 'LIDAR_LINK_D') for t in n.targets))]
G = dict(np=np)
exec(compile(ast.Module(nodes, []), 'search_spin', 'exec'), G)
K = G.get('lidar_cluster_keep')
ok(K is not None and G.get('LIDAR_MIN_PTS') == 3 and G.get('LIDAR_LINK_D') == 0.03, 'S0 함수·상수(3점·.03 m) 있음')


def ring(objs, inc=0.01567, lidar=(0.0, 0.0)):
    """한 바퀴 각도 순 점. objs = [(중심 x, y, 반지름)] 원기둥(가까운 것 먼저 맞음), 그 밖은 2 m 둥근 벽."""
    pts = []
    for k in range(int(round(2 * math.pi / inc))):
        a = k * inc; dx, dy = math.cos(a), math.sin(a); best = 2.0
        for cx, cy, rad in objs:
            ox, oy = cx - lidar[0], cy - lidar[1]
            b = ox * dx + oy * dy; c = ox * ox + oy * oy - rad * rad; disc = b * b - c
            if disc >= 0 and b - math.sqrt(disc) > 0:
                best = min(best, b - math.sqrt(disc))
        pts.append((lidar[0] + best * dx, lidar[1] + best * dy))
    P = np.array(pts)
    return P[:, 0], P[:, 1]


if K:
    ok(K([0, 1, 1.01, 1.02, 2], [0, 0, 0, 0, 0]).tolist() == [False, True, True, True, False], 'C1 외톨이 점 뺌·3점 덩어리 남김')
    ok(not K([0, 0.01], [0, 0]).any() or K([0, 0.01], [0, 0]).all(), 'C2 2점만(한 바퀴로 이어지면 둘 다 같은 판정)')
    ok(K([0, 0.01, 1.0, 1.01], [0, 0, 0, 0]).tolist() == [False, False, False, False], 'C3 2점 덩어리 둘 → 모두 뺌')
    ok(K([0.01, 1.0, 2.0, 0.0, 0.005], [0, 0, 0, 0, 0]).tolist() == [True, False, False, True, True], 'C4 끝과 처음이 이어진 3점 덩어리 남김')
    ok(K([0, .01, .02, .03], [0, 0, 0, 0]).all() and not K([0, .01], [0, 0.0]).all(), 'C5 모두 이어짐: 3점 이상이면 남김, 2점이면 뺌')
    ok(len(K([], [])) == 0, 'C6 빈 배열')
    ok(K([0, 5, 10], [0, 0, 0], min_pts=1).all(), 'C7 min_pts 1이면 모두 남김')
    # P: 물리 — 라이다 원점, 물체 가까운 쪽
    for w, r, want, tag in [(0.02, 0.30, True, 'P1 2 cm 봉 .30 m'), (0.02, 0.50, True, 'P2 2 cm 봉 .50 m(빔 정렬 하나만 — 실제는 정렬에 따라 약 50%, 요청서 §7 표)'),
                            (0.003, 0.25, False, 'P3 3 mm 전선 .25 m')]:
        X, Y = ring([(r + w / 2, 0.0, w / 2)])
        kp = K(X, Y)
        hit = (np.hypot(X, Y) < r + w) & kp
        n_obj = int((np.hypot(X, Y) < r + w).sum())
        ok(bool(hit.any()) == want, f'{tag}: 맞은 점 {n_obj}개 → {"남김" if hit.any() else "뺌"}')
    def wall(r, inc=0.01567):
        a = np.arange(0, 2 * math.pi, inc); return r * np.cos(a), r * np.sin(a)
    ok(K(*wall(1.0)).all() and K(*wall(1.5)).all(), 'P4 둥근 벽 1.0·1.5 m 모두 남김(점 간격 1.6·2.4 cm)')
    ok(not K(*wall(2.0)).any(), 'P5 한계 기록: 2 m 벽은 점 간격 3.1 cm > .03이라 뺌 — 장애물 검사는 모두 1.5 m 안 점만 씀')

    # R: 실물 막힘 scan
    def find(name):
        c = glob.glob(str(ART / '**' / name), recursive=True)
        return Path(c[0]) if c else None
    for name, want, tag in [('cokeblockrot_2612110951_scan.json', False, 'R1 094957 회전 막힘(뒤 모서리 점 1개)'),
                            ('cokeblockrot_2612110925_scan.json', True, 'R2 092512 사람이 다가옴')]:
        f = find(name)
        if f is None:
            print(f'SKIP {tag} 사진 없음'); continue
        d = json.loads(f.read_text()); P = np.array([p[:2] for p in d['points']]); m = d['mark']
        kp = K(P[:, 0], P[:, 1])
        i = int(np.argmin(np.hypot(P[:, 0] - m[0], P[:, 1] - m[1])))
        ok(bool(kp[i]) == want, f'{tag}: 막은 점 근처 → {"남김" if kp[i] else "뺌"}(기대 {"남김" if want else "뺌"})')


# S: 소스
def body(name):
    i0 = SRC.index(f'    def {name}(')
    i1 = SRC.index('\n    def ', i0 + 10)
    return SRC[i0:i1]


ok('X, Y = scan_xy()\n' in body('sweep_gap') and 'X, Y = scan_xy()\n' in body('rear_gap'), 'S1 회전 궤적·뒤 띠 검사는 거른 점')
ok('scan_xy(raw=True)' in body('corridor_hits') and 'scan_xy(raw=True)' in body('scan_snapshot'), 'S2 운반 앞 통로·기록 그림은 모든 점')
sx = body('scan_xy')
ok('if raw:\n            return X, Y' in sx and 'lidar_cluster_keep(X, Y)' in sx, 'S3 scan_xy 기본 = 덩어리 거름')
ok("scan_rec('binref'" in SRC and "scan_rec('binreloc'" in SRC and "scan_snapshot(photo_dir(), f'binalign_{RUN_ID[0]}')" in SRC, 'S4 정렬점 재고정 재생 기록·정렬점 scan 그림')
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
