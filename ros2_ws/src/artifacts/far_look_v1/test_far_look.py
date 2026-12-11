#!/usr/bin/env python3
"""FAR-LOOK-01 시험: search_spin cut_suspect·cut_look(먼 물품 .90~ITEM_R_FAR를 보기 자세로 확인).
실행: SS_FILE=<search_spin.py> python3 test_far_look.py  (기본: 같은 폴더 search_spin_farlook.py, 없으면 공유 pi/search_spin.py)
F1~F12 cut_suspect를 소스에서 떼어 가짜 S·OAR로 실행, L1~L5 cut_look 소스 검사, R1 105913 실제 사진 재현(1바퀴 끝 장)."""
import json, math, os, sys, textwrap
from pathlib import Path
HERE = Path(__file__).resolve().parent
REPO = Path('/home/pa4/waffle-mpx-lyrical')
_c = HERE / 'search_spin_farlook.py'          # artifacts/far_look_v1에서 돌릴 때
_t = HERE.parent / 'pi' / 'search_spin.py'      # tests/에 넣어 돌릴 때(복사 트리·설치 뒤)
F = Path(os.environ.get('SS_FILE') or (_c if _c.exists() else _t if _t.exists() else REPO / 'lessons/13-react/demo_nav_pick_test_20261207/pi/search_spin.py'))
t = F.read_text(encoding='utf-8')
FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, info)
    if not ok:
        FAILS.append(name)


print('대상', F)
cs = t[t.index('    def cut_suspect('):t.index('    def cut_look(')]
cl = t[t.index('    def cut_look('):t.index('    def search_cont(')]
sc = t[t.index('    def search_cont('):]
sc = sc[:sc.index('        return None\n')]
far_v = None
for line in t.splitlines():
    if line.startswith('ITEM_R_FAR = '):
        far_v = float(line.split('=')[1].split('#')[0])
check('F0 ITEM_R_FAR 모듈 상수 1.40(시야 근거 fov.txt: 보기 자세 .5~1.6 m 화면 안)', far_v == 1.40, far_v)


class Info:
    width, height = 640, 360


class FakeOAR:
    R_MIN, R_MAX = 0.35, 0.90
    WIDTH_MIN, WIDTH_MAX = 0.025, 0.24
    TOP_MIN, TOP_MAX = 0.062, 0.168


ns = dict(math=math, S={'info': Info()}, OAR=FakeOAR, ITEM_R_FAR=far_v or 1.40)
exec(textwrap.dedent(cs), ns)
cut_suspect = ns['cut_suspect']


def blob(why, roi=(300, 40, 40, 80), dist=1.06, top=0.13, width=0.06, xy=(1.0, 0.0)):
    return dict(why=list(why), roi=list(roi), dist=dist, top=top, width=width, xy=list(xy))


def one(c, dismissed=(), avoid=None):
    return cut_suspect(dict(rejected=[c]), list(dismissed), avoid)


r = one(blob(['거리']))
check('F1 먼(1.06) 다 보이는 덩어리, 사유 거리만 → 먼 의심', r is not None and r.get('far') is True, r)
r = one(blob(['거리', '화면 가장자리에 걸림'], roi=(300, 0, 40, 70)))
check('F2 먼(1.06) 위만 잘린 덩어리 → 먼 의심', r is not None and r.get('far') is True, r)
r = one(blob(['거리', '화면 가장자리에 걸림', '높이'], roi=(300, 0, 40, 70), top=0.05))
check('F3 먼 + 위 잘림 + 높이(잘려서 낮게 잼) → 먼 의심', r is not None and r.get('far') is True, r)
check('F4 ITEM_R_FAR 밖(1.45) → 아님', one(blob(['거리'], dist=1.45)) is None)
check('F5 먼데 다 보이는데 높이 안 맞음 → 아님(물품 아님)', one(blob(['거리', '높이'], top=0.03)) is None)
check('F6 먼데 너비도 안 맞음 → 아님', one(blob(['거리', '너비'], width=0.30)) is None)
check('F7 먼데 왼·오른 가장자리 잘림 → 아님(돌면 들어옴)', one(blob(['거리', '화면 가장자리에 걸림'], roi=(580, 4, 60, 78))) is None
      and one(blob(['거리', '화면 가장자리에 걸림'], roi=(0, 20, 40, 70))) is None)
check('F8 가까워서(.30 < R_MIN) 거리로 빠진 것 → 아님', one(blob(['거리'], dist=0.30)) is None)
r = one(blob(['화면 가장자리에 걸림', '높이'], roi=(300, 0, 40, 70), dist=0.80, top=0.05))
check('F9 기존 잘린 의심(.80, 위만 잘림) 그대로 → 잘린 의심(far False)', r is not None and r.get('far') is False, r)
check('F10 R_MAX 안인데 거리 사유 없이 다 보이는 것(후보 쪽) → 아님', one(blob([], dist=0.80)) is None)
check('F11 건너뛴 자리·피할 원 안 → 아님', one(blob(['거리']), dismissed=[(1.0, 0.05)]) is None
      and one(blob(['거리']), avoid=((1.05, 0.0), 0.2)) is None)
r = cut_suspect(dict(rejected=[blob(['거리'], dist=1.3, xy=(1.3, 0)), blob(['거리'], dist=1.0, xy=(1.0, 0.1))]), [], None)
check('F12 여럿이면 가까운 것', r is not None and abs(r['dist'] - 1.0) < 1e-9, r)
check('F13 기준 R_MAX는 바꾸지 않음(cut_suspect는 읽기만)', FakeOAR.R_MAX == 0.90)

check('L1 먼 의심이면 확인 동안만 R_MAX = ITEM_R_FAR', 'if far:\n                OAR.R_MAX = ITEM_R_FAR' in cl)
check('L2 R_MAX는 finally에서 되돌림(예외·실패 포함), 그 뒤 정면 복귀', 'finally:\n            OAR.R_MAX = r_saved\n            arm_to(list(FRONT_Q)' in cl)
check('L3 확인은 보기 자세(j4 −.20)·그 자리 near .10만', 'BIN_LOOK_DJ4' in cl and "confirm(kind, near=c0['xy'], near_r=0.10" in cl)
check('L4 사진 suspectfar·found via far_look, RUNLOG far', "save_photo('suspectfar' if far else 'suspectcut'" in cl and "via='far_look' if far else 'cut_look'" in cl
      and 'confirmed=bool(res), why=why, far=far' in cl)
check('L6 의심마다 든 시간 기록(RUNLOG cut_look dt_s, Lv3 첫 실물 보고 항목)', 't_cl = mono()' in cl and 'dt_s=round(mono() - t_cl, 1)' in cl
      and cl.index('t_cl = mono()') < cl.index("save_photo('suspectfar'"))
check('L5 물품 찾기에만, 기존 후보가 없을 때만, 확인 안 되면 그 자리 건너뜀', "if not sus and kind == 'item':" in sc and "dismissed.append(cut['xy'])" in sc)

# R1 실제: 105913 1바퀴 끝 장 — 콜라로 보이는 덩어리(.98 m, 꼭대기 .128)가 '거리'(+오른 가장자리)로만 빠짐 → 이 장은 오른쪽에 걸려 아님(돌면 들어옴),
#    같은 덩어리가 가운데였다면(가장자리 없음) 먼 의심이 되는지
R = REPO / 'artifacts/mission_run_v2/run_20261211T105913'
try:
    sys.path.insert(0, str(REPO / 'lessons/13-react')); sys.path.insert(0, str(REPO / 'lessons/13-react/demo_nav_pick_test_20261207/pi'))
    import numpy as np, cv2, importlib.util
    sys.argv = ['x']
    spec = importlib.util.spec_from_file_location('ss_far', str(F))
    SS = importlib.util.module_from_spec(spec); spec.loader.exec_module(SS)
    import capture_pose_v2_search as CPS
except Exception as e:   # noqa: BLE001
    SS = None; print('SKIP R1 (모듈 없음)', e)
if SS is not None and (R / 'cokenotfound_2612111059.json').exists():
    OAR = SS.OAR
    poses = json.load(open(REPO / 'arm_poses.json'))
    OFF = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
    lo, hi = SS.item_top_lim('coke250', 'standing', 0.035, 0.062)
    saved = (OAR.TOP_MIN, OAR.TOP_MAX); OAR.TOP_MIN, OAR.TOP_MAX = lo, hi
    m = json.load(open(R / 'cokenotfound_2612111059.json'))
    dep = cv2.imread(str(R / 'cokenotfound_2612111059_depth.png'), cv2.IMREAD_UNCHANGED)
    K = np.array(m['K']); j = m['joints']
    q = [j['joint1'] - OFF[0], j['joint2'] - OFF[1], j['joint3'] - OFF[2], j['joint4'] - OFF[3]]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    T = SS.cam_fix((np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb).tolist())
    f = SS.find_roi_split(SS.cut_range_edges(dep, K, T), K, T, (x, y))
    OAR.TOP_MIN, OAR.TOP_MAX = saved
    cand = [cc for cc in f.get('rejected') or [] if 0.90 < cc.get('dist', 0) <= 1.40 and lo <= cc.get('top', 0) <= hi
            and OAR.WIDTH_MIN <= cc.get('width', 0) <= OAR.WIDTH_MAX]
    check('R1a 105913 1바퀴 끝 장: .90~1.40 m에 물품 높이 덩어리(콜라로 보임)가 거리 때문에 빠져 있었음', len(cand) == 1 and '거리' in cand[0]['why'],
          [(cc['why'], cc['roi'], round(cc['dist'], 3), round(cc['top'], 3), round(cc['width'], 3)) for cc in cand])
    if cand:
        c0 = cand[0]
        check('R1b 그 장은 오른 가장자리에 걸려 먼 의심 아님(돌면 들어옴)', one(dict(c0)) is None, c0['roi'])
        mid = dict(c0, roi=[300, c0['roi'][1], c0['roi'][2], c0['roi'][3]], why=[w for w in c0['why'] if w != '화면 가장자리에 걸림'])
        r = one(mid)
        check('R1c 같은 덩어리가 화면 안이었다면 먼 의심(.98 m, 꼭대기 .128)', r is not None and r.get('far') is True, None if r is None else (r['dist'], r['top']))
# G: Lv3 FAR-LOOK-01 Q2 (b) — 세운 물품을 ITEM_R_FAR(1.40 m)에서 찾았을 때 다시 재기 전 접근(drive_to)도
#    LOWOBS 띠가 접근 거리 전체를 덮는지, 40 s 상한 안인지(누운 물품 near_first는 3의 test_o4_near N7·N8).
dt_src = t[t.index('        def drive_to(t, stop_x, label):'):]
dt_src = dt_src[:dt_src.index('\n        p1 = tf_pt(')]
check('G1 drive_to: 남은 접근 띠(remain)를 매 tick 검사·40 s 상한·속도 법칙(소스)',
      "hits = lowobs_band(LOWOBS['cnt'], x, y, t, remain, LOWOBS['item_r'])" in dt_src and 'mono() - t0 > 40' in dt_src
      and 'send(min(a.vx, 0.6 * remain + 0.015)' in dt_src)
if SS is not None:
    import numpy as _np
    L1X = -0.092              # r6.urdf base_fixed: link1은 base_link 뒤 .092(base_footprint와 x 같음)
    PRE = 0.42                # --premeasure-x 기본(link1 앞)
    m_pre = __import__('re').search(r"'--premeasure-x', type=float, default=([0-9.]+)", t)
    PRE = float(m_pre.group(1)) if m_pre else PRE
    d_far = SS.ITEM_R_FAR if hasattr(SS, 'ITEM_R_FAR') else 1.40
    remain0 = d_far - L1X - PRE                     # 출발 때 drive_to remain(물품 link1 앞 − stop_x)
    front, hw = SS.FOOT[1], SS.FOOT[3] + SS.LOWOBS_MARGIN
    tgt = (d_far, 0.0); item_r = 0.10               # 차체 (0,0) +x 방향, 물품 1.40 m
    cell = SS.LOWOBS_CELL
    miss = []
    for sx in _np.arange(front + cell / 2, front + remain0 - cell / 2, cell):
        for yy in (0.0, hw - cell / 2, -(hw - cell / 2)):
            if math.hypot(sx - tgt[0], yy) < item_r + cell:
                continue
            k = (math.floor(sx / cell), math.floor(yy / cell))
            if not SS.lowobs_band({k: SS.LOWOBS_NEED}, 0.0, 0.0, tgt, remain0, item_r):
                miss.append((round(float(sx), 3), yy))
    beyond = (math.floor((front + remain0 + 0.06) / cell), 0)
    side = (math.floor(0.5 / cell), math.floor((hw + 0.04) / cell))
    check('G2 1.40 m 출발: 앞 끝부터 접근 거리 끝까지 띠 안 칸(가운데·좌우 끝)이 모두 잡힘, 띠 끝 너머·옆 밖은 안 잡힘',
          not miss and not SS.lowobs_band({beyond: 9}, 0, 0, tgt, remain0, item_r) and not SS.lowobs_band({side: 9}, 0, 0, tgt, remain0, item_r),
          f'remain {remain0:.3f} m(앞 끝 {front:.3f}~{front + remain0:.3f}), 반폭 {hw:.3f}, 빠진 칸 {miss[:4]}')
    times = {}
    for spd in (2.0, 1.0, 0.5):                     # --speed 기본 2.0(SPEED-X2), 범위 .5~2.0; a.vx = .06 × SPD
        vx = 0.06 * spd; r = remain0; tt = 0.0
        while r > 0.005 and tt < 100:
            r -= min(vx, 0.6 * r + 0.015) * 0.05; tt += 0.05
        times[spd] = round(tt, 1)
    check('G3 1.40 m 출발 접근 시간(명목, 바퀴 지연 없음)이 40 s 상한 안 — --speed 2.0·1.0·0.5', all(v < 40 for v in times.values()),
          f'{times} s(속도 .5는 여유 약 4 s; 넘으면 drive_to는 그 자리에서 다시 재기로 이어감)')
print('결과:', 'ALL PASS' if not FAILS else 'FAIL %d %s' % (len(FAILS), FAILS))
sys.exit(1 if FAILS else 0)
