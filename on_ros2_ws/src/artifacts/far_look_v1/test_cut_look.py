#!/usr/bin/env python3
"""12-10 밤 '잘린 의심'(search_spin cut_suspect·cut_look) 확인: 소스 검사 + 191729 실제 자료로 cut_suspect 판정 재현."""
import json, math, os, sys
from pathlib import Path
HERE = Path(__file__).resolve().parents[1]
t = (HERE / 'pi' / 'search_spin.py').read_text(encoding='utf-8')
FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, info)
    if not ok:
        FAILS.append(name)


cs = t[t.index('    def cut_suspect('):t.index('    def cut_look(')]
cl = t[t.index('    def cut_look('):t.index('    def search_cont(')]
sc = t[t.index('    def search_cont('):]
sc = sc[:sc.index('        return None\n')]
check('C1 위 가장자리만(왼·오른·아래 닿으면 아님)', "y == 0 and x > 0 and x + cw < W and y + ch < H" in cs)
check('C2 사유는 가장자리(+높이)만(FAR-LOOK-01: 먼 것은 +거리), 너비·거리·꼭대기 상한은 그대로',
      ("w <= {'화면 가장자리에 걸림', '높이'}" in cs or "w <= ({'화면 가장자리에 걸림', '높이'} | ({'거리'} if far else set()))" in cs)
      and 'OAR.WIDTH_MIN <= c[\'width\'] <= OAR.WIDTH_MAX' in cs
      and ("OAR.R_MIN <= c['dist'] <= OAR.R_MAX" in cs or ("r_hi = ITEM_R_FAR if far else OAR.R_MAX" in cs and "OAR.R_MIN <= c['dist'] <= r_hi" in cs))
      and "c['top'] <= OAR.TOP_MAX" in cs)
check('C3 확인은 바퀴 멈춘 뒤 보기 자세(j4 −.20)에서 같은 자리 10장 confirm', 'BIN_LOOK_DJ4' in cl and "confirm(kind, near=c0['xy'], near_r=0.10" in cl
      and sc.index('stop(); spin(0.4)\n                        res, why = cut_look') > 0)
check('C4 확인 뒤 항상(실패·예외 포함) 정면 복귀', "finally:\n            arm_to(list(FRONT_Q)" in cl
      or "finally:\n            OAR.R_MAX = r_saved\n            arm_to(list(FRONT_Q)" in cl)   # FAR-LOOK-01: R_MAX 되돌린 뒤 바로 정면
check('C5 물품 찾기에만(수거함 찾기는 그대로), 기존 후보가 없을 때만', "if not sus and kind == 'item':" in sc)
check('C6 확인 안 되면 그 자리 건너뜀(같은 자리 반복 없음)', "dismissed.append(cut['xy'])" in sc)
check('C7 사진·실행 기록 남김', ("save_photo('suspectcut'" in cl or "save_photo('suspectfar' if far else 'suspectcut'" in cl) and 'RUNLOG.append(dict(cut_look=' in cl)

# 실제 자료 재현: 191729 접근 장면에서 cut_suspect 조건(위 가장자리만·사유·너비·거리·꼭대기)을 그대로 적용
try:
    sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE / 'pi'))
    import numpy as np, cv2
    import importlib
    sys.argv = ['x']
    SS = importlib.import_module('search_spin')
    import capture_pose_v2_search as CPS
except Exception as e:   # noqa: BLE001
    print('SKIP 실제 자료 재현(모듈 없음)', e); SS = None
D = HERE.parents[2] / 'artifacts' / 'auto_teach_data' / '20261210T191729'
if SS is not None and D.exists():
    OAR = SS.OAR
    poses = json.load(open(HERE.parents[2] / 'arm_poses.json'))
    OFF = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
    OAR.TOP_MIN, OAR.TOP_MAX = max(0.02, .133 - .035), .133 + .035
    hit = {}
    for ep in ('ep_001', 'ep_002'):
        K = np.array(json.load(open(next((D / ep / 'photos').glob('*.json'))))['K'])
        n = 0
        for line in open(D / ep / 'approach' / 'frames.jsonl'):
            r = json.loads(line)
            p = D / ep / 'approach' / 'frames' / f"{r['i']:06d}_depth.png"
            if not p.exists():
                continue
            dep = cv2.imread(str(p), cv2.IMREAD_UNCHANGED)
            j = r['joints']; q = [j['joint1'] - OFF[0], j['joint2'] - OFF[1], j['joint3'] - OFF[2], j['joint4'] - OFF[3]]
            Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
            x, y, yaw = r['odom']; c, s = math.cos(yaw), math.sin(yaw)
            T = SS.cam_fix((np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb).tolist())
            f = OAR.find_roi(SS.cut_range_edges(dep, K, T), K, T, (x, y))
            H, W = dep.shape
            for cc in f.get('rejected') or []:
                w = set(cc.get('why') or [])
                xx, yy, cw, ch = cc['roi']
                if ('화면 가장자리에 걸림' in w and w <= {'화면 가장자리에 걸림', '높이'} and yy == 0 and xx > 0 and xx + cw < W and yy + ch < H
                        and OAR.WIDTH_MIN <= cc['width'] <= OAR.WIDTH_MAX and OAR.R_MIN <= cc['dist'] <= OAR.R_MAX and cc['top'] <= OAR.TOP_MAX):
                    n += 1
                    break
        hit[ep] = n
    check('C8 191729 실제 자료: 두 회차 모두 잘린 의심이 뜸(예전엔 0)', all(v > 0 for v in hit.values()), hit)
print('결과:', 'ALL PASS' if not FAILS else 'FAIL %d' % len(FAILS))
sys.exit(1 if FAILS else 0)
