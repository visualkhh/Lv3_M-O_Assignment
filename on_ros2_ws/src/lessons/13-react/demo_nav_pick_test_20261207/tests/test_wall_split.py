#!/usr/bin/env python3
"""12-10 밤 WALL-SPLIT-01(「VLA 261210 2」 run 202958 분석 → 「VLA 261210 1」 수정): 벽·칸막이 바로 앞 콜라가 뒤 벽 아래 띠와
화면에서 맞닿아 한 덩어리로 거부되던 것 → orbit_auto_roi.label에 이웃 깊이 차 < tol일 때만 잇기(기본 None = 예전), search_spin만 .03."""
import json, math, sys, time
from pathlib import Path
import numpy as np, cv2
HERE = Path(__file__).resolve().parent
L13 = HERE.parent.parent
sys.path.insert(0, str(L13)); sys.path.insert(0, str(HERE.parent / 'pi'))
sys.argv = ['x']
import search_spin as SS        # noqa: E402
import capture_pose_v2_search as CPS   # noqa: E402
OAR = SS.OAR
ok = n = 0
def check(name, cond, info=''):
    global ok, n
    n += 1; ok += bool(cond); print('PASS' if cond else 'FAIL', name, info)

import hashlib
check('W1 orbit_auto_roi.py는 그대로(1d2875a6, 원주·찌그러짐 도구 SHA 고정)', hashlib.sha256((L13 / 'orbit_auto_roi.py').read_bytes()).hexdigest()[:8] == '1d2875a6')
ssrc = (HERE.parent / 'pi' / 'search_spin.py').read_text()
check('W1 search_spin 물품 찾기만 find_roi_split(.03), 끝나면 label 되돌림', SS.ITEM_DEPTH_TOL == 0.03 and 'find_roi_split(cut_range_edges(dep' in ssrc
      and 'drop_near_bins(find_roi(' not in ssrc and OAR.label is SS._OAR_LABEL)

# W2 label 단위: 두 깊이 띠가 맞닿은 마스크
mask = np.ones((10, 20), bool); D = np.full((10, 20), 1.1); D[3:, 5:9] = 0.6
l0, c0 = OAR.label(mask)
l1, c1 = SS.label_split(mask, D, 0.03)
check('W2 깊이 안 주면 1 덩어리(예전), .03이면 앞 물체와 뒤 벽 2 덩어리', c0 == 1 and c1 == 2, (c0, c1))
D2 = 1.0 + 0.004 * np.arange(10)[:, None] + 0 * D   # 비스듬한 면(한 줄에 4 mm)은 안 끊김
check('W2 비스듬한 한 면(이웃 4 mm)은 끊지 않음', SS.label_split(mask, D2, 0.03)[1] == 1)

poses = json.load(open(L13.parent.parent / 'arm_poses.json'))
OFF = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
def frame(name):
    m = json.loads((HERE / 'data' / f'{name}.json').read_text())
    dep = cv2.imread(str(HERE / 'data' / f'{name}_depth.png'), cv2.IMREAD_UNCHANGED)
    j = m['joints']; q = [j['joint1'] - OFF[0], j['joint2'] - OFF[1], j['joint3'] - OFF[2], j['joint4'] - OFF[3]]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    T = SS.cam_fix((np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb).tolist(), SS.CAM_PITCH_FIX_DEG)
    return dep, list(map(float, m['K'])), T, (x, y)
def roi(name, tol):
    dep, K, T, b = frame(name)
    OAR.TOP_MIN, OAR.TOP_MAX = 0.133 - 0.035, 0.133 + 0.035
    t0 = time.perf_counter(); f = (SS.find_roi_split if tol else OAR.find_roi)(SS.cut_range_edges(dep, K, T), K, T, b); return f, time.perf_counter() - t0
for nm in ('cokesuspect_2612102031', 'cokereject_2612102030'):
    fo, _ = roi(nm, None); fn, dt = roi(nm, 0.03)
    c = fn['candidates'][0] if fn['ok'] else {}
    check(f'W3 202958 실물 {nm}: 예전 못 찾음 → 새것 콜라 1개(꼭대기 .13~.14·폭 ≤.07)',
          not fo['ok'] and fn['ok'] and 0.125 <= c['top'] <= 0.145 and c['width'] <= 0.07, (fo['reason'], c.get('top'), c.get('width'), c.get('dist'), f'{dt:.2f}s'))
fo, _ = roi('binonly_cokefound_2612101358', None); fn, _ = roi('binonly_cokefound_2612101358', 0.03)
check('W4 수거함만 찍힌 13:58 사진: 예전은 수거함 왼벽(폭 .16)을 물품으로 잡음, 새것은 후보 2개로 거부(fail-closed)',
      fo['ok'] and fo['candidates'][0]['width'] > 0.12 and not fn['ok'], (fo['ok'], fn['reason']))
check('W5 끝난 뒤 OAR.label 원래 것', OAR.label is SS._OAR_LABEL)
print(f'{ok}/{n} passed')
sys.exit(0 if ok == n else 1)
