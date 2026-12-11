#!/usr/bin/env python3
"""ITEM-COLOR-01 시험(python3): 콜라 후보 빨강 비율 확인 — 합성 영상 + 205910·202958 실물 사진 재생."""
import sys, os, json, math, glob
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'pi')); sys.path.insert(0, os.path.join(HERE, '..', '..'))
sys.argv = ['x']
import search_spin as SS  # noqa: E402
FAIL = []
def check(n, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + n + ('' if ok else f' — {info}'))
    if not ok: FAIL.append(n)

img = np.full((360, 640, 3), 120, np.uint8)          # 회색 바닥(RGB)
img[50:150, 100:140] = (200, 20, 25)                  # 빨간 캔
img[200:240, 300:400] = (15, 15, 15)                  # 검은 어댑터
f = dict(ok=False, roi=None, candidates=[dict(roi=(92, 42, 56, 116), xy=(1, 0)), dict(roi=(292, 192, 116, 56), xy=(1, 1))], rejected=[])
g = SS.drop_wrong_color(json.loads(json.dumps(f)), img, 'coke250')
check('C1 빨간 후보만 남고 ok·roi 다시 정함', g['ok'] and g['roi'] == [92, 42, 56, 116] and len(g['candidates']) == 1
      and g['candidates'][0]['red'] > 0.3, g)
check('C2 검은 후보는 rejected(why 색)', any(str(r['why'][0]).startswith('색(빨강') for r in g['rejected']), g['rejected'])
g = SS.drop_wrong_color(json.loads(json.dumps(f)), None, 'coke250')
check('C3 영상 없으면 모두 뺌(fail-closed)', not g['ok'] and not g['candidates'] and g['rejected'][0]['why'] == ['색 확인 불가(영상 없음)'])
g = SS.drop_wrong_color(json.loads(json.dumps(f)), img, 'chocoemong190_choco')
check('C4 규칙 없는 물품은 그대로', g == json.loads(json.dumps(f)))
f1 = dict(ok=True, roi=(292, 192, 116, 56), candidates=[dict(roi=(292, 192, 116, 56), xy=(1, 1))], rejected=[], reason='')
g = SS.drop_wrong_color(json.loads(json.dumps(f1)), img, 'coke250')
check('C5 하나뿐인 후보가 검으면 ok False·roi None', not g['ok'] and g['roi'] is None and '색이 다른' in g['reason'])
check('C6 빨강 비율 계산(상자 반이 빨강)', abs(SS.red_frac(img, (100, 50, 80, 100)) - 0.5) < 0.01)

# 실물 재생: 사진 json(K·joints·odom) + 깊이 → search_spin과 같은 find_roi_split → 색 확인
try:
    import cv2
    import capture_pose_v2_search as CPS
    A = os.path.expanduser('~/waffle-mpx-lyrical/artifacts')
    poses = json.load(open(os.path.expanduser('~/waffle-mpx-lyrical/arm_poses.json')))
    OFF = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
    def run(pat, orient):
        exp = SS.ITEM_TOP['coke250'][orient]
        SS.OAR.TOP_MIN, SS.OAR.TOP_MAX = max(0.02, exp - 0.035), exp + 0.035
        kept, dropped = 0, 0
        for jf in sorted(glob.glob(pat)):
            m = json.load(open(jf)); dp = jf[:-5] + '_depth.png'
            if not os.path.exists(dp) or 'joints' not in m or (m.get('orientation') not in (None, orient)):
                continue
            dep = cv2.imread(dp, cv2.IMREAD_UNCHANGED); rgb = cv2.imread(jf[:-5] + '.jpg')[:, :, ::-1]; K = np.array(m['K'])
            j = m['joints']; q = [j['joint1'] - OFF[0], j['joint2'] - OFF[1], j['joint3'] - OFF[2], j['joint4'] - OFF[3]]
            Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
            x, y, yaw = m['odom_xyyaw']; c_, s_ = math.cos(yaw), math.sin(yaw)
            To = np.array([[c_, -s_, 0, x], [s_, c_, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]])
            T = SS.cam_fix((To @ Tb).tolist(), SS.CAM_PITCH_FIX_DEG)
            f = SS.find_roi_split(SS.cut_range_edges(dep, K, T), K, T, (x, y))
            n0 = len(f['candidates']); f = SS.drop_wrong_color(f, rgb, 'coke250')
            kept += len(f['candidates']); dropped += n0 - len(f['candidates'])
        return kept, dropped
    k, d = run(f'{A}/at205910_errors/coke*.json', 'lying')
    check('R1 205910 누운 캔 거짓 후보(전선·어댑터) 모두 빠짐', k == 0 and d >= 5, (k, d))
    k, d = run(f'{A}/auto_teach_data/20261210T205910/ep_003/photos/coke*.json', 'lying')
    check('R2 3회차 누운 캔 거짓 후보(어댑터) 모두 빠짐', k == 0 and d >= 3, (k, d))
    k, d = run(f'{A}/bin_run_20261210T202958_cokefail/coke*.json', 'standing')
    check('R3 202958 세운 콜라 후보는 남음', k >= 6 and d == 0, (k, d))
    k, d = run(f'{A}/at205910_errors/coke*.json', 'standing')
    check('R4 205910 세운 콜라(벽 앞) 후보 남음', k >= 2 and d == 0, (k, d))
except FileNotFoundError as e:
    print('실물 재생 건너뜀(자료 없음):', e)
print('결과:', 'ALL PASS' if not FAIL else f'FAIL {FAIL}')
sys.exit(1 if FAIL else 0)
