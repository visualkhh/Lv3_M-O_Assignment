"""ROAM-SEARCH-01 (a) FOV 근거: 1.40 m 밖 '먼 의심' 거리 상한 FAR_SUSPECT_MAX.
FK(URDF r6, 실제 정면 자세 관절) + 공장 K(640x360) + cam_fix 4.35°±.8°(Lv3 Q2, 부호는 search_spin cam_fix 그대로).
물품(세운 콜라·초코·포켓볼, 누운 .0525)의 '바닥 닿는 아래 끝'이 화면 안(위 가장자리 아래 10 px)인 최대 중심 거리를 방향 0·±20°에서 구함.
아래 끝이 보여야 깊이 덩어리가 바닥과 이어져 폭·거리를 잴 수 있다(꼭대기는 잘려도 의심은 됨 — cut_suspect와 같은 방식)."""
import sys, json, math
sys.path.insert(0, 'lessons/13-react/yolo_near'); sys.argv = ['x']
import numpy as np
import yolo_near_extract as Y
tree = Y.Tree(str(Y.URDF))
j = json.load(open('artifacts/mission_run_v2/run_20261211T105913/cokesuspect_2612111100.json'))
K = np.asarray(j['K'], float).reshape(3, 3); W, H = 640, 360
pos_front = Y.joints_pos(j['joints'])
pos_look = dict(joint1=0.0, joint2=-0.2531, joint3=1.129, joint4=-1.0001, gripper_left_joint=0.018, gripper_right_joint=0.018)
out = {}
for pname, pos in (('front', pos_front), ('look', pos_look)):
    T0 = np.asarray(tree.transform('camera_color_optical_frame', pos, root='base_footprint'), float)
    for tilt in (Y.PITCH - 0.8, Y.PITCH, Y.PITCH + 0.8):
        T = Y.cam_fix(T0, tilt); Ti = np.linalg.inv(T)
        res = {}
        for brg in (-20, 0, 20):
            dmax = None
            for d in np.arange(0.40, 4.01, 0.01):
                p = np.array([d * math.cos(math.radians(brg)), d * math.sin(math.radians(brg)), 0.01, 1.0])   # 바닥 위 1 cm(아래 끝)
                c = Ti @ p
                if c[2] <= 0: break
                u, v = K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2]
                if 0 <= u < W and 10 <= v < H: dmax = round(float(d), 2)
                elif v < 10: break
            res[brg] = dmax
        out[f'{pname} tilt {tilt:.2f}'] = res
        print(pname, f'tilt {tilt:.2f}°', '바닥 위 1 cm가 화면 안인 최대 거리(방향 −20/0/+20°):', res)
json.dump(out, open('artifacts/roam_v1/fov_far.json', 'w'), indent=1, ensure_ascii=False)
