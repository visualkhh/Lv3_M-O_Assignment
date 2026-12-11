import sys, json, math
sys.path.insert(0, 'yolo_near'); sys.argv=['x']
import numpy as np
import yolo_near_extract as Y
tree = Y.Tree(str(Y.URDF)); print("URDF", Y.URDF)
j = json.load(open('/home/pa4/waffle-mpx-lyrical/artifacts/mission_run_v2/run_20261211T105913/cokesuspect_2612111100.json'))
K = j['K']; W, H = 640, 360
pos = Y.joints_pos(j['joints'])
T_cam = Y.cam_fix(np.asarray(tree.transform('camera_color_optical_frame', pos, root='base_footprint'), float))
cam = T_cam[:3, 3]; print('cam base xyz', np.round(cam, 3))
items = dict(coke=(0.133, 0.02625), choco=(0.118, 0.025), poke=(0.170, 0.0264))
for name, (h, r) in items.items():
    print('==', name)
    for d in (0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5):
        row = []
        for brg in (-30, -20, 0, 20, 30):
            cx, cy = d * math.cos(math.radians(brg)), d * math.sin(math.radians(brg))
            b, cut = Y.cylinder_box(T_cam, K, W, H, cx, cy, 0.0, h, r)
            row.append('밖' if b is None else ('잘림' if cut else f'{b[1]}-{b[1]+b[3]}/{b[2]}px'))
        print(f'd {d:.1f}', row)
print('##### 보기 자세(bin_look present, 정면에서 j4 -.20)')
pos2 = dict(joint1=0.0, joint2=-0.2531, joint3=1.129, joint4=-1.0001, gripper_left_joint=0.018, gripper_right_joint=0.018)
T2 = Y.cam_fix(np.asarray(tree.transform('camera_color_optical_frame', pos2, root='base_footprint'), float))
for name, (h, r) in items.items():
    print('==', name)
    for d in (0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6):
        row = []
        for brg in (-25, -15, 0, 15, 25):
            cx, cy = d * math.cos(math.radians(brg)), d * math.sin(math.radians(brg))
            b, cut = Y.cylinder_box(T2, K, W, H, cx, cy, 0.0, h, r)
            row.append('밖' if b is None else ('잘림' if cut else f'{b[1]}-{b[1]+b[3]}/{b[2]}px'))
        print(f'd {d:.1f}', row)
