"""ROAM-SEARCH-02 시험용 카메라 자료: FK(URDF r6, 실제 정면 자세 관절 run 105913) + 공장 K(640x360).
base_footprint → camera_color_optical_frame 4×4를 cam_fix 전(원 FK)으로 저장한다. 시험은 search_spin과 같은 cam_fix(4.35°)를 곱해 쓴다.
보기 자세 관절은 fov_far.py와 같다(정면에서 j4 −.20). 실행: python3 artifacts/roam_v2/cam_fixture.py (저장소 뿌리에서)."""
import json
import sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'lessons/13-react/yolo_near')); sys.argv = ['x']
import yolo_near_extract as Y  # noqa: E402
tree = Y.Tree(str(Y.URDF))
j = json.load(open(ROOT / 'artifacts/mission_run_v2/run_20261211T105913/cokesuspect_2612111100.json'))
K = np.asarray(j['K'], float).reshape(3, 3)
pos_front = Y.joints_pos(j['joints'])
pos_look = dict(joint1=0.0, joint2=-0.2531, joint3=1.129, joint4=-1.0001, gripper_left_joint=0.018, gripper_right_joint=0.018)
out = dict(K=K.tolist(), W=640, H=360, urdf=str(Y.URDF.relative_to(ROOT)), source='artifacts/mission_run_v2/run_20261211T105913/cokesuspect_2612111100.json',
           note='T_base_cam = base_footprint → camera_color_optical_frame (cam_fix 전). 정면 = 실제 관절, 보기 = 정면 j4 −.20(fov_far.py와 같음)')
for name, pos in (('front', pos_front), ('look', pos_look)):
    out['T_base_cam_' + name] = np.asarray(tree.transform('camera_color_optical_frame', pos, root='base_footprint'), float).round(6).tolist()
json.dump(out, open(Path(__file__).with_name('cam_fixture.json'), 'w'), indent=1)
print(json.dumps({k: (v if k.startswith('T_') else '…') for k, v in out.items()}, indent=0)[:900])
