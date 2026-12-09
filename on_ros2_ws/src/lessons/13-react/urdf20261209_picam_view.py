#!/usr/bin/env python3
"""URDF 수정본(4f86395c) 기준 차체 Pi 카메라 시야 계산 (PC 모형만, 실물 0).

- Pi 카메라 자세: 새 URDF pi_mount_joint(base_link → .0738, 0, .057, 위로 5.7°) / 비교용 옛 기준(.073, −.011, .084, 수평)
- 내부값: 우리 체커보드 보정 400×300(PICAM_FOV_CALIB.md: fx 316.5 fy 316.0 cx 200.2 cy 156.6, k1..k3·p1·p2)
1) 앞 바닥 사각: 화면 맨 아래 줄 화소가 바닥(z=0)에 닿는 거리 — 렌즈 기준과 차체 충돌 상자 앞면(x .069) 기준
2) 바닥 가로 폭: 차체 앞면에서 .20/.30/.40 m 줄이 화면에 들어오는 좌우 범위
3) 팔·든 물품 가림: 정지 자세(front, capture=B, drive_v2, 접힘)와 바닥 잡기 근처 자세(관절 격자에서 손끝 z .02~.10, x .25~.50, j1 0)에서
   팔 충돌 메시 꼭짓점을 화면에 투영해 덮는 비율(링크별 볼록 껍질 합)과 맨 아래 40줄 안 비율. 든 물품은 손끝 중심 60×60×133 mm 세운 상자 근사.
사용: python3 urdf20261209_picam_view.py <새 out_dir>
"""
import itertools, json, sys
from pathlib import Path
import numpy as np
import cv2

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import urdf20261209_fcl_recheck as R             # noqa: E402
import capture_pose_v2_geometry as G             # noqa: E402

W, H = 400, 300
K = np.array([[316.5, 0, 200.2], [0, 316.0, 156.6], [0, 0, 1.]])
D = np.array([.216, -.529, -.001, .0005, .304])
BASE_FRONT_X = .069          # base_link 충돌 상자 앞면(−.064 + .266/2), base_footprint와 x 같음


def cam_T(tree, pos):
    return tree.transform('pi_camera_optical_frame', pos, root='base_footprint')


def floor_hits(T, us, v):
    pts = cv2.undistortPoints(np.array([[[u, v]] for u in us], np.float64), K, D).reshape(-1, 2)
    out = []
    for (x, y) in pts:
        d = T[:3, :3] @ np.array([x, y, 1.]); o = T[:3, 3]
        out.append(None if d[2] >= 0 else (o + d * (-o[2] / d[2])).tolist())
    return out


def visible_y_range(T, x_line):
    """바닥 줄 x = x_line(base_footprint)에서 화면에 들어오는 y 범위(왜곡 포함 투영으로 판정)."""
    ys = np.linspace(-1.0, 1.0, 2001)
    P = np.stack([np.full_like(ys, x_line), ys, np.zeros_like(ys)], 1)
    Ti = np.linalg.inv(T)
    pc = (Ti[:3, :3] @ P.T).T + Ti[:3, 3]
    ok = pc[:, 2] > 1e-3
    uv, _ = cv2.projectPoints(pc[ok], np.zeros(3), np.zeros(3), K, D)
    uv = uv.reshape(-1, 2)
    inside = (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)
    yy = ys[ok][inside]
    return [round(float(yy.min()), 3), round(float(yy.max()), 3)] if len(yy) else None


def coverage(T, q, tree, item=False):
    v = G.arm_vertices(q)
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q)); pos.update(gripper_left_joint=.01, gripper_right_joint=.01,
                                                                            wheel_left_joint=0., wheel_right_joint=0.)
    ee = tree.transform('end_effector_link', pos, root='base_footprint')[:3, 3]
    if item:
        c = np.array(list(itertools.product((-.03, .03), (-.03, .03), (-.0665, .0665)))) + ee
        v = dict(v, item=c)
    Ti = np.linalg.inv(T); mask = np.zeros((H, W), np.uint8); per = {}
    for n, P in v.items():
        pc = (Ti[:3, :3] @ P.T).T + Ti[:3, 3]
        pc = pc[pc[:, 2] > .01]
        if not len(pc):
            continue
        uv, _ = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), K, D)
        uv = uv.reshape(-1, 2)
        if not ((uv[:, 0] > -W) & (uv[:, 0] < 2 * W) & (uv[:, 1] > -H) & (uv[:, 1] < 2 * H)).any():
            continue
        m = np.zeros_like(mask)
        hull = cv2.convexHull(np.clip(uv, -4 * W, 4 * W).astype(np.int32))
        cv2.fillConvexPoly(m, hull, 1)
        if m.any():
            per[n] = round(float(m.mean()), 4); mask |= m
    return dict(frac=round(float(mask.mean()), 4), bottom40_frac=round(float(mask[-40:].mean()), 4), per_link=per,
                ee=[round(float(x), 3) for x in ee])


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=False)
    new_base = R.build_new_base(out / 'robot_urdf20261209_base.urdf')
    res = dict(schema='urdf20261209_picam_view_v1', execution_allowed=False, zip_sha256=R.F.sha(R.ZIP), new_base_sha256=R.F.sha(new_base),
               source_sha256=R.F.sha(__file__), K=K.tolist(), D=D.tolist(), image=[W, H], base_front_x=BASE_FRONT_X,
               limitations=['Pi camera bracket not in URDF', 'convex hull per link (over-estimates concave parts)', 'item = 60x60x133 box at end_effector',
                            'calibration K/D from 1640x1232 scaled (400x300 crop assumption, PICAM_FOV_CALIB.md)'],
               models={})
    pos0 = dict(joint1=0., joint2=0., joint3=0., joint4=0., gripper_left_joint=.01, gripper_right_joint=.01, wheel_left_joint=0., wheel_right_joint=0.)
    for tag, base in (('old', R.OLD_BASE), ('new', new_base)):
        G.URDF = base; G._C = None
        tree = G._cache()[0]
        T = cam_T(tree, pos0)
        us = [0, 100, 200, 300, 399]
        hits = floor_hits(T, us, H - .5)
        lens = T[:3, 3]
        fl = {str(u): (None if h is None else dict(x=round(h[0], 3), y=round(h[1], 3), from_lens=round(float(np.hypot(h[0] - lens[0], h[1] - lens[1])), 3),
                                                   ahead_of_base_front=round(h[0] - BASE_FRONT_X, 3))) for u, h in zip(us, hits)}
        m = dict(lens_xyz=[round(float(x), 4) for x in lens], optical_axis=[round(float(x), 4) for x in T[:3, 2]], bottom_row_floor=fl,
                 floor_y_range={f'{d:.2f}': visible_y_range(T, BASE_FRONT_X + d) for d in (.20, .25, .30, .40)})
        if tag == 'new':
            POSES = dict(R.POSES)
            P1 = R.P1
            tgt = {k: [R.SM.to_tick(q, o) for q, o in zip(v, R.OFF)] for k, v in R.SM.TARGETS.items()}
            POSES['front'] = [P1.to_raw(t) - o for t, o in zip(tgt['front'], R.OFF)]
            POSES['capture'] = [P1.to_raw(t) - o for t, o in zip(tgt['capture'], R.OFF)]
            for k, s in R.STARTS.items():
                POSES[k] = [P1.to_raw(t) - o for t, o in zip(s, R.OFF)]
            m['poses'] = {k: dict(q=[round(x, 4) for x in q], arm=coverage(T, q, tree), with_item=coverage(T, q, tree, item=True)) for k, q in POSES.items()}
            qs, _ = R.grid()
            reach = []
            for q in qs:
                if q[0] != 0.:
                    continue
                pos = dict(pos0, joint1=q[0], joint2=q[1], joint3=q[2], joint4=q[3])
                ee = tree.transform('end_effector_link', pos, root='base_footprint')[:3, 3]
                if .02 <= ee[2] <= .10 and .25 <= ee[0] <= .50:
                    c = coverage(T, q, tree, item=True)
                    reach.append(dict(q=[round(x, 4) for x in q], **c))
            reach.sort(key=lambda r: -r['frac'])
            m['floor_reach'] = dict(n=len(reach), max_frac=reach[0]['frac'] if reach else None,
                                    max_bottom40=max((r['bottom40_frac'] for r in reach), default=None), top=reach[:8])
        res['models'][tag] = m
        print(tag, 'lens', m['lens_xyz'], 'bottom-centre floor', fl['200'], 'y@.30', m['floor_y_range']['0.30'], flush=True)
    for k, p in res['models']['new']['poses'].items():
        print('pose', k, 'arm', p['arm']['frac'], 'with_item', p['with_item']['frac'], 'bottom40', p['with_item']['bottom40_frac'], p['with_item']['per_link'])
    fr = res['models']['new']['floor_reach']; print('floor_reach n', fr['n'], 'max', fr['max_frac'], 'bottom40', fr['max_bottom40'])
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('result', out / 'result.json', R.F.sha(out / 'result.json'))


if __name__ == '__main__':
    main()
