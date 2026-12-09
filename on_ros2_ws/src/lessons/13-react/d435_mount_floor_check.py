#!/usr/bin/env python3
"""D435 장착값 두 모형(옛 r6_nominal / 새 URDF 수정본 4f86395c 제작자 값)의 바닥 맞음 비교 (PC, 기존 사진만, 실물 0).

12-08 집기 기록 사진(artifacts/demo_photos/*/*.json + *_depth.png, 정렬 깊이 640x480 mm, 컬러 K, /joint_states)으로
  T(base_footprint ← color 광학) = FK(base_footprint → camera_link; 논리각 = js − 저장 offsets) · 우리 D435 공장 외부값(depth→color)
를 두 모형으로 만들고, 깊이 점을 바닥 좌표로 옮겨 바닥 평면을 맞춘다(같은 화소 집합, 같은 RANSAC 시드).
TF가 맞으면 바닥은 z = 0, 기울기 0이어야 한다. 비교 값: 평면 높이(바닥 점 중심에서), 앞뒤 기울기(pitch 성분), 좌우 기울기(roll 성분).
한계(결과에 그대로 적음):
  - 높이·숙임만 보인다. 옆(y)·앞뒤(x) 이동과 yaw는 바닥만으로 안 보인다 → B1(표시점)이 필요.
  - 관절 영점·처짐 오차와 D435 깊이 배율 오차가 장착 오차와 섞인다(어느 모형이 '로봇 전체로' 바닥을 더 잘 맞추는지만 말함).
사용: python3 d435_mount_floor_check.py <새 out_dir>
"""
import glob, json, math, sys
from pathlib import Path
import numpy as np
import cv2

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import urdf20261209_fcl_recheck as R             # noqa: E402
from nominal_urdf_fk import Tree                 # noqa: E402

REPO = R.REPO
PHOTOS = sorted(glob.glob(str(REPO / 'artifacts/demo_photos/*/*.json')))
OFF = list(R.P1.OFFSETS)
# 우리 D435 공장 외부값 Depth→Color (artifacts/meas_20261209/d435_intrinsics_20261209T155226.txt 473~479줄)
R_DC = np.array([[0.999987, 0.00366121, 0.00351446], [-0.00363862, 0.999973, -0.00641454], [-0.00353785, 0.00640167, 0.999973]])
t_DC = np.array([0.015095149166882, -0.000126248894957826, 0.000128658735775389])
M = np.array([[0, 0, 1.], [-1, 0, 0], [0, -1, 0]])          # 광학(z앞 x오른 y아래) → 링크(x앞 y왼 z위)


def T_camlink_coloropt():
    """camera_link(=depth 링크 좌표) → color 광학 프레임. p_color = R p_depth + t (광학 좌표)."""
    T_dopt_copt = np.eye(4); T_dopt_copt[:3, :3] = R_DC.T; T_dopt_copt[:3, 3] = -R_DC.T @ t_DC
    T_link_dopt = np.eye(4); T_link_dopt[:3, :3] = M
    return T_link_dopt @ T_dopt_copt


def fit_plane(P, seed=0, iters=300, tol=.006):
    rng = np.random.default_rng(seed); best = None
    for _ in range(iters):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0]); nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if n[2] < 0:
            n = -n
        inl = np.abs((P - s[0]) @ n) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    Q = P[best]; c = Q.mean(0)
    w, v = np.linalg.eigh(np.cov((Q - c).T)); n = v[:, 0]   # 12-09: full SVD(N×N U)가 23 GB를 써서 OOM → 3×3 공분산 고유벡터
    if n[2] < 0:
        n = -n
    return n, c, float(best.mean())


def main():
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=False)
    new_base = R.build_new_base(out / 'robot_urdf20261209_base.urdf')
    trees = {'old': Tree(str(R.OLD_BASE)), 'new': Tree(str(new_base))}
    TCO = T_camlink_coloropt()
    rows = []
    for f in PHOTOS:
        meta = json.load(open(f))
        dp = f[:-5] + '_depth.png'
        if not Path(dp).exists() or 'joints' not in meta:
            continue
        D = cv2.imread(dp, cv2.IMREAD_UNCHANGED).astype(np.float64) / 1000.0
        K = meta['K']; H, W = D.shape
        js = meta['joints']; q = [js[j] - o for j, o in zip(('joint1', 'joint2', 'joint3', 'joint4'), OFF)]
        pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q)); pos.update(gripper_left_joint=.01, gripper_right_joint=.01,
                                                                             wheel_left_joint=0., wheel_right_joint=0.)
        vv, uu = np.mgrid[0:H:2, 0:W:2]; d = D[::2, ::2]
        ok = (d > .15) & (d < 1.5)
        pc = np.stack([(uu - K[2]) * d / K[0], (vv - K[5]) * d / K[4], d], -1)[ok]
        T = {m: trees[m].transform('camera_link', pos, root='base_footprint') @ TCO for m in trees}
        P = {m: pc @ T[m][:3, :3].T + T[m][:3, 3] for m in T}
        r = np.hypot(P['old'][:, 0], P['old'][:, 1])
        sel = (r > .25) & (P['old'][:, 2] < .12) & (P['new'][:, 2] < .12)
        if sel.sum() < 500:
            rows.append(dict(name=meta['name'], tag=meta.get('tag'), skipped=f'바닥 후보 {int(sel.sum())}점'))
            continue
        row = dict(name=meta['name'], tag=meta.get('tag'), q=[round(x, 4) for x in q], n_pts=int(sel.sum()),
                   cam_z={m: round(float(T[m][2, 3]), 4) for m in T}, cam_pitch_deg={m: round(math.degrees(math.asin(-T[m][2, 2])), 2) for m in T})
        for m in T:
            n, c, frac = fit_plane(P[m][sel])
            row[m] = dict(floor_z_at_centroid_mm=round(float(c[2]) * 1000, 1), centroid_xy=[round(float(c[0]), 3), round(float(c[1]), 3)],
                          tilt_deg=round(math.degrees(math.acos(min(1., n[2]))), 2),
                          pitch_comp_deg=round(math.degrees(math.atan2(n[0], n[2])), 2), roll_comp_deg=round(math.degrees(math.atan2(n[1], n[2])), 2),
                          inlier=round(frac, 2))
        rows.append(row)
        print(row['name'], row['tag'], 'n', row['n_pts'], {m: (row[m]['floor_z_at_centroid_mm'], row[m]['pitch_comp_deg'], row[m]['roll_comp_deg']) for m in T}, flush=True)
    used = [r for r in rows if 'old' in r]
    summ = {}
    for m in ('old', 'new'):
        z = np.array([r[m]['floor_z_at_centroid_mm'] for r in used]); p = np.array([r[m]['pitch_comp_deg'] for r in used])
        ro = np.array([r[m]['roll_comp_deg'] for r in used])
        summ[m] = dict(floor_z_mm_mean=round(float(z.mean()), 1), floor_z_mm_absmean=round(float(np.abs(z).mean()), 1),
                       pitch_deg_mean=round(float(p.mean()), 2), pitch_deg_absmean=round(float(np.abs(p).mean()), 2),
                       roll_deg_mean=round(float(ro.mean()), 2))
    res = dict(schema='d435_mount_floor_check_v1', execution_allowed=False, zip_sha256=R.F.sha(R.ZIP), new_base_sha256=R.F.sha(new_base),
               old_base_sha256=R.F.sha(R.OLD_BASE), source_sha256=R.F.sha(__file__), offsets=OFF, n_photos=len(used), summary=summ, rows=rows,
               limitations=['floor shows camera height/pitch/roll only, not x/y/yaw', 'joint offset/sag and depth scale errors are mixed in',
                            '12-08 photos: few distinct arm poses (search pose and grasp poses)'])
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('summary', json.dumps(summ, ensure_ascii=False)); print('result', out / 'result.json', R.F.sha(out / 'result.json'))


if __name__ == '__main__':
    main()
