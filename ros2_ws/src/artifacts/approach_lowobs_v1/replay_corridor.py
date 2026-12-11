#!/usr/bin/env python3
"""APPROACH-LOWOBS 재생: 기록된 접근 장면(깊이 640×360·odom·관절)으로 본 바닥 지도(nav_seen.SeenFloor)를 search_spin처럼 쌓고,
'다시 재기 전 접근' 장마다 남은 접근 길(차체 폭 + 여유 띠, 물품 원 제외) 안 장애물·미관측 칸을 센다.
카메라 자세 = odom SE2 × URDF(Pi 실행본 r6.urdf, 관절 원값−영점) × search_spin.cam_fix(4.35°).
--box x,y,w,d,h: 그 odom 상자(바닥부터 높이 h)를 깊이에 그려 넣음(가짜 낮은 장애물, 검출 확인용)."""
import sys, os, json, math, argparse
import numpy as np, cv2
R = os.path.expanduser('~/waffle-mpx-lyrical')
sys.path.insert(0, R + '/lessons/13-react'); sys.path.insert(0, R + '/lessons/13-react/demo_nav_pick_test_20261207/pi')
from nominal_urdf_fk import Tree   # noqa: E402
import nav_seen as NS   # noqa: E402
URDF = R + '/artifacts/pi_runtime_snapshot_20261210/p3_capture_runtime_v13l/r6.urdf'
OFFS = [0.7563, 0.0245, 0.6243, 0.0276]   # AGENTS: front .7563, offsets [.0245,.6243,.0276] (raw − 이것 = URDF)
PITCH = 4.35
TREE = Tree(URDF)
HALF_W = 0.155        # 차체 반폭(FOOT y)
FRONT = 0.077         # 차체 앞 끝(FOOT x1)


def cam_fix(T, deg=PITCH):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.asarray(T, float) @ np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.]])


def T_odom_cam(row):
    j = row['joints']
    q = [j['joint1'] - OFFS[0], j['joint2'] - OFFS[1], j['joint3'] - OFFS[2], j['joint4'] - OFFS[3]]
    pos = dict(joint1=q[0], joint2=q[1], joint3=q[2], joint4=q[3], gripper_left_joint=j.get('gripper_left_joint', 0.0),
               gripper_right_joint=j.get('gripper_right_joint', 0.0))
    Tb = np.asarray(TREE.transform('camera_color_optical_frame', pos, root='base_footprint'), float)
    x, y, th = row['odom']
    To = np.array([[math.cos(th), -math.sin(th), 0, x], [math.sin(th), math.cos(th), 0, y], [0, 0, 1, 0], [0, 0, 0, 1]])
    return cam_fix(To @ Tb)


def link1_x():
    T = np.asarray(TREE.transform('link1', dict(joint1=0, joint2=0, joint3=0, joint4=0), root='base_footprint'), float)
    return float(T[0, 3])


def draw_box(dep, K, T, box):
    """깊이에 odom 상자 [x0,x1]×[y0,y1]×[0,h]를 그림(가까운 면이 이김)."""
    x0, x1, y0, y1, h = box
    H, W = dep.shape
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    vv, uu = np.mgrid[0:H, 0:W].astype(float)
    d_cam = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu)], -1)
    Rm, o = T[:3, :3], T[:3, 3]
    d = d_cam @ Rm.T                      # odom 방향(광학 z=1 단위)
    lo = np.array([x0, y0, 0.0]); hi = np.array([x1, y1, h])
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (lo - o) / d; t2 = (hi - o) / d
    tmin = np.nanmax(np.minimum(t1, t2), -1); tmax = np.nanmin(np.maximum(t1, t2), -1)
    hit = (tmax >= tmin) & (tmax > 0)
    z = np.where(tmin > 0, tmin, tmax)    # 광학 z = t(방향 z성분 1)
    out = dep.copy()
    zm = (z * 1000).astype(np.float64)
    fm = cv2.resize(NS.finger_mask(dep, 4).astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST) > 0   # 그리퍼 손가락·띠 화소는 가림(상자가 손가락을 뚫고 보이지 않게)
    sel = hit & ~fm & ((out == 0) | (zm < out))
    out[sel] = np.clip(zm[sel], 1, 65535).astype(np.uint16)
    return out, int(sel.sum())


def corridor(seen, x, y, tgt, stop_x, l1x, margin, item_r):
    """남은 접근 길: 물품 쪽 방향으로 차체 앞 끝이 지금→멈출 자리까지 쓸고 가는 띠. → (장애물 칸, 미관측 칸, 전체 칸, 장애물 칸 odom 목록)"""
    hd = math.atan2(tgt[1] - y, tgt[0] - x)
    D = max(0.0, math.dist((x, y), tgt) - (stop_x + l1x))   # 이만큼 더 감(link1 앞 stop_x까지)
    c, s = math.cos(hd), math.sin(hd)
    cell = seen.cell
    n_o = n_u = n = 0; obs = []
    S0, S1 = FRONT, FRONT + D
    for sx in np.arange(S0, S1 + 1e-9, cell / 2):
        for ly in np.arange(-(HALF_W + margin), HALF_W + margin + 1e-9, cell / 2):
            p = (x + c * sx - s * ly, y + s * sx + c * ly)
            if math.dist(p, tgt) < item_r:
                continue
            k = next(iter(seen._cells(seen._to_map([p]))))
            n += 1
            if k in seen.O and seen.CNT.get(k, 0) >= seen.MINF:
                n_o += 1; obs.append([round(p[0], 3), round(p[1], 3)])
            elif not (k in seen.F or k in seen.R):
                n_u += 1
    return n_o, n_u, n, D, obs


def run(ep, stop_x=0.42, margin=0.03, item_r=0.07, box=None, until='drive', crop=0, min_frames=1):
    rows = [json.loads(l) for l in open(os.path.join(ep, 'frames.jsonl'))]
    cam = json.load(open(os.path.join(ep, 'episode.json')))['camera']
    K = cam['K']
    seen = NS.SeenFloor(); l1x = link1_x(); CNT = {}
    seen.CNT = CNT; seen.MINF = min_frames
    res = []; nbox = 0
    for r in rows:
        st = r.get('stage') or ''
        if until == 'drive' and not (st in ('search', 'found', 'bin_search') or st.startswith('drive:') or st.startswith('arm:수거함') or st.startswith('arm:정면')):
            break
        p = os.path.join(ep, 'frames', f"{r['i']:06d}_depth.png")
        x, y, th = r['odom']
        seen.mark_rect(x, y, th)
        if os.path.exists(p):
            dep = cv2.imread(p, cv2.IMREAD_UNCHANGED)
            T = T_odom_cam(r)
            if box is not None:
                dep, nb = draw_box(dep, K, T, box); nbox += nb
            if crop:
                c = int(round(crop * dep.shape[1] / 640)); dep = dep.copy(); dep[:, :c] = 0; dep[:, -c:] = 0
            O0 = set(seen.O)
            seen.add_depth(dep, K, T.tolist())
            P = NS.depth_to_odom(dep, K, T.tolist(), 4, drop=NS.finger_mask(dep, 4)); h = NS.floor_heights(P)
            if h is not None:
                o_ = (h >= NS.OBST_H[0]) & (h <= NS.OBST_H[1])
                for k in seen._cells(seen._to_map(P[o_][:, :2])):
                    CNT[k] = CNT.get(k, 0) + 1
            for k in list(seen.O):
                if CNT.get(k, 0) < min_frames:
                    pass
        if st.startswith('drive:') and r.get('target_odom'):
            no, nu, n, D, obs = corridor(seen, x, y, r['target_odom'], stop_x, l1x, margin, item_r)
            res.append(dict(i=r['i'], D=round(D, 3), obs=no, unseen=nu, n=n, obs_xy=obs[:6]))
    return res, seen, nbox


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('eps', nargs='+')
    ap.add_argument('--box', default=None, help='x0,x1,y0,y1,h (odom m) 또는 rel:s,l,w,d,h(첫 접근 장 기준 앞 s·옆 l)')
    ap.add_argument('--margin', type=float, default=0.03)
    ap.add_argument('--item-r', type=float, default=0.07)
    ap.add_argument('--crop', type=int, default=0, help='깊이 좌우 가장자리 버림(640 기준 px)')
    ap.add_argument('--min-frames', type=int, default=1, help='장애물 칸이 이만큼 장에서 장애물로 보여야 셈')
    a = ap.parse_args()
    for ep in a.eps:
        box = None
        if a.box and not a.box.startswith('rel:'):
            box = [float(v) for v in a.box.split(',')]
        elif a.box:
            s_, l_, w_, d_, h_ = [float(v) for v in a.box[4:].split(',')]
            rows = [json.loads(l) for l in open(os.path.join(ep, 'frames.jsonl'))]
            r0 = next(r for r in rows if (r.get('stage') or '').startswith('drive:') and r.get('target_odom'))
            x, y, _ = r0['odom']; tg = r0['target_odom']; hd = math.atan2(tg[1] - y, tg[0] - x)
            cx_, cy_ = x + math.cos(hd) * s_ - math.sin(hd) * l_, y + math.sin(hd) * s_ + math.cos(hd) * l_
            box = [cx_ - w_ / 2, cx_ + w_ / 2, cy_ - d_ / 2, cy_ + d_ / 2, h_]
        res, seen, nb = run(ep, margin=a.margin, item_r=a.item_r, box=box, crop=a.crop, min_frames=a.min_frames)
        mo = max((r['obs'] for r in res), default=None)
        print(json.dumps(dict(ep=ep, frames=len(res), max_obs=mo, first=res[0] if res else None, last=res[-1] if res else None,
                              box=box and [round(v, 3) for v in box], box_px=nb), ensure_ascii=False))
