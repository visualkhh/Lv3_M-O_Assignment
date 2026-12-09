#!/usr/bin/env python3
"""Pi 카메라 바닥 시야·앞 사각 계산(새 URDF 전 준비 도구, 기구 가림은 계산하지 않음).
입력: camera_info YAML(K·D), 카메라 높이 h(바닥→광학 중심, m), 숙인 각 pitch(도, 아래가 +), 옆 기울기 roll(도, 기본 0).
출력(거리는 카메라 바로 아래 바닥점 기준 앞쪽 +x):
  near_floor  : 영상 맨 아래 줄 가운데 광선이 바닥에 닿는 거리 = 이보다 가까운 바닥은 안 보임(앞 사각)
  near_h(z)   : 높이 z 물체 윗면이 보이기 시작하는 거리(맨 아래 광선이 z 평면에 닿는 곳)
  width_at(x) : 거리 x에서 보이는 바닥 폭(좌우 끝 광선)
  far         : 맨 위 줄 가운데 광선이 바닥에 닿는 거리(수평선 위면 inf)
범퍼까지 거리(카메라→범퍼 앞 x)는 새 URDF로 빼면 범퍼 앞 사각 = near_floor − bumper_dx.
사용: python3 picam_floor_view.py <yaml> --h .16 --pitch 15 [--z .037 .05 .132] [--x .2 .3 .5]
      python3 picam_floor_view.py <yaml> --sweep      (높이·숙임 표)
      python3 picam_floor_view.py --selftest
"""
import argparse, math, sys
import numpy as np, cv2, yaml

def load(p):
    y = yaml.safe_load(open(p)); K = np.array(y['camera_matrix']['data'], float).reshape(3, 3)
    return K, np.array(y['distortion_coefficients']['data'], float), y['image_width'], y['image_height']

def rays(K, D, px):
    n = cv2.undistortPoints(np.array(px, np.float32).reshape(-1, 1, 2), K, D).reshape(-1, 2)
    return np.c_[n, np.ones(len(n))]                      # 광학 좌표: x 오른쪽, y 아래, z 앞

def to_base(v, pitch, roll=0.0):
    # 광학(x右,y下,z前) → 차체(X前,Y左,Z上), 그 뒤 아래로 pitch, 옆으로 roll
    b = np.c_[v[:, 2], -v[:, 0], -v[:, 1]]
    p, r = math.radians(pitch), math.radians(roll)
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])   # +pitch: 앞이 아래로
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    return b @ (Rx @ Ry).T

def hit(d, h, z=0.0):
    """높이 h에서 방향 d로 쏜 광선이 z 평면에 닿는 (x,y). 위로 가면 inf."""
    if d[2] >= -1e-9: return (math.inf, math.inf)
    t = (z - h) / d[2]; return (t * d[0], t * d[1])

def analyze(K, D, W, H, h, pitch, roll=0.0, zs=(.037, .05, .132), xs=(.2, .3, .5)):
    bottom = to_base(rays(K, D, [(W / 2 - .5, H - .5)]), pitch, roll)[0]
    top = to_base(rays(K, D, [(W / 2 - .5, -.5)]), pitch, roll)[0]
    out = dict(h=h, pitch=pitch, roll=roll, near_floor=hit(bottom, h)[0], far=hit(top, h)[0],
               near_h={z: (hit(bottom, h, z)[0] if z < h else None) for z in zs})
    # 거리 x에서의 바닥 폭: 바닥 위 x 줄을 영상에 투영해 보이는 y 범위
    wid = {}
    rv, _ = cv2.Rodrigues(np.eye(3))
    for x in xs:
        ys = np.linspace(-1.5, 1.5, 3001); P = np.c_[np.full_like(ys, x), ys, np.full_like(ys, -h)]
        p, r = math.radians(pitch), math.radians(roll)
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        Bc = P @ (Rx @ Ry)                                   # 차체 → 카메라(차체 축)
        opt = np.c_[-Bc[:, 1], -Bc[:, 2], Bc[:, 0]]
        ok = opt[:, 2] > 1e-6; uv = np.full((len(ys), 2), -1e9)
        if ok.any():
            pr, _ = cv2.projectPoints(opt[ok].reshape(-1, 1, 3), rv, np.zeros(3), K, D); uv[ok] = pr.reshape(-1, 2)
        vis = ok & (uv[:, 0] >= -.5) & (uv[:, 0] <= W - .5) & (uv[:, 1] >= -.5) & (uv[:, 1] <= H - .5)
        # 왜곡 다항식은 시야 밖에서 되접혀 가짜로 화면 안에 들어올 수 있음 → 가운데에서 이어진 구간만
        c = len(ys) // 2
        if not vis[c]: wid[x] = 0.0; continue
        l = c
        while l > 0 and vis[l - 1]: l -= 1
        rr = c
        while rr < len(ys) - 1 and vis[rr + 1]: rr += 1
        wid[x] = ys[rr] - ys[l]
    out['width_at'] = wid
    return out

def show(o):
    f = lambda v: 'inf' if v is None or math.isinf(v) else f'{v:.3f}'
    print(f"h {o['h']:.3f} m, pitch {o['pitch']:.1f}°: 앞 바닥 사각 {f(o['near_floor'])} m, 먼 끝 {f(o['far'])} m; "
          + ', '.join(f"높이 {z*100:.1f} cm 윗면 {f(v)}" for z, v in o['near_h'].items())
          + '; 바닥 폭 ' + ', '.join(f"{x:.2f} m→{w:.3f}" for x, w in o['width_at'].items()))

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('yaml', nargs='?')
    ap.add_argument('--h', type=float); ap.add_argument('--pitch', type=float, default=0); ap.add_argument('--roll', type=float, default=0)
    ap.add_argument('--z', type=float, nargs='*', default=[.037, .05, .132]); ap.add_argument('--x', type=float, nargs='*', default=[.2, .3, .5])
    ap.add_argument('--sweep', action='store_true'); ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        W, H, fx = 400, 300, 300.0; K = np.array([[fx, 0, 199.5], [0, fx, 149.5], [0, 0, 1]]); D = np.zeros(5)
        o = analyze(K, D, W, H, .2, 0)
        half = math.atan(150 / fx); exp = .2 / math.tan(half)            # 수평 카메라: 아래 반화각
        o2 = analyze(K, D, W, H, .2, 30); exp2 = .2 / math.tan(half + math.radians(30))
        exp_w = 2 * .5 * 200 / fx                                         # 수평: 거리 .5에서 폭 = 2·x·(W/2)/fx
        ok = abs(o['near_floor'] - exp) < 1e-3 and abs(o2['near_floor'] - exp2) < 1e-3 and abs(o['width_at'][.5] - exp_w) < 3e-3 and math.isinf(o['far'])
        print(f"near {o['near_floor']:.4f}/{exp:.4f}, pitch30 {o2['near_floor']:.4f}/{exp2:.4f}, 폭 {o['width_at'][.5]:.4f}/{exp_w:.4f}", '통과' if ok else '실패')
        sys.exit(0 if ok else 1)
    K, D, W, H = load(a.yaml)
    if a.sweep:
        print('※ 예시 표: 실제 카메라 높이·숙임은 새 URDF 또는 실측으로 정한다')
        for h in (.10, .14, .18, .22):
            for p in (0, 10, 20, 30): show(analyze(K, D, W, H, h, p, 0, a.z, a.x))
        return
    if a.h is None: sys.exit('--h 필요')
    show(analyze(K, D, W, H, a.h, a.pitch, a.roll, a.z, a.x))

if __name__ == '__main__':
    main()
