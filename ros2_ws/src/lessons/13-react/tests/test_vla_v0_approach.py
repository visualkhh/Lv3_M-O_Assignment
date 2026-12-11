#!/usr/bin/env python3
"""Fake tests for vla_v0_approach pure parts + geometry checks on real frames (read only, no GPU)."""
import json, math, re, sys, tempfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
import vla_v0_approach as V

FAILS = []
def ok(c, m):
    print(('PASS ' if c else 'FAIL ') + m)
    if not c: FAILS.append(m)

def main():
    # teacher constants match search_spin d4de2aa8 source lines
    src = V.TEACHER_SRC.read_text().splitlines()
    ok("default=0.06" in src[233] and "'--vx'" in src[233], 'search_spin 234 --vx .06')
    ok("default=0.42" in src[261], 'search_spin 262 premeasure .42')
    ok("default=0.30" in src[240] or "default=0.3" in src[240], 'search_spin 241 grasp_x .30')
    law = 'send(min(a.vx, 0.6 * remain + 0.015), max(-0.12, min(0.12, 1.5 * math.atan2(p1[1], p1[0]))))'
    ok(law in src[995] and law in src[1034], 'search_spin 996/1035 approach law')
    ok('remain <= 0.005' in src[987] and 'remain <= 0.005' in src[1026], 'search_spin 988/1027 stop')
    ok('p1[0] > a.premeasure_x + 0.03' in V.TEACHER_SRC.read_text(), 'premeasure only when x > .45 (band noted)')
    # teacher values
    vx, wz, st, sx, raw = V.teacher(.60, 0.)
    ok(abs(vx - .06) < 1e-12 and wz == 0 and sx == .42 and not st, 'teacher far: vx .06 stop .42')
    vx, wz, st, sx, raw = V.teacher(.43, .02)
    ok(abs(vx - (.6 * .01 + .015)) < 1e-12 and abs(wz - 1.5 * math.atan2(.02, .43)) < 1e-12, 'teacher near .42: slow')
    vx, wz, st, sx, raw = V.teacher(.425, .1)
    ok(sx == .30 and abs(vx - min(.06, .6 * .125 + .015)) < 1e-12 and wz == .12, 'x=.425 -> grasp stage, wz clipped .12')
    ok(V.teacher(.3049, 0)[2] and V.teacher(.3049, 0)[:2] == (0., 0.) and not V.teacher(.3051, 0)[2], 'stopped at .305 (remain <= .005)')
    ok(V.teacher(.40, -1.)[1] == -.12, 'wz clip negative')
    ok(V.is_done(.3049) and not V.is_done(.3051) and all(V.is_done(x) == V.teacher(x, 0)[2] for x in np.linspace(.29, .32, 301)), 'is_done == teacher grasp stop')
    v2, w2 = V.teacher2(.6, .2); ok(v2 == 0 and abs(w2 - min(.2, math.atan2(.2, .6))) < 1e-12, 'teacher2 rotate when |b|>.10')
    v2, w2 = V.teacher2(.6, .01); ok(abs(v2 - min(.08, max(.01, .5 * (.6 - .092 - .069 - .10)))) < 1e-12, 'teacher2 forward')
    # grip
    ok(abs(V.grip_from_mm(62.5) - .0123) < 5e-5 and abs(V.grip_from_mm(47.) - .00464) < 5e-5, 'grip labels (A table)')
    ok(abs(V.mm_from_grip(V.grip_from_mm(55.)) - 55.) < 1e-9, 'mm<->grip roundtrip')
    ok(V.item_width_mm('chocoemong190_choco', 'lying_narrow') == 37 and V.item_width_mm('coke250', 'lying') == 52.5, 'widths')
    # homography: pure rotation is exact for any depth
    rng = np.random.default_rng(1)
    K = np.array([[454.39, 0, 323.27], [0, 454.26, 183.85], [0, 0, 1.]])
    a = math.radians(50)   # camera pitched down 50 deg, looking along world +x
    R_cw = np.array([[0, -math.sin(a), math.cos(a)], [-1, 0, 0], [0, -math.cos(a), -math.sin(a)]])
    ok(abs(np.linalg.det(R_cw) - 1) < 1e-9, 'test camera rotation valid')
    C = np.array([.1, .2, .35])
    worst = 0
    for d in (-.26, .13, .26):
        H = V.homography(K, R_cw, d)
        c, s = math.cos(d), math.sin(d)
        R2 = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]]) @ R_cw
        for _ in range(20):
            X = C + R_cw @ np.r_[rng.uniform(-.3, .3, 2), rng.uniform(.3, 2.)]
            p0 = K @ R_cw.T @ (X - C); p1 = K @ R2.T @ (X - C)
            if p1[2] <= 0: continue
            worst = max(worst, np.linalg.norm(V.apply_h(H, p0[:2] / p0[2]) - p1[:2] / p1[2]))
    ok(worst < 1e-6, f'homography exact for rotated camera (max err {worst:.2e} px)')
    H = V.homography(K, R_cw, math.radians(10))
    ok(V.apply_h(H, (323.27, 183.85))[0] > 323.27, 'camera turned left (+dpsi) -> scene moves right')
    vis, t = V.target_visible(np.eye(3), (320, 180)); ok(vis, 'centre visible')
    vis, t = V.target_visible(np.eye(3), (110, 180)); ok(not vis, 'inside grey band margin -> invalid')
    vis, t = V.target_visible(np.eye(3), (320, 30)); ok(not vis, 'top margin -> invalid')
    from PIL import Image
    im = Image.new('RGB', (640, 360), (200, 10, 10))
    w = V.warp(im, V.homography(K, R_cw, math.radians(15)))
    arr = np.asarray(w)
    ok(w.size == (640, 360) and (arr == np.array(V.GREY)).all(-1).any(), 'warp keeps size, fills outside with band grey')
    # virtual robot on real frames: camera fixed in virtual link1 (.135, .032)
    R = V.index_rows()
    errs = []
    for r in R[::97]:
        rl = '/'.join(r['rgb'].split('/')[:2])
        f = V._frames(rl)[r['i']]
        T = np.array(f['cam_to_odom'])
        l1, az = V.virtual_link1(f['odom'], f['joints'][0])
        c = V.in_link1(T[:2, 3], l1, az)
        l1d, azd = V.rotate_about(l1, az, T[:2, 3], math.radians(15))
        cd = V.in_link1(T[:2, 3], l1d, azd)
        errs.append((max(abs(c[0] - .135), abs(c[1] - .032)), float(np.abs(cd - c).max())))
    ok(max(e[0] for e in errs) < .006, f'camera near (.135,.032) in virtual link1 (max dev {max(e[0] for e in errs):.4f}, n {len(errs)})')
    ok(max(e[1] for e in errs) < 1e-9, 'camera position in link1 unchanged by dpsi rotation about camera')
    # warped target_uv equals projection of target_odom with the rotated camera (real frame)
    r = R[500]; rl = '/'.join(r['rgb'].split('/')[:2]); f = V._frames(rl)[r['i']]
    T = np.array(f['cam_to_odom']); K3 = V._K360(rl); S = json.loads((V.SRC480 / rl / 'summary.json').read_text())
    tg = np.array(f.get('target_odom') or S['target_odom'], float)
    tg3 = np.r_[tg[:2], tg[2] if len(tg) > 2 else 0.]
    d = math.radians(15); c, s = math.cos(d), math.sin(d)
    R2 = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]]) @ T[:3, :3]
    p0 = K3 @ T[:3, :3].T @ (tg3 - T[:3, 3]); p1 = K3 @ R2.T @ (tg3 - T[:3, 3])
    e = np.linalg.norm(V.apply_h(V.homography(K3, T[:3, :3], d), p0[:2] / p0[2]) - p1[:2] / p1[2])
    ok(e < 1e-3, f'real frame: H moves the projected target exactly ({e:.1e} px)')
    # split
    hold = V.holdout_laps(R)
    ok(len(hold) == 5 and len({h.split('_20261207')[0].rsplit('_', 2)[0] for h in hold}) >= 1, 'holdout = 5 laps')
    ok(all(V.role(r, hold) == 'holdout' for r in R if r['lap'] in hold), 'holdout lap rows all holdout (gap too)')
    ok(not any(r['lap'] in hold and V.role(r, hold) in ('train', 'val') for r in R), 'no holdout lap in train/val')
    tr_laps = {r['lap'] for r in R if V.role(r, hold) in ('train', 'val')}
    ok(not (tr_laps & set(hold)), 'train/val laps disjoint from holdout laps')
    # team export / shadow
    preds = [dict(vx=.05, wz=-.1, grip=.0123, done=False)] * 23
    ch = V.team_chunks(preds)
    ok(len(ch) == 3 and len(ch[0]) == 10 and len(ch[2]) == 3 and ch[0][0]['joints5'][:4] == list(V.FRONT_POSE), 'team chunks of 10')
    ok(set(ch[0][0]) == {'twist', 'joints5', 'is_done'} and set(ch[0][0]['twist']) == {'vx', 'wz'}, 'team frame keys')
    with tempfile.TemporaryDirectory() as td:
        sr = V.ShadowRecorder(Path(td) / 's.jsonl'); sr.record(1., preds[0], dict(vx=.06, wz=0.))
        line = json.loads((Path(td) / 's.jsonl').read_text())
        ok(line['published'] is False and V.ShadowRecorder.publishes is False, 'shadow never publishes')
    src_all = Path(V.__file__).read_text()
    ok('/cmd_vel' not in re.sub(r'#.*|""".*?"""', '', src_all, flags=re.S) and 'create_publisher' not in src_all, 'no publisher in code')
    # metrics
    Yt = np.array([[.06, .12, .0123, 0.], [.05, -.05, .0109, 0.]]); Pr = np.array([[.06, .10, .0123, 0.], [.04, .02, .0109, 0.]])
    m = V.metrics(Yt, Pr, Pr)
    ok(m['wz_sign'] == .5 and m['over_limit_after_clip'] == 0 and m['done_eval'].startswith('not evaluable'), 'metrics')
    Praw = np.array([[.08, .2, 0, 0], [.01, 0, 0, 0.]]); ok(V.metrics(Yt, V.clip_out(Praw), Praw)['clip_before_rate'] == .5, 'clip-before rate')
    ok(V.clip_out(Praw)[0, 0] == .06 and V.clip_out(Praw)[0, 1] == .12, 'clip to .06/.12')
    print('FAILS', len(FAILS))
    return len(FAILS)

if __name__ == '__main__':
    sys.exit(main())
