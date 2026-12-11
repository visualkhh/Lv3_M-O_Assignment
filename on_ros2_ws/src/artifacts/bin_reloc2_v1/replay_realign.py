"""BIN-RELOC-02 B4 재생: 105913에서 큰 보정을 받았다면 고친 정렬점까지 본 바닥 길(plan_carry)이 있었는지.
본 바닥 지도는 운반 시작 때 저장본(seenmap npz) — 운반 중 LO 보정은 빠짐(근사). 수거함·로봇 자리는 binref/binreloc 기록."""
import json, math, sys
import numpy as np
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi')
import nav_seen as NS
BIN_HALF_DEPTH, ALIGN_LO, STEP = 0.098, 0.30, 0.025
for rid in ('105913',):
    d = f'/home/pa4/waffle-mpx-lyrical/artifacts/mission_run_v2/run_20261211T{rid}'
    r = json.load(open(f'{d}/binref_20261211T{rid}.json')); c = json.load(open(f'{d}/binreloc_20261211T{rid}.json'))
    z = np.load(f'seen/seenmap_20261211T{rid}.npz')
    S = NS.SeenFloor(cell=float(z['cell']))
    S.F = set(map(tuple, z['F'].tolist())); S.O = set(map(tuple, z['O'].tolist())); S.R = set(map(tuple, z['R'].tolist())); S.M = np.array(z['M'])
    P0, Pr, Pc = np.array(r['P']), np.array(c['ref_P']), np.array(c['P'])
    Gc = Pr @ NS.se2_inv(P0)
    center = np.array(NS.apply_pt(Gc, r['B']['center'])); n = np.array(NS.apply_dir(Gc, r['B']['n']))
    A, B = np.array(r['pts'])[:, :2], np.array(c['pts'])[:, :2]
    D = NS.se2_inv(Pr) @ Pc
    T, rms, frac = NS.icp2d(A, B, init=NS.se2_xyth(D))
    G = NS.drift_G(Pr, D, T)
    S.drift(G)
    c2 = np.array(NS.apply_pt(G, center)); n2 = np.array(NS.apply_dir(G, n))
    front = c2 + n2 * BIN_HALF_DEPTH
    here = Pc[:2, 2]; yaw = math.atan2(Pc[1, 0], Pc[0, 0])
    face = math.atan2(-n2[1], -n2[0])
    print(f'{rid}: 보정 뒤 수거함 중심 {c2.round(3)}, 로봇 {here.round(3)} yaw {math.degrees(yaw):.0f}°, 정면 방향 {math.degrees(face):.0f}°')
    for ad in (0.45, 0.425, 0.40, 0.375, 0.35, 0.325, 0.30):
        al = front + n2 * ad
        for sfr in (NS.START_FREE_R,):
            sp, sl, sr = NS.plan_carry(S, tuple(here), tuple(al), goal_heading=face, start_free_r=sfr)
            print(f'  정렬점 앞 끝 바깥 {ad:.3f} m {al.round(3)}: 로봇에서 {np.hypot(*(al - here)):.2f} m, 길 {"있음 " + f"{sl:.2f} m·{len(sp)}점·반경 {sr}" if sp is not None else "없음 — " + str(sl)}')
        if sp is not None:
            break
