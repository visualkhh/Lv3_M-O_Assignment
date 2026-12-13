"""J1-CARRY-01 가짜 시험(로봇·ROS 0): ① --lying-j1+--bin 거부 줄 없음 ② J1일 때만 j1_zero ③ with_j1(q,0)이 같은 반경 j1 0 IK와 같음(j2~j4 그대로)
④ 들기 뒤·Gd 전에 j1 0 돌림, 빈손(9)·--bin 없음 경로는 그대로."""
import math, sys, pathlib
P = pathlib.Path('/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi')
sys.path.insert(0, str(P)); sys.path.insert(0, str(P.parent.parent))
import arm_ik, lying_j1 as LJ
src = open(sys.argv[1] if len(sys.argv) > 1 else pathlib.Path(__file__).with_name('search_spin.py')).read()
F = []
def check(n, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + n, info if not ok else ''); F.append(n) if not ok else None
check('C1 --bin 거부 없음', "ap.error('--lying-j1 은 --bin과 같이 못 씀" not in src)
check('C2 J1일 때만 j1_zero', 'lower=lower_two_step, j1_zero=J1 is not None)' in src and src.count('j1_zero=') == 2)
i_lift, i_j1, i_gd = src.index("'5/들기'"), src.index("'5j/든 채 j1 0으로"), src.index('Gd = dict(gx=gx, gz=gz, phi=phi')
i_empty = src.index("print('빈손 → 수거함 가지 않음, 팔 복귀')")
check('C3 순서: 들기 → 빈손 분기 → j1 0 → Gd', i_lift < i_empty < i_j1 < i_gd)
n_ok = 0
for gx, gy, gz, phi in ((0.27, 0.07, -0.06, 1.0), (0.29, -0.06, -0.05, 0.9), (0.30, 0.08, -0.04, 1.1)):
    for dz in (0.0, 0.06, 0.08):
        q = arm_ik.ik_phi(gx, gy, gz + dz, phi)
        if q is None:
            continue
        w = LJ.with_j1(q, 0.0)
        pw, phw = arm_ik.fk(w)
        pq, phq = arm_ik.fk(q)
        n_ok += 1
        # j1만 돌림 → 높이·φ 같고 j1 축에서의 거리 같음. gx는 link1 앞 hypot(gx, gy)로 둠 — 그 차(link1 원점 ≠ j1 축)는 수 mm 안이어야 함
        d_xy = math.dist((pw[0], pw[1]), (math.hypot(gx, gy), 0.0))
        check(f'C4 j1 0 돌림: 높이·φ 같음, 앞 hypot와 {d_xy * 1000:.1f} mm (r {math.hypot(gx, gy):.3f}, z {gz + dz:+.2f})',
              abs(pw[2] - pq[2]) < 1e-6 and abs(phw - phq) < 1e-6 and d_xy < 0.005 and list(w[1:]) == [float(v) for v in q[1:]], (pw, pq, d_xy))
check('C4 IK 사례 있음', n_ok >= 2, n_ok)
i_g = src.index("if abs(math.degrees(j1_was)) > LJ.J1_MAX_DEG + 1.0:")
blk = src[i_g:src.index("jl0, jg0, jp0 = LJ.with_j1(")]
check('C5 |j1| > 25°+1이면 돌기 전 hold로 끝(arm_to 없음, return)', i_g < i_j1 and 'return LP.SKIP_CODE' in blk and 'arm_to(' not in blk and "pick_stop='j1_carry_range'" in blk)
check('C5 lying_j1 계약도 25° 밖 거부', LJ.contract(0.29 * math.cos(math.radians(30)), 0.29 * math.sin(math.radians(30)))[0] is False
      and LJ.contract(0.29 * math.cos(math.radians(20)), 0.29 * math.sin(math.radians(20)))[0] is True)
print('ALL PASS' if not F else f'FAILS {len(F)}')
