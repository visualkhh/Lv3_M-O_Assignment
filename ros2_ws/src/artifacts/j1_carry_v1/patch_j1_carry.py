"""J1-CARRY-01(12-13 10회차, 사용자 "잡고 다시 J1을 기존 자세로 돌리면 되는거잖아. 잡는거만 해결하고 수거함갈땐 다시 복귀시키면되잖아"):
--lying-j1을 --bin과 함께 허용. J1으로 잡은 뒤 들기 자세(+.08)에서 든 채 j1만 0으로 돌리고, 운반·되돌리기는 j1 0 자세(같은 반경 r)로.
입력 search_spin(6946ba53) → 출력 search_spin. mission_run: 누운 물품 명령에 --lying-j1."""
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old[:80], s.count(old))
    s = s.replace(old, new)

rep("""    if a.lying_j1 and a.bin:
        ap.error('--lying-j1 은 --bin과 같이 못 씀(Lv3 J1-DIAG-01: j1 ≠ 0으로 잡은 채 운반 시작은 계산 안 함)')
""", """    # J1-CARRY-01(12-13 사용자): --lying-j1 + --bin 허용 — J1으로 잡으면 들기 자세에서 든 채 j1 0으로 돌린 뒤 운반(j1 ≠ 0 운반 시작 없음)
""")
rep("""                          lower=lower_two_step)
""", """                          lower=lower_two_step, j1_zero=J1 is not None)
""")
rep("""    def grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, grip_w, G_extra=None, lower=None):
""", """    def grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, grip_w, G_extra=None, lower=None, j1_zero=False):
""")
rep("""                Gd = dict(gx=gx, gz=gz, phi=phi, jg=jg, jp=jp, jl=jl, **(G_extra or {}))   # O4: 누운 물품은 inside·grip_w 등
""", """                if j1_zero and abs(float(jl[0])) > 1e-3:
                    # J1-CARRY-01(12-13 사용자): J1으로 잡았으면 들기 자세(+.08)에서 든 채 j1만 0으로 → 그 뒤는 j1 0으로 잡은 것과 같은 자세(반경 r 같음).
                    # 근거(Lv3 조건 1 정정): j1만 돌리므로 높이(들기 +.08)·φ·반경 그대로 → 도는 동안 자세는 j1-DIAG C2(c2.json ef22bb58)가 x .29~.305·
                    # j1 −25~+25°(5° 간격)에서 든 물품 포함 FCL로 통과시킨 p4 들기 끝 자세들의 연속. j1 0이 차체에서 가장 멀고, 가장 가까운 건 시작(|j1| 최대).
                    j1_was = float(jl[0])
                    if abs(math.degrees(j1_was)) > LJ.J1_MAX_DEG + 1.0:
                        # Lv3 J1-CARRY-01 조건 2: 근거(C2 p4 FCL)는 |j1| ≤ 25°·x .29~.305 안만 — 밖이면 돌지 않고 든 채 그 자리 hold로 끝(fail-closed)
                        why_ = f'J1 든 채 j1 {math.degrees(j1_was):+.1f}° > {LJ.J1_MAX_DEG:.0f}°+1 — 돌림 근거(C2) 밖 → 돌지 않고 든 채 hold로 끝'
                        print(f'[J1] {why_}. 팔을 받칠 준비를 하세요.', flush=True)
                        RUNLOG.append(dict(pick_stop='j1_carry_range', why=why_, j1_deg=round(math.degrees(j1_was), 2)))
                        save_photo('j1carryrange', 'item', dict(j1_deg=round(math.degrees(j1_was), 2)))
                        return LP.SKIP_CODE
                    jl0, jg0, jp0 = LJ.with_j1(jl, 0.0), LJ.with_j1(jg, 0.0), LJ.with_j1(jp, 0.0)
                    print(f'[J1] 든 채 j1 {math.degrees(j1_was):+.1f}° → 0°(들기 높이 그대로, 운반 전) — J1-CARRY-01', flush=True)
                    arm_to(jl0, 3.0, '5j/든 채 j1 0으로(J1-CARRY-01)', tol=0.2)
                    cur_, _ = logical_now()
                    RUNLOG.append(dict(j1_carry=dict(j1_deg=round(math.degrees(j1_was), 2), r=round(math.hypot(gx, gy), 4),
                                                     q_after=[round(float(v), 4) for v in cur_])))
                    save_photo('j1carry', 'item', dict(j1_deg=round(math.degrees(j1_was), 2)))
                    gx, gy = math.hypot(gx, gy), 0.0
                    jl, jg, jp = jl0, jg0, jp0
                Gd = dict(gx=gx, gz=gz, phi=phi, jg=jg, jp=jp, jl=jl, **(G_extra or {}))   # O4: 누운 물품은 inside·grip_w 등
""")
open(dst, 'w').write(s)
print('ok')
