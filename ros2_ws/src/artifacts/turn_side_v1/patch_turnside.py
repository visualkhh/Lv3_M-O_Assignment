"""TURN-SIDE-01 패치(12-10 밤, 「VLA 261210 1」): search_spin 운반 중 서서 돌기.
① 180°에 가까운(150° 넘는) 회전은 짧은 쪽 대신 목표(정렬점·돌아갈 자리) 쪽으로 — 사용자 "수거함 보고 왼쪽에서 콜라 찾았으면 우측으로 돌아야지"(run 222419 +178°).
② 회전이 라이다 점으로 막히면(멈춤 기준·주기 그대로) 멈춘 자리에서 0.5 s마다 다시 봄 — 점이 사라지면 이어 돎, 그쪽이 막히고 반대쪽이 비면 반대로,
   둘 다 막히면 운반 막힘과 같은 정지 대기(--bin-wait, 기본 무한, 사용자 12-10 대기 정책). 222419 정지 점은 정지 직후 scan에 없었음(일시적).
사용: python3 patch_turnside.py <search_spin.py>  (제자리 고침, 기준 줄이 정확히 한 번씩 있어야 함)"""
import sys

p = sys.argv[1]
s = open(p, encoding='utf-8').read()


def rep(old, new):
    global s
    assert s.count(old) == 1, (s.count(old), old[:80])
    s = s.replace(old, new)


# 1) 모듈 상수·turn_pick (ALIGN_TRY_STEP 줄 다음)
line = [l for l in s.split('\n') if l.startswith('ALIGN_TRY_STEP = 0.025')]
assert len(line) == 1
rep(line[0] + '\n', line[0] + '\n' + '''TURN_TIE_DEG = 30.0   # 12-10 밤 TURN-SIDE-01(사용자 "수거함 보고 왼쪽에서 콜라 찾았으면 우측으로 돌아야지", run 222419 +178°):
                      # 운반 중 서서 돌 각이 180°에 이만큼 가까우면(150° 넘음) 두 방향 길이가 거의 같음 → 짧은 쪽 대신 목표 쪽으로.
TURN_MIN_CARRY = math.radians(25)   # carry_goto가 서서 도는 방향 차이(기존 25°와 같음, carry_turn이 끝났는지 볼 때)
ROT_RECHECK_S = 0.5   # TURN-SIDE-01: 운반 중 회전이 라이다 점으로 막히면 멈춘 자리에서 이 간격으로 다시 봄(222419 점은 정지 직후 scan에 없었음)


def turn_pick(err_deg, pref_sign, clear):
    """TURN-SIDE-01: 운반 중 서서 돌 각 고르기. err_deg = 짧은 쪽 각(−180~180), pref_sign = 목표 쪽(+1 왼·−1 오른·0 모름),
    clear(deg) = 라이다 회전 궤적 검사 통과 여부. 짧은 쪽 먼저, 단 |err| > 180−TURN_TIE_DEG이고 목표 쪽을 알면 목표 쪽 먼저.
    먼저 고른 쪽이 막히면 반대 방향(360−|err|). → (deg, 이유) 또는 (None, 이유: 두 방향 모두 막힘)."""
    alt = err_deg - math.copysign(360.0, err_deg)
    tie = abs(err_deg) > 180.0 - TURN_TIE_DEG and pref_sign != 0
    order = [alt, err_deg] if tie and math.copysign(1.0, alt) == pref_sign else [err_deg, alt]
    for i, d in enumerate(order):
        if clear(d):
            why = ('짧은 쪽' if d == err_deg else '반대쪽') + (' — 180°에 가까워 목표 쪽' if tie and i == 0 else '') \\
                + ('(먼저 고른 쪽이 라이다 점으로 막힘)' if i else '')
            return d, why
    return None, '두 방향 모두 라이다 회전 궤적 검사에 막힘'
''')

# 2) carry_goto 안 회전
rep('''            if abs(err) > math.radians(25):
                stop(); spin(0.3)
                rotate(math.degrees(err))
                best = (float('inf'), mono()); continue
''', '''            if abs(err) > math.radians(25):
                stop(); spin(0.3)
                carry_turn(wp_of, label, goal)   # TURN-SIDE-01: 방향 고르기·막히면 멈춘 자리에서 다시 봄
                best = (float('inf'), mono()); t0 = mono(); continue
''')

# 3) turn_pref·carry_turn (carry_goto 바로 앞)
rep('    def carry_goto(wp_of, label, tol=0.04, rest_of=0.0, goal=None):\n', '''    def turn_pref(goal):
        """TURN-SIDE-01: 목표(goal[0] = 정렬점·돌아갈 자리, 점 또는 함수) 방위 부호(+1 왼·−1 오른). 목표가 없거나 ±5°·±175° 안이면 0(짧은 쪽)."""
        if goal is None:
            return 0.0
        g = goal[0]() if callable(goal[0]) else goal[0]
        if g is None:
            return 0.0
        x, y, yaw = pose()
        b = math.degrees(math.remainder(math.atan2(g[1] - y, g[0] - x) - yaw, 2 * math.pi))
        return 0.0 if abs(b) < 5.0 or abs(b) > 175.0 else math.copysign(1.0, b)

    def carry_turn(wp_of, label, goal):
        """TURN-SIDE-01(12-10 밤, run 222419): 운반 중 경유점(wp_of) 쪽으로 서서 돌기.
        ① 180°에 가까우면 목표 쪽으로(turn_pick). ② 돌기 전·도는 중 라이다 점으로 막히면(rotate의 Blocked — 멈춤은 그대로 바로)
        멈춘 자리에서 ROT_RECHECK_S마다 지금 자세 기준 두 방향을 다시 봄: 비는 쪽이 있으면 그쪽으로 남은 만큼 돎(다시 막히면 또 멈추고 봄).
        두 방향 모두 계속 막히면 운반 막힘과 같은 정지 대기(--bin-wait, 기본 무한 — 사용자 12-10 대기 정책), 넘으면 처음 막힘 기록 그대로 종료 5.
        멈추는 기준(시작 전 여유 --sweep-margin·도는 중 −.01)·검사 주기(0.3 s)는 바꾸지 않음."""
        ok = lambda d: sweep_gap(d)[0] >= a.sweep_margin   # noqa: E731

        def err_now():
            wp = wp_of() if callable(wp_of) else wp_of
            x, y, yaw = pose()
            return math.degrees(math.remainder(math.atan2(wp[1] - y, wp[0] - x) - yaw, 2 * math.pi))

        first_bk, t0, t_say, n_chk, n_clear = None, None, None, 0, 0
        while True:
            e = err_now()
            if abs(e) <= math.degrees(TURN_MIN_CARRY):
                return
            pref = turn_pref(goal)
            deg, why = turn_pick(e, pref, ok)
            RUNLOG.append(dict(carry_turn=dict(label=label, short_deg=round(e, 1), pref=pref, deg=None if deg is None else round(deg, 1),
                                               why=why, recheck=n_chk)))
            n_clear = n_clear + 1 if deg is not None else 0
            if deg is not None and (n_chk == 0 or n_clear >= 2):   # 막힌 뒤에는 두 번 연속(1 s) 비어야 돎 — 깜박이는 점에 돌기·멈춤 반복 방지
                if deg != e:
                    print(f'[운반] {label}: 서서 {deg:+.0f}° 돎({why}, 짧은 쪽은 {e:+.0f}°)', flush=True)
                if n_chk:
                    print(f'[운반] {label}: 다시 보니 비었음({n_chk}번째, {time.monotonic() - t0:.1f} s) → 돎', flush=True)
                try:
                    rotate(deg)
                    return
                except Blocked as bk:
                    first_bk = first_bk or bk; n_clear = 0
                    print(f'[운반] {label}: 회전이 라이다 점으로 막혀 멈춤 → 멈춘 자리에서 {ROT_RECHECK_S} s마다 다시 봄'
                          f'(두 번 연속 비면 비는 쪽으로 이어 돎·둘 다 막히면 기다림. 위 「종료 코드 5」는 --bin-wait 넘게 안 비킬 때만)', flush=True)
            elif deg is None:
                stop()
                if n_chk == 0:
                    print(f'[운반] {label}: {why} → 멈춘 자리에서 {ROT_RECHECK_S} s마다 다시 봄', flush=True)
            if t0 is None:
                t0 = t_say = time.monotonic()
            if time.monotonic() - t0 >= a.bin_wait:
                RUNLOG.append(dict(carry_turn_wait=dict(label=label, checks=n_chk, waited_s=round(time.monotonic() - t0, 1), cleared=False)))
                if first_bk is not None:
                    raise first_bk
                raise Blocked(f'[운반] {label}: 서서 돌 두 방향이 {a.bin_wait:.0f} s 동안 라이다 점으로 막힘 → 든 채 정지(팔 아래 받치기)')
            spin(ROT_RECHECK_S); check_wheels(); carry_watch(); n_chk += 1
            if time.monotonic() - t_say >= 30.0:
                t_say = time.monotonic()
                print(f'[운반] {label}: 아직 두 방향 회전이 막힘 {t_say - t0:.0f} s — 기다리는 중', flush=True)

    def carry_goto(wp_of, label, tol=0.04, rest_of=0.0, goal=None):
''')
open(p, 'w', encoding='utf-8').write(s)
print('patched', p)
