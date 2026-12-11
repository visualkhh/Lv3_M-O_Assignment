#!/usr/bin/env python3
"""LYING-TEACH-01(12-11, 「VLA 261210 2」): auto_teach cf9f68e2 → 세운 캔·누운 캔을 한 실행에서 모두 잡음.
사용자 원문(12-11, 3이 전함): "여러번 해야하면 261210 2의 교사 모방학습에서 세움 누움 둘다 가능하도록 한번에 실행하도록 해.
  어차피 그 세션에서의 명령어로 교사 모방학습 자료 만들고 시킬거야."
- 기본 --lying pick: 한 회차에서 세운 캔 집기가 3(못 찾음)이면 누운 캔 집기(search_spin --pick --orientation lying --shape measured,
  Pi b34d9c00 O4 누운 물품 집기)로 잇는다. 다음 회차는 앞 회차에서 캔을 찾은 자세부터 시도(누운 캔이 그대로면 세운 캔 찾기 한 바퀴를 아낌).
- 누운 캔 결과: 0 잡음(held_lying, 성공), 9 빈손(empty_lying)·14 팔 없이 건너뜀(skip_lying)은 실패로 셈, 3 둘 다 못 찾음(not_found).
- 옛 동작(누운 캔 찾기만·사람이 세움)은 --lying ask, 누운 캔 안 봄은 --lying off(= 옛 --no-lying-check).
- 누운 캔 접근 장면은 <회차>/approach_lying/(VLA prereg 자료 읽기는 approach/만 — 누운 캔 장면을 학습에 넣을지는 따로 정함).
쓰는 법: python3 patch_lying_teach.py <입력 auto_teach.py> <출력>"""
import sys

src, dst = sys.argv[1], sys.argv[2]
s = open(src, encoding='utf-8').read()


def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (s.count(old), old[:90])
    s = s.replace(old, new)


rep("""  - 세운 캔을 못 찾았는데 누운 캔이 보이면: 누운 캔 집기는 없음(search_spin 종료 7) → 사람이 세우고 엔터(계속) / q(끝).
    터미널이 아니면 멈춤.
""", """  - LYING-TEACH-01(12-11 사용자 "세움 누움 둘다 가능하도록 한번에"): 기본 --lying pick — 세운 캔 집기가 3(못 찾음)이면
    누운 캔 집기(--orientation lying --shape measured, O4)로 이음. 0 = 잡음(held_lying), 9·14 = 실패로 셈(14는 팔 안 움직임),
    3 = 둘 다 못 찾음. 다음 회차는 앞 회차에서 캔을 찾은 자세부터 시도. 누운 캔 접근 장면은 <회차>/approach_lying/.
    --lying ask = 옛 동작(누운 캔 찾기만 → 사람이 세우고 엔터 / q, 터미널이 아니면 멈춤), --lying off = 누운 캔 안 봄.
""")
rep("""  python3 auto_teach.py --episodes 20 --item coke250      # 정면 자세·캔을 앞 .45~.70 m에 세워 두고
""", """  python3 auto_teach.py --episodes 20 --item coke250      # 정면 자세·캔을 앞 .45~.70 m에 세우거나 눕혀 두고
""")
rep("""    ap.add_argument('--no-lying-check', action='store_true', help='세운 캔을 못 찾았을 때 누운 캔 찾기를 안 함')
""", """    ap.add_argument('--lying', default='pick', choices=['pick', 'ask', 'off'],
                    help='LYING-TEACH-01(12-11 사용자): 세운 캔을 못 찾았을 때 pick = 누운 캔 집기(기본), ask = 누운 캔 찾기만·사람이 세움(옛 동작), '
                         'off = 누운 캔 안 봄')
    ap.add_argument('--no-lying-check', action='store_true', help='= --lying off(옛 인자)')
""")
rep("""    if not a.search_spin.exists():
        ap.error(f'search_spin 없음: {a.search_spin}')
""", """    if not a.search_spin.exists():
        ap.error(f'search_spin 없음: {a.search_spin}')
    if a.no_lying_check:
        a.lying = 'off'
""")
rep("""f'연속 실패 {a.max_consec_fail}번이면 멈춤, 근접 물체 {a.guard_wait:g} s 안 비키면 멈춤. 멈추려면 Ctrl+C 또는 touch {a.out_root / "STOP"}')""",
    """f'연속 실패 {a.max_consec_fail}번이면 멈춤, 근접 물체 {a.guard_wait:g} s 안 비키면 멈춤, '
        f'누운 캔 {dict(pick="집기", ask="찾기만(사람이 세움)", off="안 봄")[a.lying]}. 멈추려면 Ctrl+C 또는 touch {a.out_root / "STOP"}')""")
rep("""    consec, n_ok, n_fail, why_end = 0, 0, 0, None
""", """    consec, n_ok, n_fail, why_end = 0, 0, 0, None
    n_ok_lying = 0
    first_or = ['standing']   # LYING-TEACH-01: 다음 회차에 먼저 시도할 자세(앞 회차에서 캔을 찾은 자세)
""")
rep("""        if a.frames_hz > 0:
            pick_args += ['--approach-frames', str(ep_dir / 'approach'), '--approach-hz', f'{a.frames_hz:g}']
""", """        lpick_args = ['--pick', '--item', a.item, '--orientation', 'lying', '--shape', 'measured', '--rounds', '1'] + common + yolo_args   # LYING-TEACH-01
        if a.frames_hz > 0:
            pick_args += ['--approach-frames', str(ep_dir / 'approach'), '--approach-hz', f'{a.frames_hz:g}']
            lpick_args += ['--approach-frames', str(ep_dir / 'approach_lying'), '--approach-hz', f'{a.frames_hz:g}']
""")
rep("""        def episode():
            nonlocal consec, n_ok, n_fail
            rc, rep = run_ss(a, pick_args, f'{ep} 집기'); reps.append(rep)
            row.update(pick_rc=rc, pick_report=rep)
            if rc == 3 and not a.no_lying_check and not STATE['stop']:
""", """        def episode():
            nonlocal consec, n_ok, n_fail, n_ok_lying
            if a.lying == 'pick':   # LYING-TEACH-01: 세운 캔·누운 캔 집기를 한 회차에서(앞 회차에서 찾은 자세부터)
                order = [first_or[0]] + [o for o in ('standing', 'lying') if o != first_or[0]]
                rc, orient, tried = 3, None, []
                for o in order:
                    if STATE['stop']:
                        break
                    if o == 'standing':
                        rc, rep = run_ss(a, pick_args, f'{ep} 집기(세운 캔)'); row.update(pick_rc=rc, pick_report=rep)
                    else:
                        rc, rep = run_ss(a, lpick_args, f'{ep} 집기(누운 캔)'); row.update(lying_rc=rc, lying_report=rep)
                    reps.append(rep); tried.append([o, rc]); orient = o
                    if rc != 3:
                        break
                row.update(tried=tried, orientation=orient if rc != 3 else None)
                if rc != 3 and orient:
                    first_or[0] = orient
                ko = '누운 캔' if orient == 'lying' else '세운 캔'
                if rc == 0:
                    consec = 0; n_ok += 1; row['outcome'] = 'held'
                    if orient == 'lying':
                        n_ok_lying += 1; row['outcome'] = 'held_lying'
                elif rc in FAIL_CODES:
                    consec += 1; n_fail += 1
                    row['outcome'] = 'not_found' if rc == 3 else ({9: 'empty_lying', 14: 'skip_lying'}[rc] if orient == 'lying'
                                                                   else {9: 'empty', 14: 'measure_fail'}[rc])
                else:
                    row['outcome'] = 'stop'
                    return f'search_spin 종료 코드 {rc}({ko} 집기; 4 정지·5 회전/전진/후진 막힘·2 시작 거부·130 Ctrl+C 등) → 보고서 확인'
                row['consec_fail'] = consec
                if consec >= a.max_consec_fail:
                    return f'잡기 실패 연속 {consec}번'
                return back_turn(rc)
            rc, rep = run_ss(a, pick_args, f'{ep} 집기'); reps.append(rep)
            row.update(pick_rc=rc, pick_report=rep)
            if rc == 3 and a.lying == 'ask' and not STATE['stop']:
""")
rep("""            row['consec_fail'] = consec
            if consec >= a.max_consec_fail:
                return f'잡기 실패 연속 {consec}번'
            if rc != 3 and ep < a.episodes and not STATE['stop'] and not stop_file(a):
""", """            row['consec_fail'] = consec
            if consec >= a.max_consec_fail:
                return f'잡기 실패 연속 {consec}번'
            return back_turn(rc)

        def back_turn(rc):
            \"\"\"뒤로 x m·제자리 회전 ±θ(세운 캔·누운 캔 같음). 못 찾음(3)·마지막 회차·멈춤이면 안 함.\"\"\"
            if rc != 3 and ep < a.episodes and not STATE['stop'] and not stop_file(a):
""")
rep("""    summ = dict(end=why_end, held=n_ok, failed=n_fail, episodes_pulled=n_pulled,""",
    """    summ = dict(end=why_end, held=n_ok, held_lying=n_ok_lying, lying=a.lying, failed=n_fail, episodes_pulled=n_pulled,""")
rep("""    say(f'[자동 교사] 끝: {why_end}. 잡음 {n_ok}·실패 {n_fail}.""",
    """    say(f'[자동 교사] 끝: {why_end}. 잡음 {n_ok}(누운 캔 {n_ok_lying})·실패 {n_fail}.""")
open(dst, 'w', encoding='utf-8').write(s)
print('ok')
