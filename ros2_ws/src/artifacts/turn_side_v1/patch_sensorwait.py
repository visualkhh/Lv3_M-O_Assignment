"""SENSOR-WAIT-01 패치(12-11 「VLA 261210 1」, 사용자 6번 질문 "202958 odom 끊김"): 센서 끊김이면 바로 종료(4) 대신 바퀴 세우고 기다렸다 계속.
근거(artifacts/bin_replay_v2/stale_events_v1.json): 12-10 실물 58회에서 끊김 75번 중 72번은 0.3 s 안에 회복, 종료 4 세 번
(142607·151928·202958)은 모두 odom만 0.5~0.7 s → 0.3 s 더 받아도 0.8~1.0 s. odom·js(둘 다 Pi ros2_control)가 함께 1.0~1.4 s 끊기고
scan은 받던 경우(160756)가 있어, 이 프로그램이 막힌 게 아니라 Pi 쪽 발행이 잠깐 멎은 것으로 봄(가설, Pi 로그 없음).
odom 값 오차(회전 과대 등)와는 다른 문제: 값이 아니라 메시지가 안 온 시간.
바꾸는 것: check()·check_wheels()의 끊김 처리만. 기다린 시간은 기존 --guard 정지처럼 mono()에서 뺌.
사용: python3 patch_sensorwait.py <search_spin.py>"""
import sys
from pathlib import Path

p = Path(sys.argv[1])
s = p.read_text()


def rep(old, new):
    global s
    n = s.count(old)
    assert n == 1, f'기준 줄 {n}번: {old[:60]!r}'
    s = s.replace(old, new)


OLD_CHECK = """    def check():
        lims = (('odom', .5), ('js', 1.0), ('scan', .6))
        now = time.monotonic()
        stale = [k for k, lim in lims if now - S['t'].get(k, 0) > lim]
        if stale:   # 12-08: 영상 처리로 콜백이 밀렸을 수 있음 → 0.3 s 받아 본 뒤 다시 판단(바퀴 명령은 그대로, Pi가 0.5 s 무명령이면 멈춤)
            gaps = {k: round(now - S['t'].get(k, 0), 2) for k in stale}
            spin(0.3)
            now = time.monotonic()
            still = [k for k, lim in lims if now - S['t'].get(k, 0) > lim]
            RUNLOG.append(dict(stale=gaps, recovered=not still))
            if still:
                raise Abort(f'{still[0]} 끊김(마지막 받은 지 {now - S["t"].get(still[0], 0):.2f} s)')
"""
NEW_CHECK = """    SENSOR_LIMS = (('odom', .5), ('js', 1.0), ('scan', .6))

    def sensor_wait(still):
        \"\"\"SENSOR-WAIT-01(12-11): 0.3 s 더 받아도 끊긴 센서가 있으면 바로 종료하지 않고 바퀴를 세워 기다림.
        12-10 실물 58회 끊김 75번 중 72번은 0.3 s 안에 회복, 종료 4 세 번(142607·151928·202958)은 모두 odom만 0.8~1.0 s.
        odom·js(둘 다 Pi ros2_control)가 함께 1.0~1.4 s 끊기고 scan은 받던 경우가 있어 Pi 쪽 발행이 잠깐 멎은 것으로 봄(가설).
        --sensor-wait 안에 세 센서가 모두 이어 들어오면(0.1 s 간격 3번) 계속 — 멈춘 시간은 --guard 정지처럼 mono()에서 빼
        접근 루프의 '2초 동안 안 다가감'·시간 상한이 안 걸리게 함. 못 받으면 지금처럼 그 센서 끊김으로 종료(4).
        기다리는 동안 든 채(CARRY)면 팔 전류 감시(carry_watch)를 계속.\"\"\"
        t_start = time.monotonic()
        ages0 = {k: round(t_start - S['t'].get(k, 0), 2) for k, _ in SENSOR_LIMS}
        stop()
        lim_txt = '무한' if math.isinf(a.sensor_wait) else f'{a.sensor_wait:g} s'
        print(f'[센서 끊김] {",".join(still)} 안 옴(받은 지 {ages0}) → 바퀴 정지, {lim_txt} 안에 다시 오면 계속', flush=True)
        ok_n = 0
        while True:
            spin(0.1)
            now = time.monotonic()
            ok_n = ok_n + 1 if all(now - S['t'].get(k, 0) <= lim for k, lim in SENSOR_LIMS) else 0
            if CARRY[0]:
                carry_watch()
            if ok_n >= 3:
                break
            if now - t_start > a.sensor_wait:
                RUNLOG.append(dict(sensor_wait=dict(stale=still, ages0=ages0, waited_s=round(now - t_start, 2), recovered=False)))
                k = next((k for k, lim in SENSOR_LIMS if now - S['t'].get(k, 0) > lim), still[0])
                raise Abort(f'{k} 끊김(마지막 받은 지 {now - S["t"].get(k, 0):.2f} s, {now - t_start:.1f} s 기다려도 안 돌아옴)')
        dur = time.monotonic() - t_start
        GUARD['paused_s'] += dur
        RUNLOG.append(dict(sensor_wait=dict(stale=still, ages0=ages0, waited_s=round(dur, 2), recovered=True)))
        print(f'[센서 끊김] {dur:.1f} s 뒤 다시 받음 → 계속', flush=True)

    def check():
        lims = SENSOR_LIMS
        now = time.monotonic()
        stale = [k for k, lim in lims if now - S['t'].get(k, 0) > lim]
        if stale:   # 12-08: 영상 처리로 콜백이 밀렸을 수 있음 → 0.3 s 받아 본 뒤 다시 판단(바퀴 명령은 그대로, Pi가 0.5 s 무명령이면 멈춤)
            gaps = {k: round(now - S['t'].get(k, 0), 2) for k in stale}
            spin(0.3)
            now = time.monotonic()
            still = [k for k, lim in lims if now - S['t'].get(k, 0) > lim]
            RUNLOG.append(dict(stale=gaps, recovered=not still))
            if still:
                sensor_wait(still)   # SENSOR-WAIT-01: 바로 종료 대신 세워서 기다림
"""
rep(OLD_CHECK, NEW_CHECK)

OLD_CW = """    def check_wheels():
        \"\"\"운반 중: 센서 끊김만 검사(팔은 일부러 움직였으므로 B 대비 검사 안 함).\"\"\"
        now = time.monotonic()
        for k, lim in (('odom', .5), ('js', 1.0), ('scan', .6)):
            if now - S['t'].get(k, 0) > lim:
                raise Abort(f'{k} 끊김')
        guard_check()
"""
NEW_CW = """    def check_wheels():
        \"\"\"운반 중: 센서 끊김만 검사(팔은 일부러 움직였으므로 B 대비 검사 안 함).
        SENSOR-WAIT-01: check()처럼 0.3 s 더 받아 보고, 그래도 끊겼으면 세워서 기다림(전에는 바로 종료).\"\"\"
        now = time.monotonic()
        stale = [k for k, lim in SENSOR_LIMS if now - S['t'].get(k, 0) > lim]
        if stale:
            gaps = {k: round(now - S['t'].get(k, 0), 2) for k in stale}
            spin(0.3)
            now = time.monotonic()
            still = [k for k, lim in SENSOR_LIMS if now - S['t'].get(k, 0) > lim]
            RUNLOG.append(dict(stale=gaps, recovered=not still, where='carry'))
            if still:
                sensor_wait(still)
        guard_check()
"""
rep(OLD_CW, NEW_CW)

ANCH = "    ap.add_argument('--guard-clear', type=float, default=1.0, help='이만큼(s) 계속 비어야 다시 움직임')\n"
rep(ANCH, ANCH + "    ap.add_argument('--sensor-wait', type=float, default=5.0,\n"
            "                    help='SENSOR-WAIT-01: odom·joint_states·scan이 끊기면 바퀴를 세우고 이만큼(s) 기다림, 다시 오면 계속·안 오면 종료 4. '\n"
            "                         '12-10 회복된 끊김 최대 1.48 s. inf 가능')\n")
p.write_text(s)
print('patched', p)
