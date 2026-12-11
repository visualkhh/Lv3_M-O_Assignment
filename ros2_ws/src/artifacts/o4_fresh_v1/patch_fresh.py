#!/usr/bin/env python3
"""O4-FRESH-01(12-11 Lv3 O4 종료 조건 1): 측정 뒤 첫 동작 전 센서 새 값 확인.

누운 물품 측정(10장 맞춤) 동안 주 루프가 최대 ~7 s spin하지 않음(run 20261211T103100: 처음 재기 6.1 s·끝 쪽 자리 재기 6.8 s).
그 뒤 첫 rotate()가 spin 전에 sweep_gap(옛 scan)으로 회전 가능 여부를 판단하고, 첫 팔 명령도 확인 없이 나감.
→ (1) rotate() 맨 앞(sweep_gap 전)과 (2) pick_lying 측정 흐름이 끝난 직후(첫 팔·그리퍼·바퀴 명령 전)에 fresh_wait:
   부른 시각(Pi 시계 time.time())보다 늦은 헤더 stamp의 scan·odom·js를 받을 때까지 spin한 뒤 check().
   1.0 s 안에 못 받으면 기존 sensor_wait 규칙(바퀴 세우고 --sensor-wait 동안 기다림, 못 받으면 Abort 4).
   sensor_wait 뒤에도 1.0 s 안에 늦은 stamp가 없으면 Abort(회전·팔 0).
세운 물품·--bin·미션: rotate마다 다음 scan까지(LDS 약 5 Hz면 최대 ~.2 s, 보통 그 절반) 늘어남.
사용: python3 patch_fresh.py <기준 search_spin.py(38f15d72)> <출력>
"""
import sys

src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()


def rep(old, new, what):
    global t
    assert t.count(old) == 1, f'{what} 원문을 못 찾음({t.count(old)})'
    t = t.replace(old, new)


# (0) fresh_wait 정의: check() 바로 앞(sensor_wait·check와 같은 자리)
rep("""    def check():
        lims = SENSOR_LIMS
""", """    FRESH_KEYS = ('scan', 'odom', 'js')   # O4-FRESH-01

    def fresh_wait(label, tmax=1.0):
        \"\"\"O4-FRESH-01(12-11 Lv3): 부른 시각(Pi 시계 time.time())보다 늦은 헤더 stamp의 scan·odom·js를 받을 때까지 spin → check().
        Pi 드라이버 stamp와 time.time()은 같은 시계(103100 접근 장면 74장: time.time() − scan stamp .04~.12 s).
        tmax 안에 못 받으면 sensor_wait(기존 규칙: 바퀴 정지, --sensor-wait 안에 못 받으면 Abort 4).
        그 뒤에도 tmax 안에 늦은 stamp가 없으면 Abort → 회전·팔 명령 0.\"\"\"
        t0 = time.time()
        m0 = m1 = time.monotonic()

        def late():
            out = []
            for k in FRESH_KEYS:
                m = S.get(k)
                try:
                    if m is None or stamp_s(m) <= t0:
                        out.append(k)
                except AttributeError:   # 헤더 없는 값은 새 값으로 치지 않음
                    out.append(k)
            return out
        lt = late()
        waited = False
        while lt:
            spin(0.02)
            lt = late()
            if lt and time.monotonic() - m1 > tmax:
                if waited:
                    RUNLOG.append(dict(fresh_wait=dict(label=label, late=lt, waited_s=round(time.monotonic() - m0, 2), ok=False)))
                    raise Abort(f'{label}: {",".join(lt)} 새 값(부른 뒤 stamp)이 안 옴 → 움직이지 않음')
                waited = True
                sensor_wait(lt)
                m1 = time.monotonic()
                lt = late()
        dt = time.monotonic() - m0
        if dt >= 0.3 or waited:
            RUNLOG.append(dict(fresh_wait=dict(label=label, waited_s=round(dt, 2), via_sensor_wait=waited, ok=True)))
        check()

    def check():
        lims = SENSOR_LIMS
""", 'check() 정의')

# (1) rotate(): sweep_gap 전에 새 값
rep("""        gap, at, pt = sweep_gap(deg, detail=True)
        if gap < a.sweep_margin:
            msg = f'{deg:.0f}° 돌면""", """        fresh_wait(f'제자리 {deg:+.0f}° 회전 전')   # O4-FRESH-01: 옛 scan으로 회전 궤적을 판단하지 않게(측정 중 ~7 s 무spin 뒤)
        gap, at, pt = sweep_gap(deg, detail=True)
        if gap < a.sweep_margin:
            msg = f'{deg:.0f}° 돌면""", 'rotate sweep_gap')

# (2) pick_lying: 측정 흐름이 끝난 직후, 첫 팔·그리퍼·바퀴 명령 전
rep("""        t, variant = out['t'], out['variant']
        v = LG.LYING[variant]
""", """        t, variant = out['t'], out['variant']
        fresh_wait('누운 물품 측정 뒤 첫 팔 명령 전')   # O4-FRESH-01(Lv3 12-11 조건 1 (2))
        v = LG.LYING[variant]
""", 'pick_lying run_flow 뒤')

open(dst, 'w').write(t)
print('ok')
