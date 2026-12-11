#!/usr/bin/env python3
"""arm_watch.Watch (pure, no ROS). python3 test_arm_watch.py -> 'N passed' and exit code.
12-11 Codex 감사 H 후보: 처짐을 명령(controller_state reference) 대비로 판정. 옛 시험 8개 + 새 시험."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import arm_watch as A

P = [2.086, -.238, 1.741, -.773]


def feed(w, t0, t1, cur, dt=.05, pos=P):
    t = t0
    while t <= t1 + 1e-9:
        w.update(t, pos, cur)
        t += dt
    return t1


def feed_ref(w, t0, t1, ref, fb=None, dt=.075, pos=None, cur=(300,) * 4):
    """controller_state(≈13 Hz)와 /joint_states를 같이 보냄. ref/fb는 상수 또는 t→list 함수."""
    t = t0
    while t <= t1 + 1e-9:
        r = ref(t) if callable(ref) else ref
        b = (fb(t) if callable(fb) else fb) if fb is not None else r
        w.update(t, pos if pos is not None else b, list(cur))
        w.update_ref(t, r, b)
        t += dt
    return t1


# ---------- 옛 시험(aa2b2f18) ----------
def test_normal():
    w = A.Watch(); feed(w, 0, 5, [300, 400, 200, 100])
    assert w.check(5.02) == []


def test_overcurrent_while_fresh():
    w = A.Watch(); feed(w, 0, 1, [300] * 4); feed(w, 1.05, 3.5, [300, 300, 300, 950])
    a = w.check(3.52)
    assert len(a) == 1 and '900 mA' in a[0]


def test_stale_last_corrupt_value_not_current_alarm():      # 12-09 18:42 case
    w = A.Watch(); feed(w, 0, 10, [300] * 4); w.update(10.05, P, [300, 300, 300, 9167.52])
    a = w.check(10.05 + 134)
    assert len(a) == 1 and '안 옵니다' in a[0] and '9168' in a[0] and '현재값 아님' in a[0]
    assert not any('mA를' in x for x in a)


def test_short_spike_not_alarm():
    w = A.Watch(); feed(w, 0, 2, [300] * 4); w.update(2.05, P, [300, 300, 300, 9167]); feed(w, 2.1, 6, [300] * 4)
    assert w.check(6.02) == []


def test_sag_fresh_and_stale():                               # 컨트롤러 명령 없음 → 옛 시작 자세 기준 그대로
    w = A.Watch(); feed(w, 0, 1, [300] * 4); feed(w, 1.05, 2, [300] * 4, pos=[P[0], P[1] + .1, P[2], P[3]])
    a = w.check(2.02)
    assert any('joint2' in x for x in a) and any('시작 자세 기준' in x for x in a)
    assert not any('joint2' in x for x in w.check(5.0))      # stale: only the loss message


def test_hold_limit():
    w = A.Watch(hold_limit=3); feed(w, 0, 4, [300] * 4)
    assert any('hold-limit' in x for x in w.check(4.01))
    w = A.Watch(); feed(w, 0, 4, [300] * 4)
    assert not w.check(4000.0) or all('편 지' not in x for x in w.check(4000.0))   # 기본 0 = 시간 알림 없음


def test_volt_stale_while_js_fresh():                         # Lv3 V1
    w = A.Watch(); w.update_volt(0, 11.2); feed(w, 0, 5, [300] * 4)
    a = w.check(5.02)
    assert len(a) == 1 and '전압 값이' in a[0] and '11.20 V는 현재값 아님' in a[0] and '낮습니다' not in a[0]
    assert '현재값 아님' in A.volt_text(w, 5.02)


def test_volt_fresh_low_and_none():
    w = A.Watch(); feed(w, 0, 2, [300] * 4); w.update_volt(2.0, 11.2)
    assert any('낮습니다' in x for x in w.check(2.02))
    w2 = A.Watch(); feed(w2, 0, 2, [300] * 4)
    assert w2.check(2.02) == [] and '전압 감시 안 됨' in A.volt_text(w2, 2.02)      # 12-11 H: '전압 없음' → 감시 안 됨 명시
    w2.update_volt(2.0, 12.3)
    assert w2.check(2.02) == [] and A.volt_text(w2, 2.02) == '12.30 V'


# ---------- 12-11 감사 H 새 시험 ----------
UNF = [0.0, -0.273, 1.1098, -0.8075]          # 정면 자세 근처
LOOK = [0.0, -0.273, 1.1098, -1.0075]         # 수거함 보기 자세(j4 −.20)
CARRY = [0.0, 0.112, 0.189, 0.299]            # 운반 자세(13시 페트병)


def lerp(a, b, s):
    return [x + (y - x) * s for x, y in zip(a, b)]


def test_h1_intended_move_no_alarm():
    """13시 미션 거짓 경보 꼴: 정면→보기→운반으로 크게 움직여도 명령을 따르면 경보 0."""
    w = A.Watch()
    feed_ref(w, 0, 3, UNF)
    feed_ref(w, 3.05, 4.5, lambda t: lerp(UNF, LOOK, min(1, (t - 3.05) / 1.5)),
             fb=lambda t: lerp(UNF, LOOK, max(0, min(1, (t - 3.3) / 1.5))))          # 실제가 0.25 s 늦게 따라옴
    for t in (3.5, 4.0, 4.5):
        assert w.check(t + .01) == [], (t, w.check(t + .01))
    feed_ref(w, 4.55, 8, LOOK, fb=[x + d for x, d in zip(LOOK, [0, .022, .021, .007])])   # 보기 자세 도착 오차(151회 p95)
    feed_ref(w, 8.05, 9.4, lambda t: lerp(LOOK, CARRY, min(1, (t - 8.05) / 1.3)))
    feed_ref(w, 9.45, 15, CARRY, fb=[x + d for x, d in zip(CARRY, [0, .052, .017, .002])])  # 운반 도착 오차 .052
    assert w.check(15.01) == []
    old = A.Watch(); feed(old, 0, 3, [300] * 4, pos=UNF); feed(old, 3.05, 15, [300] * 4, pos=CARRY)
    assert any('시작보다' in x for x in old.check(15.01))                             # 옛 방식이면 경보(감사 H 재현)


def test_h2_loaded_arrival_error_069_no_alarm():
    """861번 도착 오차 최대 .069(들기)는 경보 아님."""
    w = A.Watch(); feed_ref(w, 0, 5, CARRY, fb=[CARRY[0], CARRY[1] + .069, CARRY[2], CARRY[3]])
    assert w.check(5.01) == []


def test_h3_settled_sag_alarm():
    """명령이 1 s 넘게 멈췄는데 j2가 .12 rad 벗어나면 경보(관절 이름·도 단위·멈춘 시간)."""
    w = A.Watch(); feed_ref(w, 0, 3, CARRY, fb=[CARRY[0], CARRY[1] - .12, CARRY[2], CARRY[3]])
    a = w.check(3.01)
    assert len(a) == 1 and 'joint2' in a[0] and '명령보다' in a[0] and '-6.9°' in a[0], a


def test_h4_no_sag_judgement_while_moving_or_just_stopped():
    """명령이 바뀌는 중이거나 멈춘 지 1 s 안 됐으면 오차가 커도 처짐 판정 안 함(전류·끊김 판정은 그대로)."""
    w = A.Watch()
    feed_ref(w, 0, 2, lambda t: lerp(UNF, CARRY, t / 2), fb=UNF)
    assert w.check(2.01) == []
    feed_ref(w, 2.05, 2.8, CARRY, fb=UNF)
    assert w.check(2.81) == []                         # 멈춘 지 .75 s
    feed_ref(w, 2.85, 3.3, CARRY, fb=UNF)
    assert any('명령보다' in x for x in w.check(3.31))  # 멈춘 지 1.25 s


def test_h5_moving_does_not_hide_overcurrent_or_stale():
    w = A.Watch()
    feed_ref(w, 0, 3, lambda t: lerp(UNF, CARRY, t / 3), cur=(300, 950, 300, 300))
    assert any('900 mA' in x for x in w.check(3.01))
    assert len(w.check(10)) == 1 and '모터 값이' in w.check(10)[0]   # js 끊김이면 그것만


def test_h6_ref_stale_js_fresh():
    """컨트롤러 상태가 끊기고 /joint_states만 오면 그 사실을 알리고 마지막 명령과 비교."""
    w = A.Watch(); feed_ref(w, 0, 2, CARRY)
    feed(w, 2.05, 4, [300] * 4, pos=CARRY)
    a = w.check(4.01)
    assert len(a) == 1 and '컨트롤러 상태가' in a[0] and w.basis(4.01) == 'last_command'
    feed(w, 4.05, 5, [300] * 4, pos=[CARRY[0], CARRY[1] - .3, CARRY[2], CARRY[3]])     # 팔이 떨어짐
    a = w.check(5.01)
    assert any('joint2이 마지막 명령보다' in x for x in a), a


def test_h7_ref_change_tolerance():
    """명령이 1e-4 rad 안에서 흔들리는 것은 '바뀜'이 아님(정지 판정 유지)."""
    w = A.Watch(); feed_ref(w, 0, 3, lambda t: [x + (5e-5 if int(t * 10) % 2 else 0) for x in CARRY],
                            fb=[CARRY[0], CARRY[1] + .15, CARRY[2], CARRY[3]])
    assert any('명령보다' in x for x in w.check(3.01))


def test_h8_pick_arm_order():
    assert A.pick_arm(['joint4', 'joint2', 'joint1', 'joint3'], [4, 2, 1, 3]) == [1.0, 2.0, 3.0, 4.0]
    assert A.pick_arm(['joint1', 'joint2'], [1, 2]) is None


def test_h9_basis_text():
    w = A.Watch(); feed(w, 0, 1, [300] * 4)
    assert '시작 자세' in A.basis_text(w, 1.01)
    feed_ref(w, 1.05, 2, CARRY)
    assert A.basis_text(w, 2.01) == '처짐 기준 명령'


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    bad = 0
    for f in tests:
        try:
            f()
        except AssertionError as e:
            bad += 1; print('FAIL', f.__name__, e)
    print(f'{len(tests) - bad} passed, {bad} failed'); print('exit', int(bad > 0)); sys.exit(int(bad > 0))
