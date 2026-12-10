#!/usr/bin/env python3
"""arm_watch.Watch (pure, no ROS). python3 lessons/13-react/test_arm_watch.py -> 'N passed' and exit code."""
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


def test_sag_fresh_and_stale():
    w = A.Watch(); feed(w, 0, 1, [300] * 4); feed(w, 1.05, 2, [300] * 4, pos=[P[0], P[1] + .1, P[2], P[3]])
    assert any('joint2' in x for x in w.check(2.02))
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
    assert w2.check(2.02) == [] and A.volt_text(w2, 2.02) == '전압 없음'
    w2.update_volt(2.0, 12.3)
    assert w2.check(2.02) == [] and A.volt_text(w2, 2.02) == '12.30 V'


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    bad = 0
    for f in tests:
        try:
            f()
        except AssertionError as e:
            bad += 1; print('FAIL', f.__name__, e)
    print(f'{len(tests) - bad} passed, {bad} failed'); print('exit', int(bad > 0)); sys.exit(int(bad > 0))
