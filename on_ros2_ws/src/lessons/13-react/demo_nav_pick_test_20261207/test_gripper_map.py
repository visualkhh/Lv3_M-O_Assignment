#!/usr/bin/env python3
"""gripper_map.py 가짜 시험(ROS 없음). 그리퍼는 1차 지연으로 목표에 다가가고, 물체가 있으면 그 관절값에서 멈춘다.
실행: python3 test_gripper_map.py"""
import json, math, sys, tempfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent / 'pi'))
import gripper_map as G  # noqa: E402


class FakeIO:
    def __init__(self, g0=0.0185, obstacle=None, alarm_at=None, arm_drift_at=None):
        self.t, self.g, self.tgt = 0.0, g0, g0
        self.obstacle = obstacle          # 관절값: 닫을 때 이보다 더 못 닫힘(물체)
        self.alarm_at = alarm_at
        self.sent = []; self.sent_t = []

    def send(self, v, dur):
        assert G.GRIP_MIN - 1e-9 <= v <= G.GRIP_MAX_CMD + 1e-9, v
        self.sent.append(round(v, 5)); self.sent_t.append(self.t); self.tgt = v

    def sleep(self, s):
        n = max(1, int(round(s / 0.01)))
        for _ in range(n):
            self.t += 0.01
            want = self.tgt
            if self.obstacle is not None and want < self.obstacle:
                want = self.obstacle
            self.g += (want - self.g) * 0.08     # 약 .12 s 시정수

    def state(self):
        alarm = ['가짜 감시'] if self.alarm_at is not None and self.t >= self.alarm_at else []
        return dict(t=self.t, g=self.g, arm=G.FRONT_REF, alarm=alarm)


def script(answers):
    it = iter(answers)
    return lambda prompt: next(it)


def check(name, cond, detail=''):
    print(('PASS ' if cond else 'FAIL ') + name + (f' — {detail}' if detail and not cond else ''))
    return cond


def main():
    ok = True
    # 1) 순수 함수
    ok &= check('clamp', G.clamp_grip(0.019) == 0.018 and G.clamp_grip(-0.02) == -0.010)
    ok &= check('now line ends', abs(G.joint_to_gap(0.019) - 0.0725) < 1e-12 and abs(G.joint_to_gap(-0.010) - 0.017) < 1e-12)
    ok &= check('parse_mm', G.parse_mm('') is None and G.parse_mm('q') == 'q' and G.parse_mm('42.5') == 42.5)
    try:
        G.parse_mm('120'); ok &= check('parse_mm range', False)
    except ValueError:
        ok &= check('parse_mm range', True)
    ok &= check('parse_object', G.parse_object('cyl30 30.0') == ('cyl30', 0.030, '가운데') and G.parse_object('q') is None)
    for bad in ('cube 75', 'x 30 옆', 'onlyname'):
        try:
            G.parse_object(bad); ok &= check(f'parse_object reject {bad}', False)
        except ValueError:
            ok &= check(f'parse_object reject {bad}', True)
    ok &= check('home_of', G.home_of(G.FRONT_REF) == 'front' and G.home_of(G.B_REF) == 'B' and G.home_of([0, -2.1, 1.67, .61]) is None)
    f = G.fit_line([0.0, 0.01, 0.02], [40.0, 59.0, 78.0])
    ok &= check('fit_line', f and abs(f['a_mm_per_m'] - 1900) < 1e-6 and abs(f['b_mm'] - 40) < 1e-6 and f['max_abs_resid_mm'] == 0)
    # 2) Watch
    w = G.Watch(0.0, 60.0)
    w.update(0.0, G.FRONT_REF, [100, 300, 400, 100])
    ok &= check('watch quiet', w.check(0.5) == [])
    ok &= check('watch js lost', any('끊김' in x for x in w.check(1.6)))
    w.update(2.0, [0, -0.27303 - 0.06, 1.10982, -0.80752], [100, 300, 400, 100])
    ok &= check('watch drift', any('rad' in x for x in w.check(2.1)))
    w2 = G.Watch(0.0, 60.0)
    for k in range(30):
        w2.update(k * 0.1, G.FRONT_REF, [100, 900, 400, 100])
    ok &= check('watch current 2 s', any('mA' in x for x in w2.check(2.95)))
    w3 = G.Watch(0.0, 60.0)
    w3.update(0.0, G.FRONT_REF, [None] * 4); w3.set_volt(11.4)
    ok &= check('watch voltage', any('V' in x for x in w3.check(0.1)))
    w4 = G.Watch(0.0, 60.0); w4.update(60.5, G.FRONT_REF, [1, 1, 1, 1])
    ok &= check('watch time cap only', any('분' in x for x in w4.check(61.0)))
    w7 = G.Watch(0.0, 0.0); w7.update(7200.0, G.FRONT_REF, [1, 1, 1, 1])
    ok &= check('no time cap by default (사용자 12-09)', w7.check(7200.5) == [], w7.check(7200.5))
    # 3) Contact: 물체에서 멈춤 → contact, 없으면 reached
    c = G.Contact(-0.004, 0.0); g = 0.018; res = None; t = 0.0
    while res is None:
        t += 0.05; g = max(0.008, g - 0.002); res = c.feed(t, g)
    ok &= check('contact', res == 'contact' and abs(g - 0.008) < 1e-9, res)
    c = G.Contact(-0.004, 0.0); g = 0.018; res = None; t = 0.0
    while res is None:
        t += 0.05; g = max(-0.004, g - 0.002); res = c.feed(t, g)
    ok &= check('reached', res == 'reached', res)
    c = G.Contact(-0.004, 0.0); res = None; t = 0.0
    while res is None:
        t += 0.05; res = c.feed(t, 0.018)
    ok &= check('no move → timeout', res == 'timeout', res)
    # 4) 전체 흐름: A 3점 입력 뒤 q, B 물체 1개(30 mm, 관절 .0035에서 막힘) 뒤 q
    io = FakeIO(obstacle=None)
    rec = dict(A=[], B=[])
    saves = []
    ans = ['70.5', '66', '63.0', '59', '55.1', '51', 'q',               # A: 3점 입력, 4번째 손끝에서 q
           ]
    G.run_session(io, script(ans), lambda s: None, rec, lambda: saves.append(1), part='A')
    ok &= check('A records 3', len(rec['A']) == 3 and rec['A'][0]['tip_mm'] == 70.5 and rec['A'][2]['root_mm'] == 51.0, rec['A'])
    ok &= check('A sends within range', all(G.GRIP_MIN <= v <= G.GRIP_MAX_CMD for v in io.sent))
    ok &= check('A first cmds', io.sent[:4] == [0.018, 0.018, 0.014, 0.010], io.sent[:6])
    ok &= check('A ends open .018', io.sent[-1] == 0.018 and rec['end_g'] > 0.0175)
    io = FakeIO()
    io.obstacle = None
    rec = dict(A=[], B=[])
    ansB = iter(['cyl30 30 가운데', '', 'n', 'y', '29.6', '', 'q'])

    def askB(prompt):
        v = next(ansB)
        if '1초 뒤 닫음' in prompt:
            io.obstacle = G.gap_to_joint(0.030)     # 물체 = 지금 직선에서 30 mm 자리
        if '물체를 빼고' in prompt:
            io.obstacle = None
        return v
    G.run_session(io, askB, lambda s: None, rec, lambda: None, part='B')
    b = rec['B'][0] if rec['B'] else {}
    ok &= check('B contact', b.get('result') == 'contact', b)
    ok &= check('B gap ≈ 30', b and abs(b['now_line_gap_mm'] - 30.0) < 1.0, b)
    ok &= check('B held by G3 rule', b.get('held_g3') is True, b)
    ok &= check('B target = w-10mm', b and abs(G.joint_to_gap(b['tgt']) * 1000 - 20.0) < 0.05, b)
    ok &= check('B dent→caliper/slip', b.get('caliper_mm') == 29.6 and b.get('slip') is False and b.get('dent') is True, b)
    ok &= check('B hold ≤ 5 s then open (Lv3 Q6)', b and b['hold_s'] <= 5.0, b.get('hold_s'))
    i_hold = max(i for i, v in enumerate(io.sent) if abs(v - b['g_stop']) < 1e-4)
    ok &= check('B open right after hold', io.sent[i_hold + 1] == 0.018 and io.sent_t[i_hold + 1] - io.sent_t[i_hold] <= 3.0,
                (io.sent[i_hold:i_hold + 2], io.sent_t[i_hold:i_hold + 2]))
    ok &= check('B hold cmd after contact', any(abs(v - b['g_stop']) < 1e-4 for v in io.sent), io.sent)
    ok &= check('B ends open', io.sent[-1] == 0.018)
    # 4b) 같은 물체 3회 상한(Lv3 Q6): 4번째는 거부되고 다시 묻는다
    io = FakeIO(); rec = dict(A=[], B=[])
    one = ['cube30 30 가운데', '', 'n', 'n', '']
    seq = iter(one * 3 + ['cube30 30 가운데', 'q'])
    msgs = []
    G.run_session(io, lambda p: next(seq), msgs.append, rec, lambda: None, part='B')
    ok &= check('B max 3 tries', len(rec['B']) == 3 and any('3회' in m for m in msgs), (len(rec['B']), msgs[-3:]))
    # 4c) 600 mA 30 s(Lv3 Q1)
    w5 = G.Watch(0.0, 1200.0)
    for k in range(0, 300):
        w5.update(k * 0.1, G.FRONT_REF, [100, 650, 400, 100])
    ok &= check('watch 600 mA <30 s quiet', w5.check(29.9) == [], w5.check(29.9))
    for k in range(300, 302):
        w5.update(k * 0.1, G.FRONT_REF, [100, 650, 400, 100])
    ok &= check('watch 600 mA 30 s', any('600' in x for x in w5.check(30.1)), w5.check(30.1))
    w6 = G.Watch(0.0, 1200.0)
    for k in range(0, 400):
        w6.update(k * 0.1, G.FRONT_REF, [100, 650 if k % 50 else 500, 400, 100])
    ok &= check('watch 600 mA resets when drops', w6.check(39.9) == [], w6.check(39.9))
    # 4d) 배터리 게이트(Lv3 12-09 완화: 12.0 V, status 무관, 전압이 읽힌 보고서만, 40분)
    import os, time as _t
    with tempfile.TemporaryDirectory() as d:
        okb, v, why = G.battery_gate(d)
        ok &= check('gate no report', okb is False and v is None, why)
        def mk(name, volt, status='reached', age=0, raw=None):
            q = Path(d) / name
            body = dict(status=status, battery_v_opencr=[] if volt is None else [dict(kind='battery', volt=volt, raw=int(volt * 100))])
            q.write_text(raw if raw is not None else json.dumps(body))
            os.utime(q, (_t.time() - age, _t.time() - age))
        mk('smooth_front_20261209T155810.json', 12.08, status='stopped', age=8 * 60)
        okb, v, why = G.battery_gate(d)
        ok &= check('gate stopped 12.08 → B ok', okb is True and v == 12.08 and why['status'] == 'stopped' and 7.5 <= why['age_min'] <= 8.5, why)
        mk('smooth_front_20261209T160500.json', None, status='refused', age=2 * 60)
        okb, v, why = G.battery_gate(d)
        ok &= check('gate skips report without volt', okb is True and why['report'] == 'smooth_front_20261209T155810.json', why)
        mk('smooth_front_20261209T160600.json', 11.95, status='reached', age=60)
        ok &= check('gate 11.95 → A only', G.battery_gate(d)[0] is False)
        mk('smooth_front_20261209T160700.json', 12.0, status='reached', age=30)
        ok &= check('gate 12.00 → B ok', G.battery_gate(d)[0] is True)
        mk('smooth_front_20261209T160800.json', None, raw='{bad', age=10)
        ok &= check('gate skips unreadable', G.battery_gate(d)[0] is True)
    with tempfile.TemporaryDirectory() as d:
        q = Path(d) / 'smooth_front_20261209T150000.json'
        q.write_text(json.dumps(dict(status='reached', battery_v_opencr=[dict(volt=12.5)])))
        os.utime(q, (_t.time() - 41 * 60,) * 2)
        ok &= check('gate older than 40 min → A only', G.battery_gate(d)[0] is False, G.battery_gate(d))
        q2 = Path(d) / 'smooth_front_20261209T150100.json'
        q2.write_text(json.dumps(dict(status='reached', battery_v_opencr=[dict(volt=99.0)])))
        ok &= check('gate implausible volt → A only', G.battery_gate(d)[0] is False, G.battery_gate(d))
    # 5) 감시 정지: 중간에 alarm → Stop, 그 뒤 명령 없음
    io = FakeIO(alarm_at=3.0)
    rec = dict(A=[], B=[])
    try:
        G.run_session(io, script(['70'] * 40), lambda s: None, rec, lambda: None, part='A')
        ok &= check('alarm stops', False)
    except G.Stop:
        ok &= check('alarm stops', True)
        ok &= check('no command after alarm', len(io.sent) >= 1 and all(t < 3.0 for t in io.sent_t), io.sent_t[-3:])
    # 5b) --open: 닫힌 그리퍼를 .018로
    io = FakeIO(g0=-0.0101)
    r = G.open_only(io, lambda s: None)
    ok &= check('open_only', io.sent == [0.018] and r > 0.0175, (io.sent, r))
    # 6) 요약
    rec = dict(A=[dict(i=1, dir='close', cmd=0.018, g=0.0179, tip_mm=70.0, root_mm=60.0),
                  dict(i=2, dir='close', cmd=0.010, g=0.0099, tip_mm=55.0, root_mm=46.0),
                  dict(i=3, dir='open', cmd=0.010, g=0.0101, tip_mm=55.6, root_mm=46.4)],
               B=[dict(name='cyl30', width_mm=30.0, pos='가운데', result='contact', g_stop=0.0035, g_2s=0.0034,
                       now_line_gap_mm=30.6, held_g3=True, caliper_mm=30.2)])
    s = G.summarize(rec)
    ok &= check('summary fit', s['tip_mm'] and s['tip_mm']['n'] == 3 and 'fit_tip_gap_mm' in s['B'][0], s)
    ok &= check('summary hysteresis', s['tip_mm']['close_minus_open_mm'] == {0.01: -0.6}, s['tip_mm'].get('close_minus_open_mm'))
    # 6b) Lv3 MEAS-GRIP-01 (3): 답한 시각 g 기록 — Settle 결함(이동 중 .7 s 멈칫을 settled로 판정) 재현
    class PausingIO(FakeIO):
        def send(self, v, dur):
            super().send(v, dur); self.t_send = self.t
        def sleep(self, s):
            n = max(1, int(round(s / 0.01)))
            for _ in range(n):
                if getattr(self, 't_send', None) is not None and self.t_send + 0.15 <= self.t < self.t_send + 1.3:
                    self.t += 0.01          # 멈칫: 위치 그대로
                else:
                    FakeIO.sleep(self, 0.01)
    io = PausingIO(); rec = dict(A=[], B=[])
    def slow_ask(answers):
        it = iter(answers)
        def ask(prompt):
            io.sleep(3.0)                    # 사람이 재는 동안 그리퍼가 마저 감
            return next(it)
        return ask
    G.run_session(io, slow_ask(['65', '49', '58', '41', 'q']), lambda s: None, rec, lambda: None, part='A')
    A = rec['A']
    # A 1번(.018)은 시작 위치와 같아 움직임 없음 → 결함 없음, 2번(.018→.014)은 멈칫 중 settled
    ok &= check('answer-g: Settle 결함 재현(움직인 점만 기록 g가 명령과 다름)', len(A) == 2 and abs(A[0]['g'] - A[0]['cmd']) < 0.0003 and abs(A[1]['g'] - A[1]['cmd']) > 0.0005, A)
    ok &= check('answer-g: 답한 시각 g는 명령값, 움직인 점만 결함 표시', all(abs(r['g_tip_answer'] - r['cmd']) < 0.0003 and abs(r['g_root_answer'] - r['cmd']) < 0.0003 for r in A)
                and [r['settle_mismatch'] for r in A] == [False, True], A)
    s2 = G.summarize(rec)
    ok &= check('answer-g: 요약 적합은 답한 시각 g 사용', [d['g'] for d in s2['tip_mm']['now_line_diff_mm']] == [round(r['g_tip_answer'], 4) for r in A], s2['tip_mm'])
    io = FakeIO(); rec = dict(A=[], B=[])
    G.run_session(io, slow_ask(['70', '52', 'q']), lambda s: None, rec, lambda: None, part='A')
    ok &= check('answer-g: 멈칫 없으면 결함 표시 없음', len(rec['A']) == 1 and rec['A'][0]['settle_mismatch'] is False, rec['A'])
    old = dict(A=[dict(i=1, dir='close', cmd=0.01, g=0.0101, settle='settled', tip_mm=58.0, root_mm=41.0),
                  dict(i=2, dir='close', cmd=0.002, g=0.002, settle='settled', tip_mm=41.0, root_mm=24.0)], B=[])
    ok &= check('answer-g: 옛 기록(g만)도 요약 가능', G.summarize(old)['tip_mm']['n'] == 2)
    # 7) 보내는 토픽은 그리퍼 하나뿐(소스 검사)
    src = (Path(G.__file__)).read_text()
    pubs = [l for l in src.splitlines() if 'create_publisher' in l]
    ok &= check('only gripper publisher', len(pubs) == 1 and '/gripper_controller/joint_trajectory' in pubs[0], pubs)
    ok &= check('no arm/wheel topics', '/arm_controller' not in src and '/robot_task' not in src and '/cmd_vel' not in src)
    print('ALL PASS' if ok else 'SOME FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
