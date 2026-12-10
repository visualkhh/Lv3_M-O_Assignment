#!/usr/bin/env python3
"""[12-09] 그리퍼 간격 ↔ 관절값 대응 측정 (Pi에서 실행, 집기용 launch가 떠 있고 팔이 정면/B 자세일 때).

보내는 명령: /gripper_controller/joint_trajectory 하나뿐(값은 [-0.010, 0.018] 안으로 자름). 팔·바퀴 명령 0.
A. 빈 그리퍼: 관절값 8점을 닫는 쪽(.018→−.010) → 여는 쪽(−.006→.018)으로 보낸다. 점마다 멈춘 뒤
   사람이 캘리퍼스로 잰 손끝·뿌리 간격(mm)을 입력한다.
B. 물체 끼우고 닫기: 사람이 '이름 폭mm 위치'를 입력하고 물체를 손가락 사이에 대고 엔터 →
   search_spin G3와 같은 닫기(목표 = 폭 −10 mm, 지금 2점 직선 환산, 위치 .4 s 정체 = 접촉 → 그 자리 hold).
   멈춘 관절값·2 s 뒤 값·환산 간격을 기록하고, 사람이 캘리퍼스 간격(선택)·밀림·눌림을 입력 → .018로 연다.
감시(배경, 10 Hz): joint_states 1 s 끊김, 팔 관절이 시작보다 .05 rad 넘게 바뀜, 팔 전류 > 850 mA 2 s 연속,
   팔 전류 > 600 mA 30 s 연속(Lv3 MEAS-GRIP-01 Q1), /dynamic_joint_states 전압 < 11.5 V(값이 있을 때만),
   (--max-min을 주면) 시작 뒤 그 분 지남. 기본은 시간 제한 없음(사용자 12-09). 경과 분은 입력 줄 앞과 1분마다 화면에 표시.
Lv3 MEAS-GRIP-01 조건(12-09):
   Q1 B는 40분 안의 펴기 보고서(smooth_front_*, status 무관)에서 실제로 읽힌 OpenCR 42 전압 ≥ 12.0 V일 때만.
      없거나 못 읽으면 A만(Lv3 12-09 완화: 12.2→12.0, status 조건 제거). 그 측정 시각·값·지난 분을 기록.
      (전압은 펴기 도구가 OpenCR 제어표 42에서 자동으로 읽은 값 — 사람 입력 없음. 사용자 12-09: 편 팔 시간 제한은 없앰)
   Q6 접촉 뒤 hold는 2 s 기록 직후 바로 연다(접촉~열기 ≤ 5 s). 같은 물체 이름은 닫기 최대 3회. 팔 전류 1 Hz 기록.
   → 그리퍼 명령을 더 보내지 않고 큰 글씨 경고, 기록 저장 후 종료 2(팔은 launch가 그대로 유지).
기록: ~/p3_demo_search/reports/gripper_map_<시각>.json (측정마다 fsync). 끝에 요약(최소제곱 직선, 지금 직선과 차).
끝나면 그리퍼는 .018(다음 launch 활성화 범위 안)에 둔다.
사용: python3 ~/p3_demo_search/gripper_map.py [--part AB|A|B]
      python3 ~/p3_demo_search/gripper_map.py --open   (멈춘 뒤 그리퍼가 닫혀 있으면 .018로 열기만)
"""
import argparse, json, math, os, sys, threading, time
from pathlib import Path

GRIP_MIN, GRIP_MAX_CMD = -0.010, 0.018          # 관절값(m). .019는 launch 활성화 거부 경계라 .018까지만
GRIP_OPEN, GRIP_CLOSED = 0.019, -0.010          # search_spin과 같은 2점 직선(사용자 12-07 손 실측)
GAP_OPEN, GAP_CLOSED = 0.0725, 0.017
A_POINTS = [0.018, 0.014, 0.010, 0.006, 0.002, -0.002, -0.006, -0.010]
FRONT_REF = [0.0, -0.27303, 1.10982, -0.80752]
B_REF = [1.333, -0.27303, 1.10982, -0.80752]
ARM_J = ['joint1', 'joint2', 'joint3', 'joint4']
LOST_S, DRIFT_RAD, CUR_MA, CUR_S, LOW_V = 1.0, 0.05, 850.0, 2.0, 11.5
SOFT_MA, SOFT_S = 600.0, 30.0                    # Lv3 Q1: 한 관절이라도 600 mA 넘는 상태 30 s 연속 → 정지
B_MIN_V = 12.0                                   # Lv3 Q1(12-09 완화): 40분 안 OpenCR 42 측정값이 이 미만이면 A만
MAX_TRIES = 3                                    # Lv3 Q6: 물체 이름당 닫기 최대
SMOOTH_REPORT_MAX_AGE_S = 40 * 60
SQUEEZE_M = 0.010
SETTLE_MISMATCH = 0.0005   # Lv3 MEAS-GRIP-01 (3): Settle 판정 g와 답한 시각 g가 이보다 다르면 결함 표시(Settle 자체는 안 고침)                                # G3: 목표 = 폭 − 10 mm
POSITIONS = ('끝', '가운데', '뿌리')


class Stop(Exception):
    """감시 정지 또는 사람이 끝냄 — 그리퍼 명령을 더 보내지 않는다."""


def clamp_grip(v):
    return min(GRIP_MAX_CMD, max(GRIP_MIN, float(v)))


def gap_to_joint(gap):
    return GRIP_CLOSED + (gap - GAP_CLOSED) / (GAP_OPEN - GAP_CLOSED) * (GRIP_OPEN - GRIP_CLOSED)


def joint_to_gap(v):
    return GAP_CLOSED + (v - GRIP_CLOSED) / (GRIP_OPEN - GRIP_CLOSED) * (GAP_OPEN - GAP_CLOSED)


def home_of(q):
    for name, ref in (('front', FRONT_REF), ('B', B_REF)):
        if max(abs(x - y) for x, y in zip(q, ref)) <= 0.15:
            return name
    return None


def parse_mm(s):
    """'' → None, 'q' → 'q', 0..90 숫자 → float, 그 밖 → ValueError."""
    s = s.strip()
    if s == '':
        return None
    if s.lower() == 'q':
        return 'q'
    v = float(s.replace('mm', ''))
    if not (0.0 <= v <= 90.0) or not math.isfinite(v):
        raise ValueError('0~90 mm만')
    return v


def parse_object(s):
    """'이름 폭mm [위치]' → (이름, 폭 m, 위치). 'q' → None."""
    t = s.split()
    if len(t) == 1 and t[0].lower() == 'q':
        return None
    if len(t) not in (2, 3):
        raise ValueError('예: cyl30 30.0 가운데')
    w = float(t[1].replace('mm', ''))
    if not (10.0 <= w <= 68.0):
        raise ValueError('폭은 10~68 mm만(.018에서 손끝 약 70 mm)')
    pos = t[2] if len(t) == 3 else '가운데'
    if pos not in POSITIONS:
        raise ValueError('위치는 끝/가운데/뿌리')
    return t[0], w / 1000.0, pos


def parse_yn(s):
    s = s.strip().lower()
    return None if s == '' else (True if s in ('y', 'yes', 'ㅛ', '네', '예') else (False if s in ('n', 'no', 'ㅜ', '아니') else 'bad'))


class Contact:
    """search_spin.grip_close_g3와 같은 판정. feed(t, g) → 'contact' | 'reached' | 'timeout' | None."""

    def __init__(self, tgt, t0, timeout=3.0):
        self.tgt, self.t0, self.timeout = tgt, t0, timeout
        self.last, self.last_t, self.moved = None, t0, False

    def feed(self, t, g):
        if self.last is None:
            self.last, self.last_t = g, t
        if abs(g - self.last) > 0.0003:
            self.last, self.last_t, self.moved = g, t, True
        elif self.moved and t - self.last_t > 0.4 and g > self.tgt + 0.002:
            return 'contact'
        if abs(g - self.tgt) < 0.0005:
            return 'reached'
        if t - self.t0 >= self.timeout:
            return 'timeout'
        return None


class Settle:
    """위치가 dwell 동안 tol 안에서 안 변하면 멈춤."""

    def __init__(self, t0, tol=0.0002, dwell=0.5, timeout=4.0):
        self.t0, self.tol, self.dwell, self.timeout = t0, tol, dwell, timeout
        self.ref, self.ref_t = None, t0

    def feed(self, t, g):
        if self.ref is None or abs(g - self.ref) > self.tol:
            self.ref, self.ref_t = g, t
        if t - self.ref_t >= self.dwell:
            return 'settled'
        if t - self.t0 >= self.timeout:
            return 'timeout'
        return None


class Watch:
    """감시 판정만(ROS 없음). update는 joint_states마다, check는 주기적으로."""

    def __init__(self, t0, max_s):
        self.t0, self.max_s = t0, max_s
        self.arm0 = None; self.last = None; self.hot_since = None; self.soft_since = None; self.volt = None
        self.peak = [0.0] * 4; self.volt_min = None

    def update(self, t, arm, ma):
        if self.arm0 is None:
            self.arm0 = list(arm)
        self.last, self.arm = t, list(arm)
        ok = [c for c in ma if c is not None and math.isfinite(c)]
        for i, c in enumerate(ma):
            if c is not None and math.isfinite(c):
                self.peak[i] = max(self.peak[i], abs(c))
        hot = any(abs(c) > CUR_MA for c in ok)
        self.hot_since = (self.hot_since if self.hot_since is not None else t) if hot else None
        soft = any(abs(c) > SOFT_MA for c in ok)
        self.soft_since = (self.soft_since if self.soft_since is not None else t) if soft else None

    def set_volt(self, v):
        if v is not None and math.isfinite(v):
            self.volt = v
            self.volt_min = v if self.volt_min is None else min(self.volt_min, v)

    def check(self, t):
        out = []
        if self.last is None or t - self.last > LOST_S:
            out.append(f'joint_states {LOST_S:.0f} s 넘게 끊김')
        elif max(abs(x - y) for x, y in zip(self.arm, self.arm0)) > DRIFT_RAD:
            out.append(f'팔 관절이 시작보다 {DRIFT_RAD} rad 넘게 바뀜(처짐?)')
        if self.hot_since is not None and t - self.hot_since >= CUR_S:
            out.append(f'팔 전류 > {CUR_MA:.0f} mA가 {CUR_S:.0f} s 넘게 계속')
        if self.soft_since is not None and t - self.soft_since >= SOFT_S:
            out.append(f'팔 전류 > {SOFT_MA:.0f} mA가 {SOFT_S:.0f} s 넘게 계속')
        if self.volt is not None and self.volt < LOW_V:
            out.append(f'배터리 {self.volt:.2f} V < {LOW_V} V')
        if self.max_s and t - self.t0 > self.max_s:
            out.append(f'시작 뒤 {self.max_s / 60:.0f}분 지남(--max-min)')
        return out


def fit_line(xs, ys):
    """최소제곱 y = a·x + b, 잔차 최대(mm 단위 y면 mm)."""
    n = len(xs)
    if n < 2:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 0:
        return None
    a = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    b = my - a * mx
    res = [y - (a * x + b) for x, y in zip(xs, ys)]
    return dict(a_mm_per_m=round(a, 3), b_mm=round(b, 3), n=n, max_abs_resid_mm=round(max(abs(r) for r in res), 2))


def summarize(rec):
    A = [r for r in rec['A'] if r.get('g') is not None]
    out = {}
    for key in ('tip_mm', 'root_mm'):
        gk = 'g_tip_answer' if key == 'tip_mm' else 'g_root_answer'   # Lv3 (3): 답한 시각 g 우선(없는 옛 기록은 g)
        pts = [(r.get(gk, r['g']), r[key]) for r in A if r.get(key) is not None]
        f = fit_line([p[0] for p in pts], [p[1] for p in pts])
        if f:
            f['now_line_diff_mm'] = [dict(g=round(g, 4), measured=y, now_line=round(joint_to_gap(g) * 1000, 1),
                                          diff=round(y - joint_to_gap(g) * 1000, 1)) for g, y in pts]
            hyst = {}
            for r in A:
                if r.get(key) is not None:
                    hyst.setdefault(round(r['cmd'], 4), {})[r['dir']] = r[key]
            f['close_minus_open_mm'] = {k: round(v['close'] - v['open'], 1) for k, v in sorted(hyst.items())
                                        if 'close' in v and 'open' in v}
        out[key] = f
    tip = out.get('tip_mm')
    rows = []
    for r in rec['B']:
        row = dict(name=r['name'], width_mm=r['width_mm'], pos=r['pos'], result=r['result'], g_stop=r['g_stop'],
                   g_2s=r['g_2s'], now_line_gap_mm=r['now_line_gap_mm'], held_g3=r['held_g3'], caliper_mm=r.get('caliper_mm'))
        if tip and r['g_stop'] is not None:
            row['fit_tip_gap_mm'] = round(tip['a_mm_per_m'] * r['g_stop'] + tip['b_mm'], 1)
        rows.append(row)
    out['B'] = rows
    return out


def battery_gate(reports_dir, now=None):
    """Lv3 Q1(12-09 완화): 40분 안의 smooth_front_*.json 중 OpenCR 42 전압이 실제로 읽힌 가장 최근 것(status 무관).
    → (B 허용 여부, 전압 또는 None, 근거 dict). 없거나 못 읽으면 B 불허(fail-closed)."""
    now = time.time() if now is None else now
    cand = sorted(Path(reports_dir).glob('smooth_front_*.json'), key=lambda q: q.stat().st_mtime, reverse=True)
    why = dict(why='40분 안에 OpenCR 전압이 읽힌 펴기 보고서 없음', min_v=B_MIN_V)
    for q in cand:
        age = now - q.stat().st_mtime
        if age > SMOOTH_REPORT_MAX_AGE_S:
            break
        try:
            d = json.loads(q.read_text())
            v = float(d['battery_v_opencr'][0]['volt'])
        except Exception:  # noqa: BLE001 — 전압이 없는 보고서는 건너뜀
            continue
        if not (9.0 <= v <= 13.0) or not math.isfinite(v):
            continue
        why = dict(why=f'{q.name} OpenCR {v:.2f} V', report=q.name, status=d.get('status'), volt=v, min_v=B_MIN_V,
                   measured_at=time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(q.stat().st_mtime)), age_min=round(age / 60, 1))
        return v >= B_MIN_V, v, why
    return False, None, why


def write_synced(path, text):
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text); f.flush(); os.fsync(f.fileno())
    fd = os.open(str(Path(path).parent), os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def run_session(io, ask, say, rec, save, part='AB'):
    """io: send(v) · state() → dict(t, g, arm_logical, alarm) · sleep(s). ask(prompt) → str. 예외 Stop이면 그 자리."""

    def guard():
        st = io.state()
        if st['alarm']:
            raise Stop('감시: ' + ' / '.join(st['alarm']))
        return st

    def move(v, label):
        v = clamp_grip(v)
        guard(); io.send(v, 1.0)
        st = io.state(); s = Settle(st['t'])
        while True:
            io.sleep(0.05); st = guard()
            r = s.feed(st['t'], st['g'])
            if r:
                break
        gs = []
        for _ in range(10):
            io.sleep(0.05); gs.append(guard()['g'])
        g = sum(gs) / len(gs)
        say(f'  그리퍼 {label}: 명령 {v:+.4f} → 현재 {g:+.4f} ({r}), 지금 직선 환산 {joint_to_gap(g) * 1000:.1f} mm')
        return v, g, r

    def ask_mm(prompt):
        while True:
            s = ask(prompt)
            try:
                return parse_mm(s)
            except ValueError as e:
                say(f'    다시 입력({e}). 숫자 mm, 엔터=건너뜀, q=이 단계 끝')

    if 'A' in part:
        say('\n=== A. 빈 그리퍼 (손가락 사이에 아무것도 없게) — 점마다 캘리퍼스로 손끝·뿌리 안쪽 간격(mm) 입력 ===')
        seq = [(v, 'close') for v in A_POINTS] + [(v, 'open') for v in reversed(A_POINTS[:-1])]
        move(GRIP_MAX_CMD, '시작(열기)')
        for i, (v, d) in enumerate(seq, 1):
            cmd, g, r = move(v, f'A {i}/{len(seq)} {"닫는 쪽" if d == "close" else "여는 쪽"}')
            tip = ask_mm('    손끝 간격 mm (엔터=건너뜀, q=A 끝): ')
            g_tip = guard()['g']          # Lv3 MEAS-GRIP-01 (3): 답한 시각의 g(Settle 결함 대비)
            if tip == 'q':
                break
            root = ask_mm('    뿌리 간격 mm (엔터=건너뜀, q=A 끝): ')
            g_root = guard()['g']
            mism = abs(g_tip - g) > SETTLE_MISMATCH
            if mism:   # 알려진 결함: Settle이 이동 중 멈칫을 settled로 판정 → 기록·요약은 답한 시각 g를 씀
                say(f'    주의: 기록 g {g:+.5f}와 답한 시각 g {g_tip:+.5f}가 다름(Settle 결함) → 답한 시각 값을 씁니다')
            rec['A'].append(dict(i=i, dir=d, cmd=cmd, g=round(g, 5), settle=r, tip_mm=tip if tip != 'q' else None,
                                 root_mm=root if root != 'q' else None, t=time.strftime('%H:%M:%S'),
                                 g_tip_answer=round(g_tip, 5), g_root_answer=round(g_root, 5), settle_mismatch=mism))
            save()
            if root == 'q':
                break
    if 'B' in part:
        say('\n=== B. 물체 끼우고 닫기 (search_spin 집기와 같은 닫기: 폭 −10 mm 목표, 멈추면 그 자리 유지) ===')
        say('  입력 예: cyl30 30.0 가운데 / cube60 60 끝 / coke 50.5 뿌리 (위치 생략=가운데), q=끝')
        n = 0; tries = {}
        while True:
            move(GRIP_MAX_CMD, '열기')
            while True:
                try:
                    obj = parse_object(ask('  물체 이름 폭mm 위치: '))
                    break
                except ValueError as e:
                    say(f'    다시 입력({e})')
            if obj is None:
                break
            name, w, pos = obj
            if tries.get(name, 0) >= MAX_TRIES:
                say(f'    {name}은(는) 이미 {MAX_TRIES}회 닫았음(Lv3 Q6) → 다른 물체 또는 q')
                continue
            tries[name] = tries.get(name, 0) + 1
            ask(f'  {name}({tries[name]}/{MAX_TRIES}회)을(를) 손가락 사이 「{pos}」에 대세요. 손가락은 패드 사이에 넣지 말고 물체 끝을 잡고'
                f'(열릴 때까지 놓지 말 것), 준비되면 엔터 → 1초 뒤 닫음: ')
            io.sleep(1.0); guard()
            tgt = clamp_grip(max(GRIP_CLOSED, gap_to_joint(w - SQUEEZE_M)))
            say(f'  닫기: 목표 간격 {joint_to_gap(tgt) * 1000:.1f} mm (관절 {tgt:+.4f}), 2.0 s')
            st = guard(); io.send(tgt, 2.0); c = Contact(tgt, st['t'])
            while True:
                io.sleep(0.05); st = guard()
                res = c.feed(st['t'], st['g'])
                if res:
                    break
            g_stop = st['g']
            if res == 'contact':
                io.send(clamp_grip(g_stop), 0.2)          # G3: 접촉하면 지금 위치를 목표로(더 조이지 않음)
            t_c = st['t']
            io.sleep(2.0); g2 = guard()['g']
            move(GRIP_MAX_CMD, '열기(Lv3 Q6: 기록 직후)')         # 접촉 hold는 2 s 기록 직후 끝
            hold_s = io.state()['t'] - t_c
            gap = joint_to_gap(g_stop)
            held = res == 'contact' and w - 0.006 <= gap <= w + 0.002
            say(f'  결과 {res}: 멈춘 값 {g_stop:+.4f} → 2 s 뒤 {g2:+.4f}, 지금 직선 환산 {gap * 1000:.1f} mm, '
                f'G3 잡음 판정 {"잡음" if held else "잡음 아님"} (닫힘 유지 {hold_s:.1f} s)')
            slip = parse_yn(ask('    닫을 때 물체가 손끝 쪽으로 밀렸나요? y/n (엔터=모름): '))
            dent = parse_yn(ask('    물체가 눌리거나 자국이 났나요? y/n (엔터=모름): '))
            cal = ask_mm('    눌렸으면 그 자리 폭을 캘리퍼스로 mm (엔터=없음/건너뜀): ') if dent else None
            n += 1
            rec['B'].append(dict(i=n, name=name, width_mm=round(w * 1000, 1), pos=pos, tgt=round(tgt, 5), result=res,
                                 g_stop=round(g_stop, 5), g_2s=round(g2, 5), now_line_gap_mm=round(gap * 1000, 1), held_g3=held,
                                 caliper_mm=cal if cal != 'q' else None, slip=slip, dent=dent, hold_s=round(hold_s, 2),
                                 t=time.strftime('%H:%M:%S')))
            save()
            ask('  물체를 빼고 엔터: ')
    v, g, _ = move(GRIP_MAX_CMD, '끝(.018, 다음 launch 범위 안)')
    rec['end_g'] = round(g, 5)


def open_only(io, say):
    """멈춘 뒤 그리퍼가 닫혀 있으면 .018로 여는 것만(다음 launch 활성화 범위용)."""
    st = io.state()
    if st['alarm']:
        raise Stop('감시: ' + ' / '.join(st['alarm']))
    io.send(GRIP_MAX_CMD, 1.5)
    s = Settle(io.state()['t'])
    while True:
        io.sleep(0.05); st = io.state()
        if s.feed(st['t'], st['g']):
            break
    say(f'그리퍼 .018 명령 → 현재 {st["g"]:+.4f}')
    return st['g']


class RosIO:
    """배경 스레드에서 rclpy를 돌리고, 감시(Watch)를 10 Hz로 확인한다. send는 그리퍼 궤적 하나만."""

    def __init__(self, max_s):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration as DurMsg
        self.JT, self.JTP, self.Dur = JointTrajectory, JointTrajectoryPoint, DurMsg
        rclpy.init()
        self.rclpy = rclpy
        self.node = Node('gripper_map')
        self.pub = self.node.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        poses = json.load(open(os.path.expanduser('~/arm_poses.json')))
        self.off = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
        self.lock = threading.Lock()
        self.g = None; self.arm = None; self.alarm = []; self.effort_ok = False; self.volt_seen = False
        self.watch = Watch(time.monotonic(), max_s)
        self.trace = []; self._last_trace = 0.0
        self.t_start = time.monotonic(); self.max_s = max_s; self._last_min = 0
        self.node.create_subscription(JointState, '/joint_states', self._on_js, qos_profile_sensor_data)
        try:
            from control_msgs.msg import DynamicJointState
            self.node.create_subscription(DynamicJointState, '/dynamic_joint_states', self._on_dyn, qos_profile_sensor_data)
        except ImportError:
            pass
        self.node.create_timer(0.1, self._on_timer)
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()

    def _on_js(self, m):
        d = dict(zip(m.name, m.position))
        if 'gripper_left_joint' not in d or not all(j in d for j in ARM_J):
            return
        e = dict(zip(m.name, m.effort)) if len(m.effort) == len(m.name) else {}
        ma = [e.get(j) for j in ARM_J]
        t = time.monotonic()
        with self.lock:
            self.g = float(d['gripper_left_joint'])
            self.arm = [d[j] - o for j, o in zip(ARM_J, self.off)]
            if all(x is not None and math.isfinite(x) for x in ma):
                self.effort_ok = True
            self.watch.update(t, self.arm, ma)
            if t - self._last_trace >= 1.0:
                self._last_trace = t
                self.trace.append(dict(t=round(t, 2), g=round(self.g, 5), arm=[round(x, 4) for x in self.arm],
                                       ma=[None if x is None else round(x) for x in ma], volt=self.watch.volt))

    def _on_dyn(self, m):
        for name, iv in zip(m.joint_names, m.interface_values):
            for k, v in zip(iv.interface_names, iv.values):
                if 'voltage' in k.lower() and math.isfinite(v):
                    with self.lock:
                        self.watch.set_volt(float(v)); self.volt_seen = True
                    return

    def elapsed_min(self):
        return (time.monotonic() - self.t_start) / 60.0

    def _on_timer(self):
        m = int(self.elapsed_min())
        if m > self._last_min:
            self._last_min = m
            print(f'\n  … 경과 {m}분', flush=True)
        with self.lock:
            bad = self.watch.check(time.monotonic())
            if bad and not self.alarm:
                self.alarm = bad
                print('\a\033[1;41;97m\n' + '!' * 60 + '\n  ' + '\n  '.join(bad) +
                      '\n  그리퍼 명령을 멈춥니다. 팔 아래를 손으로 받치고, 명령서의 「멈췄을 때」를 따르세요\n' + '!' * 60 + '\033[0m', flush=True)

    def send(self, v, dur):
        p = self.JTP(positions=[clamp_grip(v)], velocities=[0.0], time_from_start=self.Dur(sec=int(dur), nanosec=int((dur - int(dur)) * 1e9)))
        self.pub.publish(self.JT(joint_names=['gripper_left_joint'], points=[p]))

    def state(self):
        with self.lock:
            return dict(t=time.monotonic(), g=self.g, arm=self.arm, alarm=list(self.alarm))

    def sleep(self, s):
        time.sleep(s)

    def close(self):
        try:
            self.ex.shutdown(); self.node.destroy_node(); self.rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--part', default='AB', choices=['AB', 'A', 'B'])
    ap.add_argument('--open', action='store_true', help='그리퍼를 .018로 여는 것만(멈춘 뒤 닫혀 있을 때)')
    ap.add_argument('--max-min', type=float, default=0.0, help='0(기본)=시간 제한 없음(사용자 12-09). 주면 그 분 지나 멈춤')
    a = ap.parse_args(argv)
    if a.max_min < 0:
        print('--max-min ≥ 0'); return 3
    out = Path.home() / 'p3_demo_search' / 'reports'; out.mkdir(parents=True, exist_ok=True)
    path = out / time.strftime('gripper_map_%Y%m%dT%H%M%S.json')
    io = RosIO(a.max_min * 60)
    rec = dict(tool='gripper_map', sha_note='sha256sum ~/p3_demo_search/gripper_map.py', started=time.strftime('%Y-%m-%dT%H:%M:%S'),
               part=a.part, max_min=a.max_min, now_line=dict(joint=[GRIP_CLOSED, GRIP_OPEN], gap_mm=[GAP_CLOSED * 1000, GAP_OPEN * 1000]),
               A=[], B=[], status='started')

    def save():
        with io.lock:
            rec.update(effort_available=io.effort_ok, voltage_available=io.volt_seen, volt_min=io.watch.volt_min,
                       arm_peak_ma=[round(x) for x in io.watch.peak], trace=list(io.trace))
        write_synced(path, json.dumps(rec, indent=1, ensure_ascii=False))

    code = 0
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0 and io.state()['g'] is None:
            time.sleep(0.1)
        st = io.state()
        if st['g'] is None:
            rec['status'] = 'refused: no joint_states with gripper (launch 켜졌나?)'; code = 3
        elif home_of(st['arm']) is None:
            rec['status'] = f'refused: 팔이 정면/B 자세가 아님 {[round(x, 3) for x in st["arm"]]}'; code = 3
        else:
            rec['start_arm'] = [round(x, 4) for x in st['arm']]; rec['start_home'] = home_of(st['arm']); rec['start_g'] = round(st['g'], 5)
            print(f'시작: 팔 {rec["start_home"]} 자세, 그리퍼 {st["g"]:+.4f}. 팔·바퀴 명령 없음, 그리퍼만 움직입니다. '
                  '이상하면 Ctrl+C(그리퍼는 그 자리).', flush=True)
            part = a.part
            if 'B' in part and not a.open:
                okb, v, why = battery_gate(out)
                rec['battery_gate'] = dict(b_allowed=okb, **why)
                if not okb:
                    part = part.replace('B', '')
                    print(f'B 불가(Lv3: 40분 안 OpenCR 전압 ≥ {B_MIN_V} V 필요): {why["why"]} → ' + ('A만 합니다' if part else '할 것 없음'), flush=True)
                else:
                    print(f'B 가능: {why["why"]} (측정 {why["measured_at"]}, {why["age_min"]}분 전)', flush=True)
                rec['part'] = part
            save()
            if a.open:
                rec['part'] = 'open'; rec['end_g'] = round(open_only(io, lambda s: print(s, flush=True)), 5)
            else:
                if part:
                    run_session(io, lambda p: input(f'[경과 {io.elapsed_min():4.1f}분] ' + p),
                                lambda s: print(s, flush=True), rec, save, part)
            rec['status'] = 'done'
    except Stop as e:
        rec['status'] = f'stopped: {e}'; code = 2
    except KeyboardInterrupt:
        rec['status'] = 'stopped: Ctrl+C'; code = 2
    finally:
        rec['ended'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        try:
            rec['summary'] = summarize(rec)
        except Exception as e:  # noqa: BLE001
            rec['summary'] = f'summary failed {e!r}'
        save()
        io.close()
    s = rec['summary'] if isinstance(rec['summary'], dict) else {}
    for key in ('tip_mm', 'root_mm'):
        f = s.get(key)
        if f:
            print(f'{key}: 간격 = {f["a_mm_per_m"]:.1f}·관절 + {f["b_mm"]:.1f} mm (점 {f["n"]}, 잔차 최대 {f["max_abs_resid_mm"]} mm)')
    for r in s.get('B', []):
        print(f'B {r["name"]} {r["width_mm"]} mm {r["pos"]}: {r["result"]} 멈춘 {r["g_stop"]} 지금직선 {r["now_line_gap_mm"]} mm'
              + (f' A직선 {r["fit_tip_gap_mm"]} mm' if 'fit_tip_gap_mm' in r else '') + f' 캘리퍼스 {r["caliper_mm"]}')
    print(json.dumps(dict(status=rec['status'], report=str(path), end_g=rec.get('end_g')), ensure_ascii=False))
    if code == 2:
        print('멈춤: 팔은 launch가 그대로 유지합니다. 팔 아래를 받친 채 명령서 「멈췄을 때」를 따르세요.')
    return code


if __name__ == '__main__':
    sys.exit(main())
