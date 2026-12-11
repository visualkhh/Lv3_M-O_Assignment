#!/usr/bin/env python3
"""팔 감시(구독만, 명령 0). 촬영 launch를 켠 뒤 끝날 때까지 PC에서 계속 돌린다.

/joint_states가 1 s 끊기거나 팔이 처지거나 전류·전압이 이상하면 소리와 큰 글씨로 알린다.
값이 1 s 넘게 안 오면(stale) "값이 안 온다"만 알리고, 끊기기 전 마지막 전류·각도로 과전류·처짐을 판정하지 않는다
(12-09 18:42 통신 끊김 뒤 마지막 j4 9167 mA를 현재 전류처럼 경보한 결함, Lv3 권고). 과전류 시간은 받은 값끼리 잰다.
전압(/dynamic_joint_states)도 따로 나이를 재서 1 s 넘게 안 오면 저전압 판정 대신 "전압 값이 안 옴"을 알린다(Lv3 V1).
전압은 /dynamic_joint_states에 voltage가 있을 때만 기록한다. 지금 launch에는 없다(12-09 MEAS-GRIP·12-11 13시 미션 모두
volt null: 드라이버는 battery/voltage를 내보내지만 joint_state_broadcaster가 URDF 관절만 싣는다) → 화면에 '전압 감시 안 됨'.

처짐 판정(12-11 Codex 감사 H, 「VLA 261211 1」): 예전에는 처음 받은 자세와 비교해 의도한 보기·집기·운반 이동에도
'움직였습니다·받치세요' 경보가 났다(13시 미션 표본 32 %). 이제 /arm_controller/controller_state의 명령(reference)과
실제(feedback)를 비교한다.
  - 명령이 SETTLE_S 동안 안 바뀐 뒤 |명령−실제| > CMD_SAG_RAD 인 관절만 경보(움직이는 중에는 처짐 판정 안 함).
    CMD_SAG_RAD .10 rad 근거: 12-10~12-11 실행 861번 팔 이동의 도착 오차 중앙 .035·p99 .066·최대 .069 rad(들기·운반 짐).
  - controller_state가 처음부터 없으면 예전처럼 시작 자세와 비교(SAG_RAD .05) — ROS로 팔을 움직일 수 없는 상태라 어떤 움직임도 의도 아님.
  - controller_state가 끊겼는데 /joint_states는 오면 '팔 컨트롤러 상태 안 옴'을 알리고 마지막 명령과 비교(CMD_SAG_RAD).
실행: python3 arm_watch.py [--out 폴더]   끝내기: Ctrl+C
"""
import argparse
import json
import math
import struct
import subprocess
import time
import wave
from pathlib import Path

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
LOST_S, SAG_RAD, CUR_MA, CUR_S, LOW_V = 1.0, 0.05, 900.0, 2.0, 11.5
CMD_SAG_RAD, SETTLE_S, REF_SAME = 0.10, 1.0, 1e-4


class Watch:
    """판정만(ROS 없음). 시작 자세 = 처음 받은 값(컨트롤러 명령이 없을 때만 씀)."""

    def __init__(self, hold_limit=0.0):   # 0 = 끔(사용자 12-09·12-10: 편 팔 시간 제한 없음)
        self.hold_limit, self.t0, self.last, self.start, self.pos, self.over, self.volt = hold_limit, None, None, None, None, None, None
        self.cur, self.volt_t = None, None
        self.ref, self.fb, self.ref_t, self.ref_change_t = None, None, None, None

    def update(self, t, pos, cur, volt=None):
        if self.t0 is None:
            self.t0, self.start = t, list(pos)
        self.last, self.pos, self.cur = t, list(pos), list(cur)
        if volt is not None:
            self.update_volt(t, volt)
        hot = any(math.isfinite(c) and abs(c) > CUR_MA for c in cur)
        self.over = (self.over if self.over is not None else t) if hot else None

    def update_ref(self, t, ref, fb):
        """arm_controller/controller_state: ref = 명령(reference), fb = 실제(feedback), ARM 순서."""
        if self.ref is None or any(abs(a - b) > REF_SAME for a, b in zip(ref, self.ref)):
            self.ref_change_t = t
        self.ref, self.fb, self.ref_t = list(ref), list(fb), t

    def update_volt(self, t, volt):
        self.volt, self.volt_t = volt, t

    def volt_age(self, t):
        return None if self.volt_t is None else t - self.volt_t

    def basis(self, t):
        """처짐 판정 기준: 'command'(명령 신선) · 'last_command'(명령 끊김) · 'start'(명령 한 번도 없음)."""
        if self.ref is None:
            return 'start'
        return 'command' if t - self.ref_t <= LOST_S else 'last_command'

    def sag(self, t):
        b = self.basis(t)
        out = []
        if b == 'start':
            for n, a, s in zip(ARM, self.pos, self.start):
                if abs(a - s) > SAG_RAD:
                    out.append(f'{n}이 시작보다 {math.degrees(a - s):+.1f}° 움직였습니다(팔 컨트롤러 명령 없음 — 시작 자세 기준)')
            return out
        if b == 'command':
            settled = t - self.ref_change_t
            if settled < SETTLE_S:
                return []                 # 명령대로 움직이는 중: 처짐 판정 안 함
            for n, r, f in zip(ARM, self.ref, self.fb):
                if abs(f - r) > CMD_SAG_RAD:
                    out.append(f'{n}이 명령보다 {math.degrees(f - r):+.1f}° 벗어났습니다(명령 멈춘 지 {settled:.0f} s)')
            return out
        out.append(f'팔 컨트롤러 상태가 {t - self.ref_t:.1f} s째 안 옵니다(컨트롤러 멈춤 의심, /joint_states는 옴)')
        for n, r, a in zip(ARM, self.ref, self.pos):
            if abs(a - r) > CMD_SAG_RAD:
                out.append(f'{n}이 마지막 명령보다 {math.degrees(a - r):+.1f}° 벗어났습니다')
        return out

    def check(self, t):
        if self.last is None:
            return []
        out = []
        if t - self.last > LOST_S:       # stale: last values are from before the loss, judge nothing else from them
            cur = ' '.join('?' if not math.isfinite(c) else f'{c:.0f}' for c in self.cur or [])
            return [f'모터 값이 {t - self.last:.1f} s째 안 옵니다 (통신 끊김 의심, 마지막 전류 {cur} mA는 끊기기 전 값 — 현재값 아님)']
        out.extend(self.sag(t))
        if self.over is not None and self.last - self.over >= CUR_S:      # measured between received samples
            out.append(f'전류가 {CUR_MA:.0f} mA를 {self.last - self.over:.0f} s째 넘습니다')
        if self.volt is not None and t - self.volt_t > LOST_S:      # stale voltage: no low-voltage judgement from it
            out.append(f'전압 값이 {t - self.volt_t:.1f} s째 안 옵니다(마지막 {self.volt:.2f} V는 현재값 아님)')
        elif self.volt is not None and self.volt < LOW_V:
            out.append(f'전압이 낮습니다({self.volt:.2f} V)')
        if not out and self.hold_limit > 0 and t - self.t0 > self.hold_limit:   # 접기 명령은 Lv3 금지라 '접으세요'라고 하지 않음
            out.append(f'팔을 편 지 {(t - self.t0) / 60:.0f}분(--hold-limit {self.hold_limit:.0f} s 넘음)')
        return out


def make_beep(path, hz=1000, sec=1.5, rate=16000):
    """경보음(0.15 s 켜고 0.1 s 끔) wav 파일."""
    with wave.open(str(path), 'wb') as f:
        f.setnchannels(1); f.setsampwidth(2); f.setframerate(rate)
        f.writeframes(b''.join(struct.pack('<h', int(24000 * math.sin(2 * math.pi * hz * i / rate)) if (i / rate) % .25 < .15 else 0)
                               for i in range(int(sec * rate))))


def volt_text(w, now):
    va = w.volt_age(now)
    if va is None:
        return '전압 감시 안 됨(ROS에 전압 값 없음 — 저전압 경보 없음은 전압 정상의 근거 아님)'
    if va > LOST_S:
        return f'전압 값이 {va:.1f} s째 안 옵니다(마지막 {w.volt:.2f} V는 현재값 아님)'
    return f'{w.volt:.2f} V'


def basis_text(w, now):
    return {'command': '처짐 기준 명령', 'last_command': '처짐 기준 마지막 명령(컨트롤러 상태 끊김)',
            'start': '처짐 기준 시작 자세(컨트롤러 명령 없음)'}[w.basis(now)]


def find_voltage(m):
    for name, iv in zip(m.joint_names, m.interface_values):
        for k, v in zip(iv.interface_names, iv.values):
            if 'voltage' in k.lower() and math.isfinite(v):
                return float(v)
    return None


def pick_arm(names, values):
    """controller_state의 joint_names 순서를 ARM 순서로. 빠진 관절이 있으면 None."""
    d = dict(zip(names, values))
    return [float(d[n]) for n in ARM] if all(n in d for n in ARM) else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=str(Path(__file__).resolve().parents[2] / 'artifacts/arm_watch'))
    ap.add_argument('--hold-limit', type=float, default=0.0, help='팔을 편 시간 알림(초). 기본 0 = 끔(편 팔 시간 제한 없음, 사용자 12-10)')
    ap.add_argument('--seconds', type=float, default=0.0, help='시험용: 이 시간 뒤 끝냄')
    a = ap.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
    rclpy.init()
    node = rclpy.create_node('arm_watch')
    w, S = Watch(a.hold_limit), dict(cur=[float('nan')] * 4, n=0, n_ref=0)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    wav = out / 'beep.wav'; make_beep(wav)
    f = open(out / time.strftime('watch_%Y%m%d_%H%M%S.jsonl'), 'w')

    def on_js(m):
        d = dict(zip(m.name, m.position)); e = dict(zip(m.name, m.effort)) if m.effort else {}
        if all(n in d for n in ARM):
            S['cur'] = [float(e.get(n, float('nan'))) for n in ARM]; S['n'] += 1
            w.update(time.monotonic(), [d[n] for n in ARM], S['cur'])

    def on_ref(m):
        ref = pick_arm(m.joint_names, m.reference.positions)
        fb = pick_arm(m.joint_names, m.feedback.positions)
        if ref is not None and fb is not None:
            S['n_ref'] += 1
            w.update_ref(time.monotonic(), ref, fb)

    def on_dyn(m):
        v = find_voltage(m)
        if v is not None:
            w.update_volt(time.monotonic(), v)

    node.create_subscription(JointState, '/joint_states', on_js, qos_profile_sensor_data)
    node.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', on_ref, qos_profile_sensor_data)
    node.create_subscription(DynamicJointState, '/dynamic_joint_states', on_dyn, qos_profile_sensor_data)
    print('팔 감시 시작 — 끝날 때까지 켜 두세요. 기록:', f.name, flush=True)
    print(f'  처짐: 명령이 {SETTLE_S:.0f} s 멈춘 뒤 명령과 {math.degrees(CMD_SAG_RAD):.1f}°({CMD_SAG_RAD} rad) 넘게 다르면 경보 '
          f'(움직이는 중에는 처짐 판정 안 함). 전압 값이 ROS에 없으면 저전압 감시 안 됨.', flush=True)
    t_start, t_rec, t_show, t_snd, snd = time.monotonic(), 0.0, 0.0, 0.0, None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            bad = w.check(now)
            if now - t_rec >= 0.2:
                t_rec = now
                va = w.volt_age(now)
                err = None if w.ref is None or w.fb is None else [round(x - y, 4) for x, y in zip(w.fb, w.ref)]
                f.write(json.dumps(dict(t=round(time.time(), 3), pos=w.pos, ma=S['cur'], volt=w.volt, n=S['n'],
                                        age=None if w.last is None else round(now - w.last, 3),
                                        volt_age=None if va is None else round(va, 3), volt_available=va is not None,
                                        basis=w.basis(now) if w.last is not None else None, ref=w.ref, err=err, n_ref=S['n_ref'],
                                        ref_age=None if w.ref_t is None else round(now - w.ref_t, 3),
                                        settled_s=None if w.ref_change_t is None else round(now - w.ref_change_t, 2),
                                        alarm=bad)) + '\n'); f.flush()
            if bad and now - t_snd > 2.0:
                t_snd = now
                print('\a\033[1;41;97m\n' + '!' * 60 + '\n  ' + '\n  '.join(bad) + '\n  팔을 아래에서 손으로 받치세요\n' + '!' * 60 + '\033[0m', flush=True)
                if snd is None or snd.poll() is not None:
                    try:
                        snd = subprocess.Popen(['aplay', '-q', str(wav)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    except OSError:
                        snd = None      # 소리를 못 내면 화면 글씨만
            elif not bad and now - t_show > 5.0:
                t_show = now
                print('아직 /joint_states 없음 — launch 대기' if w.last is None else
                      f'정상 {now - w.t0:4.0f} s  전류 ' + ' '.join(f'{c:.0f}' for c in S['cur']) + ' mA  ' +
                      basis_text(w, now) + '  ' + volt_text(w, now), flush=True)
            if a.seconds and now - t_start > a.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        f.close()


if __name__ == '__main__':
    main()
