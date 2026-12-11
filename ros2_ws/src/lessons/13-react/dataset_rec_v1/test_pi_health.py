#!/usr/bin/env python3
"""DATASET-REC-01 D2 pi_health 순수 시험(ROS·Pi 없음). python3 test_pi_health.py"""
import glob
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pi_health as H  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


# 1. 실제 Pi 로그(12-07 정지 시험)에서 줄 수·값을 grep과 같게 읽음
logs = sorted(glob.glob(os.path.join(ROOT, 'artifacts/orbit_real_v1/still_v2t/ros_log/ros2_control_node_*.log')))
txt = open(logs[0], encoding='utf-8', errors='replace').read() if logs else ''
n_grep = sum('Overrun detected' in ln for ln in txt.splitlines())
rows = [(float(m.group(1)), float(m.group(2)), int(m.group(3))) for m in map(H.OVERRUN_RE.search, txt.splitlines()) if m]
check('실제 Pi 로그: 정규식 줄 수 = grep 줄 수(>0)', logs and n_grep > 0 and len(rows) == n_grep, f'{len(rows)}/{n_grep}')
check('실제 Pi 로그 첫 줄 값 181.761585 ms·missed 10', rows and rows[0][1] == 181.761585 and rows[0][2] == 10, rows[:1])

# 2. 구간 요약
R = [(100.0, 140.0, 7), (101.0, 250.0, 12), (102.5, 90.0, 4), (50.0, 999.0, 49)]
s = H.summarize(R, 100.0, 103.0)
check('구간 안 3줄·최대 250·200 초과 1·missed 합 23·분당 60', s == dict(window_s=3.0, n_overrun=3, per_min=60.0, max_ms=250.0, n_over_200ms=1,
                                                                missed_cycles_sum=23), s)
e = H.summarize(R, 200.0, 210.0)
check('구간에 없으면 0번·최대 None', e['n_overrun'] == 0 and e['max_ms'] is None and e['n_over_200ms'] == 0, e)

# 3. 상태 읽기·CPU
SNAP = '---T---\n1000.5\n---LOAD---\n0.52 0.60 0.70 1/200 999\n---STAT---\ncpu  100 0 100 700 100 0 0 0 0 0\n---TOP---\ntop - x\n'
SNAP2 = '---T---\n1010.5\n---LOAD---\n1.50 0.80 0.75 2/200 1000\n---STAT---\ncpu  400 0 200 1000 200 0 0 0 0 0\n---TOP---\ntop - y\n'
a, b = H.parse_snap(SNAP), H.parse_snap(SNAP2)
check('상태 읽기: 시각·load·jiffies', a['pi_time'] == 1000.5 and a['loadavg'] == [.52, .6, .7] and a['cpu_jiffies'][:4] == [100, 0, 100, 700])
check('CPU 사용률 = (Δ전체−Δidle−Δiowait)/Δ전체', H.cpu_busy_pct(a['cpu_jiffies'], b['cpu_jiffies']) == 50.0)

LOG_CTL = ('---CTL---\n#FILE /dev/shm/ros_log/ros2_control_node_1.log\n'
           '[WARN] [1005.0] [controller_manager]: Overrun detected! The controller manager missed its desired rate of 50 Hz. The loop took 210.0 ms (missed cycles : 11).\n'
           '[WARN] [995.0] [controller_manager]: Overrun detected! The controller manager missed its desired rate of 50 Hz. The loop took 140.0 ms (missed cycles : 7).\n'
           '---LAUNCH---\n#FILE /dev/shm/ros_log/x/launch.log\n'
           '[ros2_control_node-1] [WARN] [1005.0] [controller_manager]: Overrun detected! ... The loop took 210.0 ms (missed cycles : 11).\n')
LOG_LAUNCH = '---CTL---\n---LAUNCH---\n#FILE /dev/shm/ros_log/x/launch.log\n[ros2_control_node-1] [WARN] [1006.0] [controller_manager]: Overrun detected! The controller manager missed its desired rate of 50 Hz. The loop took 150.0 ms (missed cycles : 7).\n'
LOG_NONE = '---CTL---\n---LAUNCH---\n'


def fake(seq):
    it = iter(seq)

    def run(cmd):
        v = next(it)
        if isinstance(v, Exception):
            raise v
        return v
    return run


hb = H.before(fake([SNAP]))
h = H.after(fake([SNAP2, LOG_CTL]), hb)
check('정상: ros2_control 로그만 씀(launch.log 같은 줄 두 번 안 셈)·구간 1번 210 ms·이전 같은 길이 1번 140 ms·CPU 50 %',
      h['ok'] and h['overrun_source'] == 'ros2_control_node log' and h['overrun']['n_overrun'] == 1 and h['overrun']['max_ms'] == 210.0
      and h['overrun']['n_over_200ms'] == 1 and h['overrun_before_same_length']['n_overrun'] == 1 and h['cpu_busy_pct'] == 50.0, h['overrun'])
check('한 줄 요약에 CPU·overrun·200 ms 초과·이전 값', 'CPU 50.0%' in H.one_line(h) and '200 ms 초과 1번' in H.one_line(h) and '녹화 전 같은 길이 1번' in H.one_line(h))
h = H.after(fake([SNAP2, LOG_LAUNCH]), hb)
check('ros2_control 로그 없으면 launch.log', h['ok'] and h['overrun_source'] == 'launch.log' and h['overrun']['n_overrun'] == 1)
h = H.after(fake([SNAP2, LOG_NONE]), hb)
check('로그 없음 → overrun None(0 아님)·ok false·이유', h['ok'] is False and h['overrun'] is None and '0 아님' in h['why'] and h['cpu_busy_pct'] == 50.0)
hb_bad = H.before(fake([RuntimeError('ssh rc 255')]))
h = H.after(fake([SNAP2]), hb_bad)
check('녹화 전 못 읽음 → ok false·overrun 없음', hb_bad['ok'] is False and h['ok'] is False and 'overrun' not in h and '녹화 전' in h['why'])
h = H.after(fake([RuntimeError('ssh rc 255')]), hb_bad)
check('전후 둘 다 못 읽음 → 이유에 둘 다', h['ok'] is False and '녹화 뒤' in h['why'] and '녹화 전' in h['why'], h['why'])
h = H.after(fake([RuntimeError('timeout')]), hb)
check('녹화 뒤 못 읽음 → ok false·이유', h['ok'] is False and '녹화 뒤' in h['why'])
h = H.after(fake([SNAP2, RuntimeError('x')]), hb)
check('로그 못 읽음 → ok false·이유', h['ok'] is False and '로그' in h['why'])

# 4. 읽기 전용: Pi 명령에 쓰기·종료·설정 변경 없음
for name, c in (('snap', H.snap_cmd()), ('log', H.log_cmd(H.DEFAULT_LOG_DIR))):
    bad = re.findall(r'(?<![2&])>(?!/dev/null)|\brm\b|\bkill|\bcp\b|\bmv\b|\btee\b|\bsudo\b|\bros2\b|\bsystemctl\b', c)
    check(f'{name} 명령 읽기 전용', not bad, bad)

# 5. rec_bag 연결: 녹화 시작 전 before, 멈춘 뒤 after, --no-pi-health면 'off'
src = open(os.path.join(HERE, 'rec_bag.py'), encoding='utf-8').read()
i_b, i_p, i_a = src.find('pi_health.before('), src.find("proc = subprocess.Popen(cmd"), src.find('pi_health.after(')
i_stop = src.find('rc = stop_group(proc)')
check('rec_bag: before → 녹화 시작 → 멈춤 → after 순서', 0 < i_b < i_p < i_stop < i_a, (i_b, i_p, i_stop, i_a))
check("rec_bag: --no-pi-health면 meta pi_health 'off'", "meta['pi_health'] = 'off (--no-pi-health)'" in src)
check('rec_bag: Pi 못 읽어도 녹화 거부 안 함(pi_health가 return 1/3에 안 쓰임)',
      not re.search(r'pi_health[^\n]*\n[^\n]*return [13]\b', src) and 'hb' not in src[src.find('def preflight'):src.find('def find_recorder')])

print('결과:', 'ALL PASS' if not FAILS else f'{len(FAILS)} FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
