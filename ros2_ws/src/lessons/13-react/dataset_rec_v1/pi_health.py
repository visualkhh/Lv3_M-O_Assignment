#!/usr/bin/env python3
"""DATASET-REC-01 D2 (12-11, 「VLA 261210 4」): 녹화하는 동안 Pi 부하·ros2_control 지연(overrun)을 기록만 한다.

Lv3 D2 원문 요지: "Pi ros2_control overrun 최대값과 200 ms 초과 수(launch 로그 grep), Pi CPU(top -b -n1 또는 /proc/loadavg
녹화 전후)를 기록한다. 12-10 집기 launch에서 약 1 s마다 1번 140~156 ms(Write 약 131 ms)를 관측했다."

- PC에서 ssh로 읽기만 한다(Pi에 아무것도 쓰지 않고, 프로세스·설정을 건드리지 않음).
- 녹화 시작 직전 before(), 녹화 끝난 뒤 after(before) → meta['pi_health'].
- 녹화를 막지 않는다: Pi를 못 읽으면 ok=false와 이유만 남긴다(overrun 수를 0으로 적지 않고 None).
- overrun 줄(실제 Pi 로그, artifacts/orbit_real_v1/still_v2t/ros_log/ros2_control_node_*.log):
    [WARN] [1796625800.983156723] [controller_manager]: Overrun detected! The controller manager missed its desired rate of
    50 Hz. The loop took 181.761585 ms (missed cycles : 10).
  ros2_control_node_*.log(ROS_LOG_DIR 바로 아래)를 먼저 쓰고, 없을 때만 launch.log를 쓴다(같은 줄이 두 곳에 찍혀 두 번 세지 않게).
- 시각은 Pi 시계로만 비교한다(Pi `date +%s.%N`로 녹화 구간을 잡음). 녹화 전 같은 길이 구간도 함께 세어 비교값으로 남긴다.
"""
import re
import shlex
import subprocess

OVERRUN_RE = re.compile(r'\[(\d+\.\d+)\] \[controller_manager\]: Overrun detected!.*?The loop took ([0-9.]+) ms'
                        r'(?: \(missed cycles : (\d+)\))?')
LIMIT_MS = 200.0               # Lv3 D2: 200 ms 초과 수
DEFAULT_LOG_DIR = '/dev/shm/ros_log'   # make_demo_launch(_360) 시작 스크립트가 export하는 ROS_LOG_DIR
MARK = '---{}---'


def ssh_runner(pi, timeout=20):
    def run(cmd):
        p = subprocess.run(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', pi, 'bash -c ' + shlex.quote(cmd)],
                           capture_output=True, text=True, timeout=timeout)
        if p.returncode != 0:
            raise RuntimeError(f'ssh rc {p.returncode}: {p.stderr.strip()[:200]}')
        return p.stdout
    return run


def snap_cmd():
    return (f'echo {MARK.format("T")}; date +%s.%N; echo {MARK.format("LOAD")}; cat /proc/loadavg; '
            f'echo {MARK.format("STAT")}; head -1 /proc/stat; echo {MARK.format("TOP")}; top -b -n1 | head -15')


def log_cmd(log_dir):
    d = shlex.quote(log_dir)
    return (f'echo {MARK.format("CTL")}; for f in $(find {d} -maxdepth 1 -name "ros2_control_node_*.log" 2>/dev/null); do '
            f'echo "#FILE $f"; grep -h "Overrun detected" "$f" || true; done; '
            f'echo {MARK.format("LAUNCH")}; for f in $(find {d} -maxdepth 2 -name launch.log 2>/dev/null); do '
            f'echo "#FILE $f"; grep -h "Overrun detected" "$f" || true; done')
# ROT-BLOCK-02 D6(12-13 8·9회차): 마지막 grep이 0줄이면 종료 1 → bash -c 전체 1 → ssh rc 1(stderr 빈 줄)로 읽기 실패 처리됐음.
# 0줄은 '그 파일에 overrun 없음'이라 || true. 파일 못 읽음(grep 2)도 같이 0이 되지만 #FILE 줄로 파일 목록은 남음.


def split(out):
    parts, key = {}, None
    for line in (out or '').splitlines():
        m = re.fullmatch(r'---([A-Z]+)---', line.strip())
        if m:
            key = m.group(1)
            parts[key] = []
        elif key:
            parts[key].append(line)
    return parts


def parse_snap(out):
    p = split(out)
    t = float(p['T'][0])
    la = p['LOAD'][0].split()
    st = [int(v) for v in p['STAT'][0].split()[1:]]
    return dict(pi_time=t, loadavg=[float(v) for v in la[:3]], cpu_jiffies=st, top=p.get('TOP', []))


def cpu_busy_pct(a, b):
    """두 /proc/stat cpu 줄 사이 사용률(%). idle=idle+iowait(4·5번째)."""
    da = [y - x for x, y in zip(a, b)]
    tot = sum(da)
    if tot <= 0:
        return None
    idle = da[3] + (da[4] if len(da) > 4 else 0)
    return round(100.0 * (tot - idle) / tot, 1)


def parse_overruns(out):
    """→ (source, files, [(t, ms, missed)]). ros2_control_node 로그가 있으면 그것만, 없으면 launch.log."""
    p = split(out)
    for key, src in (('CTL', 'ros2_control_node log'), ('LAUNCH', 'launch.log')):
        lines = p.get(key, [])
        files = [ln[6:] for ln in lines if ln.startswith('#FILE ')]
        if files:
            rows = []
            for ln in lines:
                m = OVERRUN_RE.search(ln)
                if m:
                    rows.append((float(m.group(1)), float(m.group(2)), int(m.group(3)) if m.group(3) else None))
            return src, files, rows
    return None, [], []


def summarize(rows, t0, t1):
    sel = [r for r in rows if t0 <= r[0] <= t1]
    ms = [r[1] for r in sel]
    missed = [r[2] for r in sel if r[2] is not None]
    dur = max(t1 - t0, 1e-9)
    return dict(window_s=round(t1 - t0, 2), n_overrun=len(sel), per_min=round(60.0 * len(sel) / dur, 2),
                max_ms=round(max(ms), 1) if ms else None, n_over_200ms=sum(v > LIMIT_MS for v in ms),
                missed_cycles_sum=sum(missed) if missed else (0 if not sel else None))


def before(runner):
    try:
        return dict(ok=True, **parse_snap(runner(snap_cmd())))
    except Exception as e:  # noqa: BLE001
        return dict(ok=False, why=f'녹화 전 Pi 읽기 실패: {e}')


def after(runner, b, log_dir=DEFAULT_LOG_DIR):
    """b = before() 결과. → meta['pi_health'] dict. 못 읽은 값은 None + why(0으로 적지 않음)."""
    res = dict(limit_ms=LIMIT_MS, log_dir=log_dir, before=b, ok=False)
    try:
        a = parse_snap(runner(snap_cmd()))
    except Exception as e:  # noqa: BLE001
        res['why'] = f'녹화 뒤 Pi 읽기 실패: {e}' + ('' if b.get('ok') else f' / {b.get("why")}')
        return res
    res['after'] = dict(pi_time=a['pi_time'], loadavg=a['loadavg'], top=a['top'])
    if not b.get('ok'):
        res['why'] = b.get('why', '녹화 전 값 없음')
        return res
    res['cpu_busy_pct'] = cpu_busy_pct(b['cpu_jiffies'], a['cpu_jiffies'])
    res['loadavg_before_after'] = [b['loadavg'], a['loadavg']]
    t0, t1 = b['pi_time'], a['pi_time']
    try:
        src, files, rows = parse_overruns(runner(log_cmd(log_dir)))
    except Exception as e:  # noqa: BLE001
        res['why'] = f'Pi 로그 읽기 실패: {e}'
        return res
    if src is None:
        res.update(overrun=None, why=f'{log_dir}에 ros2_control_node·launch 로그 없음 → overrun 모름(0 아님)')
        return res
    res.update(overrun_source=src, overrun_files=files, overrun=summarize(rows, t0, t1),
               overrun_before_same_length=summarize(rows, t0 - (t1 - t0), t0), ok=True)
    return res


def one_line(h):
    if not h.get('ok'):
        return f'Pi 상태: 기록 못 함 — {h.get("why")}'
    o = h['overrun']
    ob = h['overrun_before_same_length']
    return (f'Pi 상태: CPU {h["cpu_busy_pct"]}% · load {h["loadavg_before_after"][0][0]}→{h["loadavg_before_after"][1][0]} · '
            f'overrun {o["n_overrun"]}번(최대 {o["max_ms"]} ms, 200 ms 초과 {o["n_over_200ms"]}번) / '
            f'녹화 전 같은 길이 {ob["n_overrun"]}번(최대 {ob["max_ms"]} ms) [{h["overrun_source"]}]')
