#!/usr/bin/env python3
"""12-10 Lv3 MISSION-RUN M2(a) 가짜 시험: ssh 끊김(SIGHUP, pty 닫힘)·SIGTERM이 Ctrl+C와 같은 정지 경로(finally stop())로 가는지.
search_spin.py의 모듈 함수 hangup_to_interrupt를 ast로 꺼내 자식 프로세스에서 쓴다. ROS·실물 없음."""
import ast
import os
from pathlib import Path
import pty
import signal
import subprocess
import sys
import tempfile
import time

sys.dont_write_bytecode = True
SRC = Path(__file__).resolve().parents[1] / 'pi' / 'search_spin.py'
text = SRC.read_text()
tree = ast.parse(text)
fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'hangup_to_interrupt')
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


CHILD = '''import os, signal, sys, time
{fn}
REPORT = sys.argv[1]; MARK = sys.argv[2]
signal.signal(signal.SIGINT, signal.default_int_handler)
signal.signal(signal.SIGHUP, lambda s, f: hangup_to_interrupt(s, f, REPORT))
signal.signal(signal.SIGTERM, lambda s, f: hangup_to_interrupt(s, f, REPORT))
def main():
    try:
        print('READY', flush=True)
        while True:
            time.sleep(0.02)
    except KeyboardInterrupt:
        print('정지 경로 진입', flush=True); return 130
    finally:
        open(MARK, 'w').write('stop start')        # search_spin finally의 stop() 자리
        print('STOPPING', flush=True)
        time.sleep(0.6)                            # 느린 stop() 흉내: 이 사이에 신호가 또 와도 끝까지
        open(MARK, 'w').write('stop() called')
        for _ in range(50):
            print('끊긴 뒤 출력 ' * 20, flush=True)  # 끊긴 pty에 쓰면 EIO여야 하는 출력
sys.exit(main())
'''.format(fn=ast.get_source_segment(text, fn))

with tempfile.TemporaryDirectory() as d:
    d = Path(d)
    child = d / 'child.py'
    child.write_text(CHILD)
    # 1) SIGHUP: pty를 닫아 ssh 끊김 흉내
    rep, mark = d / 'rep_hup', d / 'mark_hup'
    pid, fd = pty.fork()
    if pid == 0:
        os.execv(sys.executable, [sys.executable, '-B', str(child), str(rep), str(mark)])
    buf = b''
    t0 = time.monotonic()
    while b'READY' not in buf and time.monotonic() - t0 < 10:
        try:
            buf += os.read(fd, 1024)
        except OSError:
            break
    os.close(fd)                                  # 연결 끊김 → 세션 리더 자식에게 SIGHUP
    _, status = os.waitpid(pid, 0)
    code = os.waitstatus_to_exitcode(status)
    logs = list(rep.glob('hangup_*.log')) if rep.exists() else []
    body = logs[0].read_text() if logs else ''
    check('SIGHUP(pty 닫힘) → 정지 경로(stop 자리 실행)', mark.exists(), f'exit {code}')
    check('SIGHUP → 종료 130(EIO로 죽지 않음)', code == 130, code)
    check('SIGHUP 뒤 출력은 reports/hangup_*.log로', len(logs) == 1 and '정지 경로 진입' in body and '끊긴 뒤 출력' in body)
    # 2) SIGTERM
    rep, mark = d / 'rep_term', d / 'mark_term'
    p = subprocess.Popen([sys.executable, '-B', str(child), str(rep), str(mark)], stdout=subprocess.PIPE)
    assert p.stdout.readline().strip() == b'READY'
    p.send_signal(signal.SIGTERM)
    out, _ = p.communicate(timeout=10)
    check('SIGTERM → 정지 경로·종료 130', mark.exists() and p.returncode == 130, p.returncode)
    check('SIGTERM은 출력 돌리지 않음(터미널 살아 있음)', not rep.exists() and '정지 경로 진입' in out.decode())
    # 3) Lv3 N1: stop 도중 SIGTERM(·SIGINT)을 한 번 더 보내도 stop이 끝까지
    rep, mark = d / 'rep_term2', d / 'mark_term2'
    p = subprocess.Popen([sys.executable, '-B', str(child), str(rep), str(mark)], stdout=subprocess.PIPE)
    assert p.stdout.readline().strip() == b'READY'
    p.send_signal(signal.SIGTERM)
    line = b''
    while line.strip() != b'STOPPING':
        line = p.stdout.readline()
        if not line:
            break
    p.send_signal(signal.SIGTERM)
    p.send_signal(signal.SIGINT)
    out, _ = p.communicate(timeout=10)
    check('N1: stop 도중 SIGTERM·SIGINT 다시 와도 stop 끝까지·종료 130',
          mark.exists() and mark.read_text() == 'stop() called' and p.returncode == 130, (p.returncode, mark.read_text() if mark.exists() else None))

main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
msrc = ast.get_source_segment(text, main)
i_int = msrc.find('signal.signal(signal.SIGINT, signal.default_int_handler)')
i_hup = msrc.find('signal.signal(signal.SIGHUP, hangup_to_interrupt)')
i_term = msrc.find('signal.signal(signal.SIGTERM, hangup_to_interrupt)')
i_init = msrc.find('rclpy.init(signal_handler_options=SignalHandlerOptions.NO)')
check('main: SIGINT·SIGHUP·SIGTERM 설치가 rclpy.init(NO) 전', 0 < i_int < i_hup < i_term < i_init)
i_exc = msrc.find('except KeyboardInterrupt:')
i_stop = msrc.find('stop()', i_exc)
check('KeyboardInterrupt 뒤 finally에서 stop()', 0 < i_exc < i_stop)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
raise SystemExit(1 if FAILS else 0)
