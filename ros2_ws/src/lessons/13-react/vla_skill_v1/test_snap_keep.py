"""SNAP-KEEP-01 시험(가짜 Pi 프로세스, 로봇 0). python3 test_snap_keep.py"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import snap_keep as SK  # noqa: E402
import vla_skill as V1  # noqa: E402

FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name)
    if not ok:
        FAILS.append(name); print('   ', info)


GOOD = r"""import sys, os, base64
print('READY %d' % os.getpid(), flush=True)
for c in sys.stdin:
    if c.strip() == 'SNAP':
        print('AGE 0.050'); print('SIZE 640 360'); print('JPEG ' + base64.b64encode(b'\xff\xd8fake').decode()); print('END', flush=True)
open(sys.argv[1], 'w').write('eof')   # stdin EOF로 끝났다는 표시
"""
NOREADY = "import time; time.sleep(30)"
DIE = "import os; print('READY %d' % os.getpid(), flush=True)"
HANG = r"""import sys, os, time
print('READY %d' % os.getpid(), flush=True)
for c in sys.stdin:
    time.sleep(30)
"""
calls = []


def fb():
    calls.append(1)
    return 'FALLBACK'


def py(code, *a):
    return [sys.executable, '-u', '-c', code, *a]


logs = []
mark = '/tmp/claude-1000/s/788992648191/scratchpad/snap_keep_eof'
if os.path.exists(mark):
    os.remove(mark)

# K1 정상: 상주 → 출력 형식 SNAP_PY와 같음, parse_snap 통과, 두 번 연속
k = SK.KeepSnap(py(GOOD, mark), fb, log=logs.append)
o1 = k(); o2 = k()
jpg, age, size = V1.parse_snap(o1)
check('K1 상주 모드', k.mode == 'keep' and k.remote_pid, (k.mode, logs))
check('K1 출력 parse_snap 통과·두 번', jpg == b'\xff\xd8fake' and age == .05 and size == (640, 360) and o1 == o2 and not calls, (o1, calls))
# K5 close → stdin EOF로 Pi 쪽 스스로 끝남, 프로세스 정리
pid = k.p.pid
t = time.time(); k.close()
check('K5 close: stdin EOF로 끝남', os.path.exists(mark) and time.time() - t < 5, mark)
check('K5 close: 프로세스 없음', not os.path.exists(f'/proc/{pid}') or open(f'/proc/{pid}/stat').read().split()[2] == 'Z')
check('K5 close 뒤 호출 → 지금 방식', k() == 'FALLBACK' and calls == [1])

# K2 시작 응답 없음 → 지금 방식, 그룹 정리
calls.clear(); logs.clear()
k = SK.KeepSnap(py(NOREADY), fb, start_timeout=1.0, log=logs.append)
check('K2 시작 안 됨 → once', k.mode == 'once' and k.p is None and k() == 'FALLBACK' and '시작 안 됨' in logs[0], logs)

# K3 READY 뒤 죽음 → 그 말은 지금 방식으로 받고 이후 계속 once
calls.clear(); logs.clear()
k = SK.KeepSnap(py(DIE), fb, log=logs.append)
time.sleep(.3)
check('K3 Pi 프로세스 죽음 → 지금 방식', k() == 'FALLBACK' and k.mode == 'once' and k() == 'FALLBACK' and calls == [1, 1], (logs, calls))

# K4 응답 시간 초과 → 지금 방식, 걸린 프로세스는 그룹 종료로 정리
calls.clear(); logs.clear()
k = SK.KeepSnap(py(HANG), fb, snap_timeout=1.0, log=logs.append)
pid = k.p.pid
t = time.time(); out = k()
check('K4 시간 초과 → 지금 방식', out == 'FALLBACK' and k.mode == 'once' and time.time() - t < 15 and '사진 없음' in logs[0], logs)
check('K4 걸린 프로세스 정리됨', not os.path.exists(f'/proc/{pid}') or open(f'/proc/{pid}/stat').read().split()[2] == 'Z')

# K6 Pi 쪽 코드: 발행 0, 요청 때만 구독하고 바로 없앰, 파일 안 남김
s = SK.SERVER_PY
check('K6 발행 0', 'create_publisher' not in s and 'publish(' not in s)
check('K6 요청 때만 구독·바로 없앰', s.index('create_subscription') > s.index('for cmd in sys.stdin') and 'destroy_subscription(sub)' in s)
check('K6 python3 -c(파일 안 남김)·exec', "exec python3 -u -c" in SK.server_cmd('ENV') and 'open(' not in s)
check('K6 토픽·QoS·나이 기준 SNAP_PY와 같음', all(x in V1.SNAP_PY and x in s for x in
      ("'/camera/color/image_raw'", 'qos_profile_sensor_data', 'if not -0.5 <= age <= 1.0:', 'cv2.IMWRITE_JPEG_QUALITY, 85')))

print('ALL PASS' if not FAILS else f'FAIL {len(FAILS)}: {FAILS}')
sys.exit(1 if FAILS else 0)
