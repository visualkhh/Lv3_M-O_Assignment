# -*- coding: utf-8 -*-
"""12-10 16시: 정합 자식 프로세스(nav_seen.Solver) 시험 — 결과가 같은 프로세스 계산과 같음, 오류·자식 죽음 처리.
python3 tests/test_lo_solver.py"""
import math
import queue
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'pi'))
import nav_seen as NS   # noqa: E402

FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, info if not ok else '')
    if not ok:
        FAILS.append(name)


rng = np.random.default_rng(3)
t = np.linspace(0, 2 * math.pi, 300, endpoint=False)
room = np.c_[1.5 * np.cos(t) + 0.3 * np.cos(3 * t), 1.0 * np.sin(t) + 0.2 * np.sin(2 * t)]
T = NS.se2(0.05, -0.03, math.radians(12))
B = NS.se2_apply_pts(NS.se2_inv(T), room) + rng.normal(0, 0.003, room.shape)
Q = queue.Queue()
sv = NS.Solver(lambda tag, res, err: Q.put((tag, res, err)))

# 1) icp 일감 = 같은 프로세스 icp2d
sv.submit('icp', 'icp', (room, B, (0.0, 0.0, 0.0)))
tag, res, err = Q.get(timeout=20)
T0, r0, f0 = NS.icp2d(room, B, init=(0.0, 0.0, 0.0))
check('icp 일감: 자식 결과 = 같은 프로세스 결과', tag == 'icp' and err is None and np.allclose(res[0], T0) and abs(res[1] - r0) < 1e-12,
      (tag, err))
check('icp 일감: 12° 맞춤', abs(math.degrees(NS.se2_xyth(res[0])[2]) - 12) < 0.3, NS.se2_xyth(res[0]))

# 2) lo 일감: 결과 칸만 돌아오고, 원본 일감에 update하면 take()가 키프레임 같음 검사를 그대로 함
lt = NS.LoTracker()
P0 = NS.se2(0, 0, 0)
lt.make_job(room, P0, 0.0)
job = lt.make_job(B, NS.se2(0.05, -0.03, math.radians(13)), 1.0)   # 키프레임 10° 넘음
sv.submit('lo', 'lo', job)
tag, res, err = Q.get(timeout=20)
check('lo 일감: 결과 칸 6개만', tag == 'lo' and err is None and set(res) == set(NS.LO_RESULT_KEYS), (tag, err, res and list(res)))
job.update(res)
G = lt.take(job)
check('lo 일감: take → G(정합 통과)·키프레임 새로', G is not None and lt.n_ok == 1 and lt.kf['P'] is job['Pn'], (res['ok'], res['why']))
# 실패 일감도 원본 일감 기준이라 연속 실패 3번이면 키프레임 비움(pickle로 돌아온 사본이면 'is' 검사로 버려져 안 비워졌을 것)
for k in range(3):
    j = lt.make_job(rng.normal(0, 1, (200, 2)), NS.se2(0.2 * (k + 1), 0, 0), 2.0 + k)
    sv.submit('lo', 'lo', j)
    tag, res, err = Q.get(timeout=20)
    j.update(res)
    lt.take(j)
check('lo 일감: 엉뚱한 scan 3번 실패 → 키프레임 비움(n_reset 1)', lt.n_bad == 3 and lt.n_reset == 1 and lt.kf is None, (lt.n_bad, lt.n_reset))

# 3) 오류 일감 → 오류 문자열, 자식은 계속
sv.submit('x', 'zzz', None)
tag, res, err = Q.get(timeout=20)
check('모르는 일감 → 오류 문자열·결과 None', tag == 'x' and res is None and '모르는 일감' in err, (tag, err))
sv.submit('icp', 'icp', (room, B, (0.0, 0.0, 0.0)))
tag, res, err = Q.get(timeout=20)
check('오류 뒤에도 자식 계속', tag == 'icp' and err is None)

# 4) 자식 nice
try:
    nice = int(open(f'/proc/{sv.p.pid}/stat').read().split(')')[1].split()[16])
    check('자식 nice 10', nice == 10, nice)
except OSError as e:
    check('자식 nice 읽기', False, e)

# 5) 자식 죽음 → on_result(None, None, 사유) 한 번, submit은 False
sv.p.kill()
tag, res, err = Q.get(timeout=20)
check('자식 죽음 → tag None·사유', tag is None and res is None and '끝남' in err, err)
time.sleep(0.2)
check('죽은 뒤 submit → False', sv.submit('icp', 'icp', (room, B, (0, 0, 0))) is False)
check('죽음 알림 한 번만', Q.empty())

# 6) close: 자식 정상 종료
sv2 = NS.Solver(lambda *a: None)
sv2.close()
check('close → 자식 끝남', sv2.p.poll() is not None, sv2.p.poll())

print('결과: ' + ('ALL PASS' if not FAILS else f'FAIL {FAILS}'))
sys.exit(1 if FAILS else 0)
