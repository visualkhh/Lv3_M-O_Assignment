#!/usr/bin/env python3
"""PC-CMDVEL-GUARD(12-11) 시험: PC 기본 도메인이 실물 23이 된 뒤 PC 도구가 실물에 섞이지 않는지.
실행: source tools/lyrical_env.bash && python3 lessons/13-react/test_pc_cmdvel_guard.py
G1 drive_feedback --hardware(/cmd_vel)는 바로 종료, Isaac(/isaac/wheel_commands)은 그대로.
G2 lidar_explore_mock은 23·없음이면 거부, 78이면 켜짐(자기 PGID만 정리, LOCALHOST).
G3 옛 PC /cmd_vel 도구 2개는 lessons에 없고 기록 폴더에 있음."""
import os, sys, signal, subprocess, time
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
FAIL = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, info if info != '' else '')
    if not ok:
        FAIL.append(name)


try:
    import drive_feedback as DF  # noqa: E402  튜터 원래 저장소 파일(팀 저장소 clone에는 없음)
except ImportError:
    DF = None


class FakeNode:
    def __init__(self):
        self.pubs = []

    def create_publisher(self, t, topic, *a, **k):
        self.pubs.append(topic)
        return object()

    def create_subscription(self, *a, **k):
        return object()


if DF is None:
    print('SKIP G1a·G1b (drive_feedback.py 없음 — 팀 저장소 clone)')
else:
    n1 = FakeNode()
    try:
        DF.Base(n1, True)
        g1 = None
    except SystemExit as e:
        g1 = str(e)
    check('G1a --hardware는 /cmd_vel 만들기 전에 종료', g1 is not None and '금지' in g1 and n1.pubs == [], (g1, n1.pubs))
    n2 = FakeNode()
    DF.Base(n2, False)
    check('G1b Isaac 경로는 /isaac/wheel_commands 그대로', n2.pubs[:1] == ['/isaac/wheel_commands'], n2.pubs)

MOCK = HERE / 'lidar_explore_mock.py'
base = {k: v for k, v in os.environ.items() if k not in ('ROS_DOMAIN_ID',)}


def run_mock(env, sec):
    p = subprocess.Popen([sys.executable, '-B', str(MOCK)], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, start_new_session=True)
    try:
        out, _ = p.communicate(timeout=sec)
        return p.returncode, out
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGINT)   # 자기가 띄운 프로세스 그룹만
        try:
            out, _ = p.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            out, _ = p.communicate()
        return None, out


rc, out = run_mock(dict(base, ROS_DOMAIN_ID='23'), 20)
check('G2a 도메인 23이면 거부', rc not in (0, None) and '거부' in out, (rc, out.strip()[-120:]))
rc, out = run_mock(dict(base), 20)
check('G2b 도메인 없음이면 거부', rc not in (0, None) and '거부' in out, (rc, out.strip()[-120:]))
rc, out = run_mock(dict(base, ROS_DOMAIN_ID='78', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'), 6)
check('G2c 도메인 78이면 켜져서 돌아감(6 s 뒤 자기 PGID 정리)', rc is None and '거부' not in out, (rc, out.strip()[-120:]))

R = HERE.parent.parent / 'artifacts' / 'retired_cmdvel_20261211'
check('G3 chat_drive·interrupt_vla는 lessons에 없고 기록 폴더에 있음',
      not (HERE / 'chat_drive.py').exists() and not (HERE / 'interrupt_vla.py').exists()
      and (R / 'chat_drive.py').exists() and (R / 'interrupt_vla.py').exists())
print('ALL PASS' if not FAIL else f'실패 {len(FAIL)}: {FAIL}')
sys.exit(1 if FAIL else 0)
