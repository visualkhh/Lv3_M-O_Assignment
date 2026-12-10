#!/usr/bin/env python3
"""설치 스크립트(install_grip_table_to_pi.sh) 모의 시험 — 가짜 ssh·scp가 임시 HOME을 Pi로 씀(실물 Pi 안 건드림). python3로 실행.
I1 지금 Pi 모양(480 launch에 Pi 카메라 relay 켜진 옛 판)에서: 백업·복사·import 확인·480 launch relay 줄만 바뀜·360 묶음 생김·exit 0
I2 옛 480 launch에 relay 말고 다른 차이가 있으면: 옛 것으로 되돌리고 exit 1(360 안 만듦)
I3 설치된 파일 SHA = PC 파일
"""
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
PI = HERE.parent / 'pi'
L13 = HERE.parents[1]
R = L13.parents[1]
SHARE_SRC = R / 'artifacts/r6_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch'
V13L_SRC = R / 'artifacts/pi_capture_runtime_v13l/pi_capture.launch.py'


def make_home():   # test_pick360.make_home과 같음(그 파일을 import하면 설치본 SHA 검사가 같이 돌아 따로 둠)
    h = Path(tempfile.mkdtemp(prefix='instsim_'))
    share = h / 'p3_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch'
    share.mkdir(parents=True)
    for n in ('capture_robot.launch.py', 'capture_urdf.py'):
        shutil.copy(SHARE_SRC / n, share / n)
    (h / 'p3_capture_runtime_v13l').mkdir()
    shutil.copy(V13L_SRC, h / 'p3_capture_runtime_v13l/pi_capture.launch.py')
    (h / 'p3_demo_search').mkdir()
    r = subprocess.run([sys.executable, '-B', str(PI / 'make_demo_launch.py')], cwd=h / 'p3_demo_search', env=dict(os.environ, HOME=str(h)),
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return h, None
FAILS = []
RELAY_ON = "        script('pi_cam_relay.py', ['width:=', C('cam_width')]),\n"


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, '' if ok else info)
    if not ok:
        FAILS.append(name)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def fake_bin(home):
    b = Path(tempfile.mkdtemp(prefix='fakebin_'))
    (b / 'ssh').write_text(f'#!/usr/bin/env bash\nshift\nHOME="{home}" exec bash -c "$*"\n')
    (b / 'scp').write_text(f'#!/usr/bin/env bash\n[ "$1" = -q ] && shift\nn=$#; dst="${{!n}}"; for ((i=1;i<n;i++)); do cp "${{!i}}" "{home}/${{dst#*:}}"; done\n')
    for f in ('ssh', 'scp'):
        (b / f).chmod(0o755)
    return b


def run(extra_diff=False):
    h, env = make_home()
    lp = h / 'p3_demo_search' / 'pi_pick_demo.launch.py'
    txt = lp.read_text()
    old = txt.replace([l for l in txt.splitlines(True) if 'pi_cam_relay.py' in l][0], RELAY_ON)   # 지금 Pi(1af8c30e) 모양: relay 켜짐
    if extra_diff:
        old = old.replace("'enforce_command_limits': 'false',", "'enforce_command_limits': 'false',  # 옛 판 다른 줄", 1)
    lp.write_text(old)
    b = fake_bin(h)
    env2 = dict(os.environ, PATH=f'{b}:{os.environ["PATH"]}', P3_PI='fake@pi')
    r = subprocess.run(['bash', str(PI / 'install_grip_table_to_pi.sh')], env=env2, capture_output=True, text=True, timeout=300)
    return h, r, old


h, r, old = run()
D = h / 'p3_demo_search'
bk = sorted(D.glob('backup_*'))
out = r.stdout + r.stderr
check('I1 exit 0', r.returncode == 0, out[-1500:])
check('I1 백업에 옛 480 launch(relay 켜짐)', bk and (bk[0] / 'pi_pick_demo.launch.py').read_text() == old)
check('I1 480 launch: relay 줄만 바뀜(출력)', '480 launch: Pi 카메라 relay 줄만 바뀜' in out, out[-800:])
check('I1 새 480 launch에 relay 켜진 줄 없음', RELAY_ON not in (D / 'pi_pick_demo.launch.py').read_text())
check('I1 360 묶음 생김', all((D / n).exists() for n in ('pi_pick_demo_360.launch.py', 'start_pick_demo_360.sh', 'demo_bringup/capture_robot_360.launch.py')))
check('I1 import 확인 출력(C2)', 'orbit_auto_roi(C2) 됨' in out and '표 SHA = search_spin 상수: 일치' in out, out[-800:])
pairs = [(PI / n, D / n) for n in ('search_spin.py', 'nav_seen.py', 'auto_teach.py', 'bin_tags.json', 'gripper_tip_table_v1.json',
                                   'make_demo_launch.py', 'make_demo_launch_360.py')] + [(L13 / n, D / n) for n in ('orbit_auto_roi.py', 'camera_scale.py')]
check('I3 설치 파일 SHA = PC', all(sha(a) == sha(b_) for a, b_ in pairs), [(a.name, sha(a)[:8], sha(b_)[:8]) for a, b_ in pairs if sha(a) != sha(b_)])
h2, r2, old2 = run(extra_diff=True)
D2 = h2 / 'p3_demo_search'
check('I2 다른 줄도 다름 → exit 1·옛 launch로 되돌림·360 안 만듦', r2.returncode != 0 and (D2 / 'pi_pick_demo.launch.py').read_text() == old2
      and not (D2 / 'pi_pick_demo_360.launch.py').exists() and '되돌리고 멈춤' in r2.stdout + r2.stderr, (r2.returncode, (r2.stdout + r2.stderr)[-600:]))
for d in (h, h2):
    shutil.rmtree(d, ignore_errors=True)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
