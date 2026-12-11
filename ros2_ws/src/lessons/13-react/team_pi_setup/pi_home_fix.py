#!/usr/bin/env python3
"""팀원 Pi 전용(로봇 23 Pi에서는 아무것도 안 함): 저장소 사본에 박힌 로봇 23 경로(/home/pa23)·기록을 이 Pi에 맞춘다.
읽기·쓰기는 아래 세 곳뿐이고, 로봇·포트·ROS는 건드리지 않는다. 바꾸기 전 원본은 *_r23.* 로 남긴다. 다시 돌려도 같은 결과.

 1) ~/p3_capture_release_v13m/reviewed_sdk_sources.json (펴기 smooth_arm_move가 이 SDK만 씀)
    경로만 /home/pa23 → 이 Pi 홈. SHA는 그대로 — 이 Pi의 SDK 파일이 로봇 23 검토값과 같아야 함(다르면 멈춤, 쓰지 않음).
    (수업 저장소 da12a58 vendor/dynamixel_sdk 4파일 = 검토값과 같음을 PC에서 확인함)
 2) ~/p3_capture_runtime_v13l/capture_env.bash (펴기 unfold_only.sh가 source)
    로봇 23에만 있는 옛 overlay v2를 source해서 팀원 Pi에서는 set -e로 바로 멈춤 → overlay v2가 없을 때만 v2t로 바꿈.
 3) ~/p3_r6_frames_v3_20261203 (R6 관절 한계 overlay, 아직 빌드 안 했을 때만)
    - build_result.json: 로봇 23 빌드 기록 → 빌드 도구가 '새 빌드만'으로 거부하므로 build_result_r23.json으로 옮김
    - protected.json(빌드 전후 바뀌면 안 되는 파일 SHA): 로봇 23 경로·값 →
      waffle 소스 5개(opencr.cpp 등)는 로봇 23 값과 같아야 함(= 2-0 diff 적용 확인, 다르면 멈춤),
      나머지(설치된 .so·yaml·xacro, ~/.bashrc, ~/arm_poses.json, 홈의 옛 파일)는 이 Pi에 있는 것만 이 Pi 현재 SHA로.
"""
import hashlib, json, socket, sys, time
from pathlib import Path

H = Path.home(); OLD = '/home/pa23'
R23_ZERO = (0.7563, 0.0245, 0.6243, 0.0276)   # 로봇 23 영점(_j1_front, *_offsets)
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
msgs = []


def stop(why):
    print('멈춤:', why); sys.exit(2)


def keep_r23(p, name):
    b = p.with_name(name)
    if not b.exists():
        b.write_bytes(p.read_bytes())


def check_zero():
    """Lv3 TEAM-PI-SETUP-01 (a): 로봇 23 판별을 홈 이름에만 기대지 않음. 영점이 r23 값과 같으면 멈춤(VLA v5 Q3와 같은 규칙:
    직접 재서 같게 나왔으면 ~/zero_check.json {"measured_on_this_robot": true, "date": "YYYY-MM-DD"}이 있어야 함)."""
    f = H / 'arm_poses.json'
    try:
        a = json.loads(f.read_text()); z = [float(a['_j1_front']), *[float(x) for x in a['_offsets']]]
    except Exception as e:  # noqa: BLE001
        stop(f'~/arm_poses.json 없음/읽기 실패({type(e).__name__}) — 내 로봇 영점이 필요함, 캔 담당에게')
    if len(z) != 4:
        stop(f'~/arm_poses.json 형식 틀림: {z}')
    if max(abs(x - y) for x, y in zip(z, R23_ZERO)) <= 1e-9:
        try:
            c = json.loads((H / 'zero_check.json').read_text())
            time.strptime(str(c.get('date')), '%Y-%m-%d'); ok = c.get('measured_on_this_robot') is True
        except Exception:  # noqa: BLE001
            ok = False
        if not ok:
            stop('~/arm_poses.json이 로봇 23 영점과 똑같음 — 로봇 23 Pi이거나 저장소 사본을 복사한 것. '
                 '내 로봇에서 직접 재서 같게 나왔다면 ~/zero_check.json(measured_on_this_robot true·date)을 두고 다시. 아니면 캔 담당에게')
        msgs.append('영점: 로봇 23과 같지만 zero_check.json(직접 쟀음) 있음')
    else:
        msgs.append(f'영점: 이 로봇 값 {z}')


def fix_sdk():
    f = H / 'p3_capture_release_v13m/reviewed_sdk_sources.json'
    if not f.exists():
        stop(f'{f} 없음 — 먼저 p3_capture_release_v13m 복사')
    d = json.loads(f.read_text())
    new, bad = {}, []
    for k, v in d.items():
        p = str(H) + k[len(OLD):] if k.startswith(OLD + '/') else k
        if not Path(p).is_file():
            bad.append(f'없음 {p}')
        elif sha(p) != v:
            bad.append(f'SHA 다름 {p}')
        new[p] = v
    if bad:
        stop('SDK가 검토값과 다름(~/waffle-mpx-lyrical을 수업 저장소대로 colcon build 했는지 확인):\n  ' + '\n  '.join(bad))
    if new != d:
        keep_r23(f, 'reviewed_sdk_sources_r23.json'); f.write_text(json.dumps(new, indent=2) + '\n')
        msgs.append('SDK 검토 경로를 이 Pi 홈으로 바꿈(SHA 그대로·4파일 일치)')
    else:
        msgs.append('SDK 검토 경로: 이미 이 Pi 홈, 4파일 일치')


def fix_env():
    f = H / 'p3_capture_runtime_v13l/capture_env.bash'
    s = f.read_text(); a = 'source "$HOME/p3_capture_overlay_v2/install/local_setup.bash"'
    if a not in s:
        msgs.append('capture_env.bash: 옛 overlay v2 줄 없음(그대로)'); return
    if (H / 'p3_capture_overlay_v2/install/local_setup.bash').exists():
        msgs.append('capture_env.bash: 이 Pi에 overlay v2가 있어 그대로'); return
    keep_r23(f, 'capture_env.bash.r23')
    f.write_text(s.replace(a, 'source "$HOME/p3_capture_overlay_v2t/install/local_setup.bash"  # 팀원 Pi: v2 없음 → v2t (pi_home_fix)'))
    msgs.append('capture_env.bash: overlay v2 → v2t')


WAFFLE_SRC = ('turtlebot3_manipulation_hardware/src/opencr.cpp', 'turtlebot3_manipulation_hardware/src/turtlebot3_manipulation_system.cpp',
              'turtlebot3_manipulation_hardware/include/turtlebot3_manipulation_hardware/turtlebot3_manipulation_system.hpp',
              'turtlebot3_manipulation_bringup/config/hardware_controller_manager.yaml',
              'turtlebot3_manipulation_description/ros2_control/turtlebot3_manipulation_system.ros2_control.xacro')


def fix_r6():
    root = H / 'p3_r6_frames_v3_20261203'
    if (root / 'install').exists():
        msgs.append('R6 overlay: 이미 빌드됨(손대지 않음)'); return
    br = root / 'build_result.json'
    if br.exists():
        br.rename(root / 'build_result_r23.json'); msgs.append('R6: 로봇 23 build_result.json → build_result_r23.json')
    pf = root / 'protected.json'; d = json.loads(pf.read_text())
    if not any(k.startswith(OLD + '/') for k in d):
        msgs.append('R6 protected.json: 이미 이 Pi 기준'); return
    new, bad, dropped = {}, [], []
    for k, v in d.items():
        p = str(H) + k[len(OLD):]
        rel = k[len(OLD) + 1:]
        if rel.startswith('waffle-mpx-lyrical/') and rel[len('waffle-mpx-lyrical/'):] in WAFFLE_SRC:
            if not Path(p).is_file() or sha(p) != v:
                bad.append(p)
            new[p] = v
        elif Path(p).is_file():
            new[p] = sha(p)
        else:
            dropped.append(p)
    if bad:
        stop('waffle 소스가 로봇 23과 다름(2-0 diff 적용·colcon build 먼저):\n  ' + '\n  '.join(bad))
    if not (H / 'waffle-mpx-lyrical/install/turtlebot3_manipulation_hardware/lib/libturtlebot3_manipulation_hardware.so').is_file():
        stop('~/waffle-mpx-lyrical/install에 하드웨어 .so 없음 — 2-0 colcon build 먼저')
    keep_r23(pf, 'protected_r23.json'); pf.write_text(json.dumps(new, indent=2) + '\n')
    # protected.json은 빌드 도구가 키를 모두 파일 경로로 읽으므로 기록은 옆 파일에(Lv3 (a))
    (root / 'protected_meta.json').write_text(json.dumps(dict(
        r23_protected_sha256=sha(root / 'protected_r23.json'), generated=time.strftime('%Y-%m-%d %H:%M:%S'), host=socket.gethostname(),
        home=str(H), kept_r23_waffle_src=list(WAFFLE_SRC), dropped=dropped, tool='pi_home_fix.py'), indent=1, ensure_ascii=False) + '\n')
    msgs.append(f'R6 protected.json: 이 Pi 기준 {len(new)}개(waffle 소스 5개는 로봇 23 값과 같음 확인), 이 Pi에 없어 뺀 것 {len(dropped)}개: '
                + ', '.join(Path(x).name for x in dropped))


if __name__ == '__main__':
    check_zero()
    if str(H) == OLD:
        print('홈이 /home/pa23 — 경로가 이미 같아 바꿀 것 없음(영점 확인은 통과)'); sys.exit(0)
    fix_sdk(); fix_env(); fix_r6()
    print('\n'.join('pi_home_fix: ' + m for m in msgs))
