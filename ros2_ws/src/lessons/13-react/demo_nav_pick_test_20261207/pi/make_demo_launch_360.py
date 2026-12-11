#!/usr/bin/env python3
"""PICK-360 (12-10, A8 + DATASET-REC R1 (a)): Pi에서 실행. make_demo_launch.py(1af8c30e)가 만든 집기 launch 묶음 옆에
640x360 판을 새 파일로 만든다. 기존 파일은 읽기만 한다(480 판 그대로 남음).

  demo_bringup/capture_robot_360.launch.py = demo_bringup/capture_robot.launch.py(= v2t 설치본 d121beb2 사본)에서
      RealSense 두 줄만: 컬러 640,360,<fps> / 깊이 424,240,<fps> / infra 424,240,<fps>(infra는 꺼진 채),
      camera_fps 인자(기본 30, 15·30만 받음, 그 밖은 launch 거부), 시작 로그에 camera_fps.
  pi_pick_demo_360.launch.py = pi_pick_demo.launch.py에서 bringup 경로만 _360, camera_fps를 넘김.
  start_pick_demo_360.sh [--fps 15]  기본 30. 15는 rosbag 녹화 때만(사용자 12-10 (a)).
팔 한계(demo_pick_wide)·켤 때 범위 검사·enforce false·종료 때 팔 토크 유지·사진 폴더는 480 판과 같다.
모양이 예상과 다르면(치환 개수 불일치) 아무것도 쓰지 않고 끝낸다.
[Lv3 DATASET-REC S1 12-10] 처음에는 녹화 전용이었다(find_roi 360 실물 0).
[12-10 사용자 "팀 규격에 맞게 360 launch도"] search_spin이 시작 때 camera_info를 확인하고(camera_check, C2 orbit_auto_roi·camera_scale),
들기 확인 영역도 같은 시야로 옮긴다(lift_region_for). 그래서 집기·자동 교사도 이 launch로 돌 수 있게 했다.
360 집기 실물은 Lv3 승인 뒤 처음 1회는 보고하며 한다(find_roi·태그·들기 확인 360 실물 0).
"""
import hashlib
import sys
from pathlib import Path

H = Path.home()
D = H / 'p3_demo_search'
SHARE = H / 'p3_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch'
TAG = '   # PICK-360'


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def build(home=None):
    """Return {relative name: text} or raise SystemExit (nothing written)."""
    h = Path(home) if home else H
    d = h / 'p3_demo_search'
    share = h / 'p3_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch'
    src = d / 'demo_bringup/capture_robot.launch.py'
    if not src.exists() or not (d / 'pi_pick_demo.launch.py').exists():
        raise SystemExit('480 집기 묶음이 없음: 먼저 python3 make_demo_launch.py')
    if sha(src) != sha(share / 'capture_robot.launch.py'):
        raise SystemExit('demo_bringup/capture_robot.launch.py 가 v2t 설치본과 다름 → 만들지 않음')
    cr = src.read_text()
    rep = [
        ("                    'depth_module.infra_profile': '640,480,30',\n",
         "                    'depth_module.infra_profile': '424,240,' + fps," + TAG + " (infra disabled)\n"),
        ("                    'depth_module.depth_profile': '640,480,30', 'rgb_camera.color_profile': '640,480,30',\n",
         "                    'depth_module.depth_profile': '424,240,' + fps, 'rgb_camera.color_profile': '640,360,' + fps," + TAG + "\n"),
        ("    mode = arg('mode')\n",
         "    mode = arg('mode')\n    fps = arg('camera_fps')" + TAG + "\n"
         "    if fps not in ('15', '30'):\n        raise ValueError('camera_fps must be 15 or 30 (team 30; 15 only while recording)')\n"),
        ("    msg = 'CAPTURE_BRINGUP envelope=%s",
         "    msg = 'CAPTURE_BRINGUP camera=640x360/424x240@' + fps + ' envelope=%s"),
        ("        DeclareLaunchArgument('sensors', default_value='true'),\n",
         "        DeclareLaunchArgument('sensors', default_value='true'),\n"
         "        DeclareLaunchArgument('camera_fps', default_value='30', choices=['15', '30'])," + TAG + "\n"),
    ]
    for a, b in rep:
        if cr.count(a) != 1:
            raise SystemExit(f'capture_robot.launch.py 모양이 예상과 다름({a.strip()[:50]!r} {cr.count(a)}개) → 만들지 않음')
        cr = cr.replace(a, b)
    cr = '"""PICK-360 (12-10): v2t capture_robot.launch.py 사본, RealSense 640x360/424x240@camera_fps(15|30)만 다름."""\n' + cr
    la = (d / 'pi_pick_demo.launch.py').read_text()
    old_b = f"'{d}/demo_bringup/capture_robot.launch.py'"
    rep2 = [
        (old_b, f"'{d}/demo_bringup/capture_robot_360.launch.py'"),
        ("'enforce_command_limits': 'false',  # DEMO PICK\n",
         "'enforce_command_limits': 'false',  # DEMO PICK\n                          'camera_fps': C('camera_fps')," + TAG + "\n"),
        ("        DeclareLaunchArgument('cam_width', default_value='320'),\n",
         "        DeclareLaunchArgument('cam_width', default_value='320'),\n"
         "        DeclareLaunchArgument('camera_fps', default_value='30', choices=['15', '30'])," + TAG + "\n"),
    ]
    for a, b in rep2:
        if la.count(a) != 1:
            raise SystemExit(f'pi_pick_demo.launch.py 모양이 예상과 다름({a.strip()[:50]!r} {la.count(a)}개) → 만들지 않음')
        la = la.replace(a, b)
    la = '"""PICK-360 (12-10): pi_pick_demo.launch.py 사본, bringup = capture_robot_360, camera_fps 전달."""\n' + la
    st = (d / 'start_pick_demo.sh').read_text()
    rep3 = [
        ('set -e\n', 'set -e\n# PICK-360: 기본 30 fps. "--fps 15"는 rosbag 녹화 때만(사용자 12-10 (a)).\nFPS=30\n'
                     'if [[ "${1:-}" == "--fps" ]]; then FPS="${2:-}"; fi\n'
                     '[[ "$FPS" == 15 || "$FPS" == 30 ]] || { echo "중단: --fps 는 15 또는 30"; exit 1; }\n'
                     'echo "카메라 640x360 컬러 / 424x240 깊이 @ ${FPS} fps"\n'),
        (f'{D.name}/pi_pick_demo.launch.py' if False else 'pi_pick_demo.launch.py orbit_profile_file',
         'pi_pick_demo_360.launch.py camera_fps:="$FPS" orbit_profile_file'),
    ]
    for a, b in rep3:
        if st.count(a) != 1:
            raise SystemExit(f'start_pick_demo.sh 모양이 예상과 다름({a.strip()[:40]!r} {st.count(a)}개) → 만들지 않음')
        st = st.replace(a, b, 1)
    compile(cr, 'capture_robot_360.launch.py', 'exec')
    compile(la, 'pi_pick_demo_360.launch.py', 'exec')
    return {'demo_bringup/capture_robot_360.launch.py': cr, 'pi_pick_demo_360.launch.py': la, 'start_pick_demo_360.sh': st}


def main():
    out = build()
    for name, text in out.items():
        p = D / name
        p.write_text(text)
        if name.endswith('.sh'):
            p.chmod(0o755)
        print(name, sha(p)[:8])
    print('PICK-360 묶음 완료 (480 판 그대로). 실행: ~/p3_demo_search/start_pick_demo_360.sh  [녹화 때만 --fps 15]')
    return 0


if __name__ == '__main__':
    sys.exit(main())
