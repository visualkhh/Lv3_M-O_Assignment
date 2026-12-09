#!/usr/bin/env python3
"""Team share of the Project 3 robot model: the real robot's URDF + the D435 optical frames + every mesh, one zip.

robot/project3.urdf (xacro with project3_cameras:=true) stops at camera_link: on the robot the realsense driver
publishes camera_link -> camera_{color,depth}_frame -> *_optical_frame from the camera's own calibration. Offline
(simulation, training, projecting pixels) those frames are needed too, so this adds them with the values the real
driver published on 2026-12-09 (/tf_static), rewrites the mesh paths to meshes/... next to the URDF and writes
README.md. Also writes robot/project3_full.urdf (package:// paths) for the sim (sim/project3_scene.py needs
camera_color_optical_frame in the URDF it is given).

The zip is the REAL robot's model when --real is given: the robot_description the robot's robot_state_publisher
runs (robot.launch.py, project3_cameras true: team Onshape arm, real gripper, controller joint limits), fetched with
tools/fetch_robot_description.py. It is written as robot/project3_real.urdf (ros2_control removed: hardware only).
robot/project3.urdf is the simulation's model (stock OpenMANIPULATOR-X meshes, floor-pick joint limits); its camera,
Pi camera, lidar and wrist bracket frames are the same as the real one, the arm and gripper are not.

  python3 tools/export_team_urdf.py --real robot_description.urdf [--out dist]   # -> dist/project3_robot_model_YYYYmmdd.zip
"""
import argparse
import xml.etree.ElementTree as ET
from xml.dom import minidom
import re
import shutil
import zipfile
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DESCRIPTION = Path.home()/'waffle_mpx/src/turtlebot3_manipulation_description'
PACKAGE = 'package://turtlebot3_manipulation_description/'

# Real D435 (wrist) driver /tf_static, 2026-12-09: camera_link -> camera_color_frame (colour imager 14.9 mm left of the
# depth origin, as librealsense extrinsics depth_to_color); the depth frame is camera_link itself. Optical frames:
# z forward, x right, y down (REP 103), rpy (-pi/2, 0, -pi/2).
OPTICAL = '-1.5707963268 0 -1.5707963268'
FRAMES = f"""
  <!-- D435 frames as the realsense driver publishes them on the real robot (/tf_static, 2026-12-09).
       Do not load this URDF into robot_state_publisher while the driver runs: both would publish these frames. -->
  <joint name="camera_color_joint" type="fixed">
    <parent link="camera_link"/><child link="camera_color_frame"/>
    <origin xyz="-0.00027862 0.01491982 0.00000984" rpy="0.0094068 0.0014495 0.0034992"/>
  </joint>
  <link name="camera_color_frame"/>
  <joint name="camera_color_optical_joint" type="fixed">
    <parent link="camera_color_frame"/><child link="camera_color_optical_frame"/>
    <origin xyz="0 0 0" rpy="{OPTICAL}"/>
  </joint>
  <link name="camera_color_optical_frame"/>
  <joint name="camera_depth_joint" type="fixed">
    <parent link="camera_link"/><child link="camera_depth_frame"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>
  <link name="camera_depth_frame"/>
  <joint name="camera_depth_optical_joint" type="fixed">
    <parent link="camera_depth_frame"/><child link="camera_depth_optical_frame"/>
    <origin xyz="0 0 0" rpy="{OPTICAL}"/>
  </joint>
  <link name="camera_depth_optical_frame"/>
"""

README = """# Project 3 로봇 모델 (URDF)

TurtleBot3 Waffle Pi + OpenMANIPULATOR-X에 프로젝트 3 장착물을 더한 모델이다. 손목 D435, 전방 Pi 카메라 v2,
손목 브래킷이 들어 있다. 카메라 장착 위치는 {day} 실물 영상과 맞춘 값이다.

## 파일

| 파일 | 내용 |
| --- | --- |
| project3.urdf | 실물 로봇 모델. 로봇의 robot_state_publisher가 쓰는 것과 같다 (팀 Onshape 팔, 실물 그리퍼, 제어기 관절 한계). 메시는 같은 폴더의 meshes/ 상대 경로 |
| meshes/ | 메시 (OBJ, STL). 이름에 __col이 붙은 OBJ는 충돌용 |

ROS 패키지 경로(package://)가 필요한 도구(RViz 등)에서는 `meshes/`를
`package://turtlebot3_manipulation_description/meshes/`로 바꾸거나 절대 경로로 바꿔 쓴다.

## 주요 프레임

| 프레임 | 부모 | 설명 |
| --- | --- | --- |
| base_footprint | - | 바닥 위 차체 중심, 뿌리 링크 |
| base_link | base_footprint | 차체 |
| link1 ~ link5 | - | 팔. 관절 joint1 ~ joint4 (rad) |
| gripper_left_link, gripper_right_link | link5 | 그리퍼. gripper_left_joint (m, -0.0055 ~ 0.020). 손가락 사이 실측 = 38.9 mm + 1.636 × 값(mm) (−0.003: 34 mm, 0.019: 70 mm). 모델 메시의 손가락 간격은 실측과 다르다. 오른쪽은 왼쪽을 따라간다 (mimic) |
| end_effector_link | link5 | 손가락 끝 사이 (link5 기준 x 135.3 mm) |
| camera_link | link5 → wrist_bracket → camera_bottom_screw_frame | D435 본체 (뎁스 원점) |
| camera_color_optical_frame | camera_link → camera_color_frame | 손목 컬러 영상과 정렬 뎁스의 좌표계 |
| camera_depth_optical_frame | camera_link → camera_depth_frame | 정렬 전 뎁스(424×240)의 좌표계 |
| pi_camera_optical_frame | base_link → pi_camera_link | 전방 Pi 카메라 영상의 좌표계 |
| base_scan | base_link | 라이다. 위치는 TurtleBot3 기본값 (실측 아님) |
| imu_link | base_link | IMU |
| caster_back_left_link, caster_back_right_link | base_link | 뒤 볼캐스터 |

base_footprint는 두 구동바퀴 축 가운데의 바닥 점이다 (차체 중심이 아님, 제자리 회전 중심).

광학 프레임은 z 앞, x 오른쪽, y 아래다.

## 카메라 장착 값 (실물 맞춤, {day})

| 관절 | 부모 → 자식 | xyz (m) | rpy (rad) |
| --- | --- | --- | --- |
| pi_mount_joint | base_link → pi_camera_link | 0.0738 0 0.057 | 0 -0.0988 0 (위로 5.7°) |
| camera_joint | wrist_bracket → camera_bottom_screw_frame | 0.03178 0.00405 0.06327 | -0.00253 0.53232 -0.00506 |
| camera_color_joint | camera_link → camera_color_frame | -0.00028 0.01492 0.00001 | 0.0094 0.0014 0.0035 |

## 카메라 내부값 (실측 camera_info, {day})

| 카메라 | 해상도 | fx | fy | cx | cy |
| --- | --- | --- | --- | --- | --- |
| D435 컬러 (정렬 뎁스도 같음) | 640×360 | 455.96 | 455.81 | 325.63 | 181.25 |
| D435 뎁스 (정렬 전) | 424×240 | 214.14 | 214.14 | 215.59 | 122.62 |
| Pi 카메라 v2 | 400×300 | 331.0 | 330.5 | 200 | 150 |

왜곡 계수는 모두 0이다.

## 주의

- 실물 joint2 엔코더는 0점이 어긋나 있다. 자로 잰 손가락 높이에 맞추면 기하 각도 = 엔코더 + 0.0858 rad(4.9°)이다
  (시뮬 모델의 손가락 끝으로 맞춘 값; 이 모델의 손가락 끝은 9 mm 앞이라 조금 다를 수 있다).
- 관절 한계는 실물 제어기(ros2_control)의 값이다. 충돌 형상은 MoveIt과 같다 (pi_camera_link 상자 포함).
- 실물 로봇에서는 리얼센스 드라이버가 camera_link 아래 프레임(camera_color_frame 등)을 직접 TF로 낸다.
  이 URDF를 로봇의 robot_state_publisher에 그대로 넣으면 같은 프레임이 두 번 나온다.
  오프라인 계산(시뮬레이션, 학습, 픽셀 투영)에 쓴다.
"""


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out', type=Path, default=ROOT/'dist')
    p.add_argument('--urdf', type=Path, default=ROOT/'robot/project3.urdf', help='simulation model -> project3_full.urdf')
    p.add_argument('--real', type=Path, help='the robot\'s robot_description (tools/fetch_robot_description.py): '
                   'the zip is made from it and saved as robot/project3_real.urdf')
    args = p.parse_args()
    text = args.urdf.read_text()
    assert 'camera_color_optical_frame' not in text, 'the source already has the optical frames'
    (ROOT/'robot/project3_full.urdf').write_text(text.replace('</robot>', FRAMES + '</robot>'))
    if args.real:
        root = ET.fromstring(args.real.read_text())
        assert root.find("link[@name='wrist_bracket']") is not None, 'not the project3_cameras model'
        for hw in root.findall('ros2_control'):
            root.remove(hw)
        real = minidom.parseString(ET.tostring(root)).toprettyxml(indent='  ')
        real = '\n'.join(line for line in real.splitlines() if line.strip())
        real = real.replace('</robot>', FRAMES + '</robot>') + '\n'
        (ROOT/'robot/project3_real.urdf').write_text(real)
        full = real
    else:
        full = text.replace('</robot>', FRAMES + '</robot>')
    day = date.today().isoformat()
    name = f'project3_robot_model_{day.replace("-", "")}'
    stage = args.out/name
    shutil.rmtree(stage, ignore_errors=True)
    (stage/'meshes').mkdir(parents=True)
    meshes = sorted(set(re.findall(PACKAGE + r'(meshes/[^"]+)', full)))
    for rel in meshes:
        dst = stage/rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(DESCRIPTION/rel, dst)
    (stage/'project3.urdf').write_text(full.replace(PACKAGE, ''))
    (stage/'README.md').write_text(README.format(day=day))
    zpath = args.out/f'{name}.zip'
    with zipfile.ZipFile(zpath, 'w', zipfile.ZIP_DEFLATED) as z:
        for f in sorted(stage.rglob('*')):
            if f.is_file():
                z.write(f, f.relative_to(args.out))
    print(f'{len(meshes)} meshes, robot/project3_full.urdf, {zpath} ({zpath.stat().st_size/1e6:.1f} MB)')


if __name__ == '__main__':
    main()
