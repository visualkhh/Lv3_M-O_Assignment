# 하드웨어 스택 — TurtleBot3 Waffle Pi + OpenMANIPULATOR-X

> 프로젝트(3)에서 사용하는 실제 로봇 구성이다.
> 기준 저장소: https://github.com/SpartaPA/waffle-mpx-lyrical
> 로컬 클론: `/Users/hyunhakim/workspace/pa/source/waffle-mpx-lyrical`
>
> 이 저장소의 ROS 패키지는 **ROS 2 Lyrical / Ubuntu 26.04** 기준이다.
> Docker도 `ros:lyrical`로 맞춰 두었다.

## 1. 구성

| 항목 | 내용 |
|---|---|
| 로봇 | TurtleBot3 Waffle Pi |
| 매니퓰레이터 | OpenMANIPULATOR-X (4 DOF + gripper) |
| 라이다 | LDS-03 (COIN-D4, USB2LDS) |
| 카메라 | RealSense **손목 장착** (그리퍼 위) — Color 640×360, Depth 424×240 |
| 라이다 | LDS-03 (COIN-D4, USB2LDS) |
| 제어 보드 | OpenCR (ROS 2 manipulation 펌웨어) |
| 로봇 OS | Ubuntu Server 26.04 LTS arm64 + ROS 2 Lyrical |
| 제어 PC | ROS 2 Lyrical (Ubuntu) |
| 시뮬레이션 | Isaac Sim 6.1 / Isaac Lab 3.0 (GPU PC) |

프로젝트에서는 **그리퍼 위에 장착한 손목 RealSense 1대만** 사용한다.
하드웨어 저장소의 기본 전방 D435 마운트는 프로젝트 구성과 다르다.

- Color: **640×360**
- Depth: **424×240** (32FC1, m)
- 그립: 세로 정렬 후 상단/목(top_neck)을 잡아 카메라 시야를 확보한다.

전방 D435 마운트 기본값(하드웨어 저장소 기준, 프로젝트 미사용):

```text
camera_mount_xyz = 0.1061547 0 0.065   # base_link 기준
camera_mount_rpy = 0 0 0
```

실물에서는 RealSense 드라이버가 보정된 TF를 발행하고, mock/Isaac에서는 URDF의 공칭 광학 프레임을 사용한다.

## 2. 워크스페이스 구조

하드웨어 저장소는 **저장소 루트가 colcon의 `src`** 가 되는 구조다.

```text
~/waffle_mpx/
├── src/                                  # waffle-mpx-lyrical clone
│   ├── turtlebot3_manipulation_bringup/
│   ├── turtlebot3_manipulation_cartographer/
│   ├── turtlebot3_manipulation_description/
│   ├── turtlebot3_manipulation_hardware/
│   ├── turtlebot3_manipulation_moveit_config/
│   ├── vendor/
│   ├── maps/
│   ├── tools/lyrical_env.bash
│   └── ...
├── build/ install/ log/                  # 하드웨어 워크스페이스 빌드 결과
└── .cartographer/                        # Cartographer 의존성 (환경에 따라)
```

### 빌드

```bash
sudo apt update
sudo apt install git ros-lyrical-ros-base ros-dev-tools
source /opt/ros/lyrical/setup.bash

mkdir -p ~/waffle_mpx
[ -d ~/waffle_mpx/src/.git ] || \
  git clone https://github.com/SpartaPA/waffle-mpx-lyrical.git ~/waffle_mpx/src
cd ~/waffle_mpx
rosdep install --from-paths src --ignore-src --rosdistro lyrical -y
colcon build --symlink-install --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
source src/tools/lyrical_env.bash
```

### 우리 프로젝트와 합치기

우리 패키지는 하드웨어 워크스페이스 위에 **오버레이**로 올린다.

```bash
# 1) 하드웨어 워크스페이스 먼저
source ~/waffle_mpx/src/tools/lyrical_env.bash

# 2) 우리 프로젝트 빌드
cd /path/to/Lv2_M-O_Assignment/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

또는 하드웨어 `src`에 우리 패키지를 복사/심볼릭 링크해 한 번에 빌드한다.

```bash
ln -s /path/to/Lv2_M-O_Assignment/ros2_ws/src/project3_interfaces ~/waffle_mpx/src/
ln -s /path/to/Lv2_M-O_Assignment/ros2_ws/src/mission_manager     ~/waffle_mpx/src/
ln -s /path/to/Lv2_M-O_Assignment/ros2_ws/src/perception          ~/waffle_mpx/src/
ln -s /path/to/Lv2_M-O_Assignment/ros2_ws/src/manipulation        ~/waffle_mpx/src/
ln -s /path/to/Lv2_M-O_Assignment/ros2_ws/src/vla_bridge          ~/waffle_mpx/src/
ln -s /path/to/Lv2_M-O_Assignment/ros2_ws/src/navigation          ~/waffle_mpx/src/
ln -s /path/to/Lv2_M-O_Assignment/ros2_ws/src/project3_sim        ~/waffle_mpx/src/
cd ~/waffle_mpx && colcon build --symlink-install
```

같은 DDS 도메인을 사용한다.

```bash
export ROS_DOMAIN_ID=42
```

## 3. URDF / TF

### 링크 체인

```text
map
└── odom
    └── base_footprint
        └── base_link
            ├── base_scan              # LDS-03
            ├── imu_link
            ├── wheel_left_link
            ├── wheel_right_link
            ├── caster_back_left_link
            ├── caster_back_right_link
            ├── camera_link            # 손목 RealSense (그리퍼 위)
            │   ├── camera_color_frame
            │   │   └── camera_color_optical_frame
            │   └── camera_depth_frame
            │       └── camera_depth_optical_frame
            └── link1
                └── link2
                    └── link3
                        └── link4
                            └── link5
                                ├── end_effector_link
                                ├── gripper_left_link
                                └── gripper_right_link
```

### 관절

| 관절 | 타입 | 범위 | 비고 |
|---|---|---|---|
| `joint1` | revolute | ±0.9π | base yaw |
| `joint2` | revolute | -0.57π ~ 0.5π | shoulder |
| `joint3` | revolute | -0.3π ~ 0.44π | elbow |
| `joint4` | revolute | -0.57π ~ 0.65π | wrist |
| `gripper_left_joint` | prismatic | -0.010 ~ 0.019 m | gripper |
| `gripper_right_joint` | prismatic (mimic) | left와 동일 | state only |

- MoveIt 그룹: `arm` (joint1~4), `gripper` (gripper_left_joint)
- MoveIt end effector: `end_effector_link`
- ros2_control: `arm_controller` (joint1~4, position), `gripper_controller` (gripper_left_joint, position)

## 4. 하드웨어 인터페이스

| 토픽/액션 | 타입 | 용도 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | 차동구동 명령 |
| `/odom` | `nav_msgs/Odometry` | 휠 오도메트리 |
| `/joint_states` | `sensor_msgs/JointState` | 바퀴·팔·그리퍼 피드백 |
| `/scan` | `sensor_msgs/LaserScan` | LDS-03 (`base_scan`) |
| `/map` | `nav_msgs/OccupancyGrid` | Cartographer 지도 |
| `/imu` | `sensor_msgs/Imu` | OpenCR IMU |
| `/clock` | `rosgraph_msgs/Clock` | Isaac 시뮬레이션 시간 |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 팔 4관절 궤적 |
| `/gripper_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 그리퍼 |
| `/camera/color/image_raw` | `sensor_msgs/Image` | 손목 RGB 640×360 |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | RGB 보정 |
| `/camera/depth/image_rect_raw` | `sensor_msgs/Image` | 손목 깊이 424×240 (m) |
| `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | 깊이 보정 |
| `/camera/color/image_mono` | `sensor_msgs/Image` | Isaac ROS 변환 출력 (선택) |

주의: Lyrical의 diff drive 컨트롤러는 `/cmd_vel`을 **TwistStamped**로 받는다. 오래된 Twist 메시지를 보내는 노드가 있으면 변환한다.

## 5. 기동 명령

```bash
source ~/waffle_mpx/src/tools/lyrical_env.bash

# mock (하드웨어 없이 컨트롤러 확인)
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock

# 실물
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0

# Isaac Sim
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac

# 컨트롤러 확인
ros2 control list_controllers
ros2 topic echo /joint_states --once

# MoveIt
ros2 launch turtlebot3_manipulation_moveit_config move_group.launch.py

# Cartographer 지도 작성
ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=true

# 지도 저장
ros2 run nav2_map_server map_saver_cli -f "$HOME/waffle_map"

# 저장 지도로 Nav2
ros2 launch turtlebot3_manipulation_bringup navigation.launch.py map:="$HOME/waffle_map.yaml"
```

Isaac에서는 `use_sim_time:=true`를 추가한다. Isaac 시뮬레이터와 제어 노드는 같은 `ROS_DOMAIN_ID`를 써야 한다(예: 43).

## 6. VLA 행동 계약

하드웨어 저장소의 `learning/actions.py`가 정의하는 7축 계약이다.

```text
schema = waffle-twist-joint-position-v1
names  = [linear_m_s, yaw_rad_s, joint1, joint2, joint3, joint4, gripper_left_joint]
units  = [m/s, rad/s, rad, rad, rad, rad, m]

LOW  = [-0.12, -0.65, -0.9π, -0.57π, -0.3π, -0.57π, -0.010]
HIGH = [ 0.12,  0.65,  0.9π,  0.5π,  0.44π,  0.65π,  0.019]
```

어댑터 검사 항목(원본 `adapt` 기준):
- 축 순서·차원
- 모든 값의 유한성
- 범위
- 차체 정지 조건

우리 프로젝트의 `vla_bridge`는 이 7축 스키마와 Cartesian(3D pose) 스키마를 모두 받도록 확장한다. 실제 로봇 명령은 `arm_controller`/`gripper_controller`의 `FollowJointTrajectory` 액션으로 보낸다.

## 7. 손목 카메라 장착 (프로젝트 구성)

| 출처 | 내용 |
|---|---|
| 발제문 평가표 4번 | “손목 D435의 관측을 촬영 시각 기준으로 로봇 좌표로 변환한다.” |
| 프로젝트 구성 | 그리퍼 위 손목 RealSense 1대만 사용 |
| 하드웨어 저장소 기본 | 전방 D435 (`base_link` + 0.1061547, 0, 0.065) |

프로젝트는 발제문과 같이 **손목 카메라**를 사용한다. 다만 하드웨어 저장소의
기본 URDF는 전방 D435이므로, 프로젝트용 URDF/TF는 손목 마운트로 수정해야 한다.
- `camera_link`의 부모를 `link5`(또는 그리퍼 마운트)로 둔다.
- 실제 마운트 위치·자세를 측정해 TF를 보정한다.
- pick 시 상단/목을 잡아 카메라 가림을 피한다.

## 8. 예시 맵

프로젝트 3 예시 도면(2.4 × 2.0 m)과 품목·수거함 좌표는
[map/example_layout.md](map/example_layout.md)와
[../config/recycling_mission.yaml](../config/recycling_mission.yaml)에 정리했다.
실제 추첨된 공통 맵이 다르면 함께 갱신한다.

## 9. 검증 상태

하드웨어 저장소 README 기준:
- mock: ros2_control 4개 컨트롤러 활성화, 팔·그리퍼 액션 성공
- Isaac Sim 6.1: 가상 센서, 오도메트리, Cartographer 지도 저장, Nav2 도착 확인
- Isaac Lab 3.0: 240스텝 롤아웃
- 실물 Pi·OpenCR·LDS-03·D435 조합과 출력물 장착 공차: **실기 검증 남음**

우리 프로젝트에서도 실물 검증 전에는 mock/Isaac 결과와 실물 결과를 구분해 기록한다.
