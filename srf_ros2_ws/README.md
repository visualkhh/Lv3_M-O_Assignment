# srf_ros2_ws — native ROS 2 recycling mission

`srf-recycling-ws/engine`의 분리수거 미션을 **srf 런타임 없이 ROS 2 네이티브 노드로 재작성한 워크스페이스**다.
브리지/호환 레이어는 쓰지 않는다. 토픽·액션·서비스·TF는 ROS 2 표준 타입이고, 하드웨어·Nav2·MoveIt은 표준 ROS 2 스택이 맡는다.

## 패키지

| 패키지 | 역할 |
|---|---|
| `recycling_interfaces` | `Recycle` 액션, `MoveGroup` 액션, `MapMarker(s)` 메시지 |
| `recycling_mission` | 분리수거 미션 노드 (검출 HTTP, 3D 계산, 접근/집기/놓기 시퀀스) |
| `recycling_move_group` | 미션의 `MoveGroup` 액션 → MoveIt 2 `MoveGroup` + 그리퍼 액션 어댑터 |
| `recycling_bringup` | launch, `recycle_goal.py` |
| `recycling_sim` | 하드웨어 계층 테스트 더블: odom/scan/joint/camera/detector/VLA/action |

## 빌드

ROS 2 Lyrical 기준.

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Docker:

```bash
docker build -t recycling-ros2:dev -f docker/Dockerfile docker
docker run --rm -it -v "$PWD:/workspace" -w /workspace recycling-ros2:dev
# 컨테이너 안에서
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
```

## 실행 (실기)

```bash
ros2 launch recycling_bringup recycling.launch.py
```

미션 시작:

```bash
ros2 run recycling_bringup recycle_goal.py all
# 또는
ros2 action send_goal /recycle recycling_interfaces/action/Recycle "{command: all}"
```

중지:

```bash
ros2 service call /recycle/stop std_srvs/srv/Trigger
```

## 시뮬레이션 (하드웨어 계층 테스트)

실제 로봇·RealSense·OpenCR 없이 미션 노드를 돌려보는 테스트 더블이다.
`recycling_sim`이 `/odom`, `/scan`, `/joint_states`, `/map`, 카메라, 검출 HTTP,
`/navigate_to_pose`, `/move_action`, 그리퍼 액션, 컨트롤러 스위치 서비스를 흉내 낸다.

```bash
ros2 launch recycling_sim sim.launch.py
ros2 run recycling_bringup recycle_goal.py can
```

- `sim_robot`: 차동구동 적분, 360빔 LiDAR raycast, `/map`, 팔/그리퍼 액션
- `sim_camera`: 운동학 장면을 color/depth/Pi 카메라로 발행
- `sim_detector`: 월드/로봇 자세로 bbox를 만드는 HTTP `/detect` 테스트 서버
- `sim_vla`: 29-D state를 받아 OpenMANIPULATOR-X 관절 제안을 돌려주는 HTTP `/act` 테스트 서버
- `sim_actions`: Nav2/MoveGroup/GripperCommand/switch_controller 테스트 더블

한계: 물리 엔진·광선 추적·실제 검출 모델이 아니다. 검출은 고정 월드 가정이고,
실물 인식/충돌/타이밍을 검증하지 않는다. `can` 명령은 검출→접근→집기→회수통 접근까지
진행하는 것을 확인했지만, 회수통 앞 배치 완료까지의 폐루프는 아직 다듬는 중이다.

## ROS 2 인터페이스

| 이름 | 타입 | 방향 |
|---|---|---|
| `/recycle` | `recycling_interfaces/action/Recycle` | 미션 시작 |
| `/recycle/stop` | `std_srvs/srv/Trigger` | 미션 중지 |
| `/recycle/status` | `std_msgs/msg/String` (JSON, latched) | 상태 |
| `/recycle/seen` | `std_msgs/msg/String` (JSON) | 검출 결과 |
| `/camera/fov` | `std_msgs/msg/String` (JSON, latched) | 카메라 화각 |
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | 손목 컬러 |
| `/camera/depth/image_rect_raw` | `sensor_msgs/msg/Image` | 손목 깊이 |
| `/pi_camera/image_raw` | `sensor_msgs/msg/Image` | 전면 Pi 카메라 |
| `/scan`, `/map`, `/joint_states`, `/tf`, `/tf_static` | 표준 ROS 2 | 입력 |
| `/cmd_vel_nav`, `/cmd_vel_recycle`, `/arm_joint_command` | `geometry_msgs/msg/Twist` / `sensor_msgs/msg/JointState` | 출력 |
| `/move_action` | `recycling_interfaces/action/MoveGroup` | 팔 (어댑터) |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 |

## 하드웨어·스택 전제

- **구동/팔/센서**: 표준 ROS 2 드라이버가 `/scan`, `/odom`, `/joint_states`, `/tf`, 카메라 토픽을 내야 한다.
  (TurtleBot3/OpenMANIPULATOR-X는 ROBOTIS ROS 2 패키지, RealSense는 `realsense2_camera`,
  Pi 카메라는 `camera_ros`/`v4l2_camera` 등)
- **Nav2**: `/navigate_to_pose` 액션 서버.
- **MoveIt 2**: `arm` 그룹, `end_effector_link`, `/moveit/move_action` 액션.
  `recycling_move_group`가 미션의 단순화된 `MoveGroup`을 MoveIt 2로 번역한다.
- **그리퍼**: `/gripper_controller/gripper_cmd` (`control_msgs/action/GripperCommand`).
- **AI 서버**: 검출기 `http://127.0.0.1:8768/detect`, VLA `http://127.0.0.1:8765/act`
  (파라미터 `detect_url`, `vla_url`).
- **VLA는 필수**: `require_vla` 기본 true. VLA 서버가 없거나 제안 손끝이 계산한
  집기 자리와 3 cm 넘게 어긋나면 pick을 진행하지 않고 실패한다.

## 검증 상태

- `colcon build`: `recycling_interfaces`, `recycling_mission`, `recycling_move_group`, `recycling_bringup` 통과.
- 하드웨어 없이 `recycling_mission_node` 실행 → `/recycle`, `/recycle/stop`, `/recycle/status`, `/recycle/seen` ROS 2 그래프 확인.
- `/recycle` 잘못된 명령 goal 왕복 결과 확인.
- 실제 로봇/Nav2/MoveIt/RealSense 조합은 아직 미검증.
- `recycling_sim`으로 하드웨어 계층 없이 미션 노드를 실행할 수 있다.
- 시뮬레이터에서 `/act` VLA 호출과 채택(`차이 0.0 cm → 쓴다`)을 확인했다.

## 문서

- [ANALYSIS.md](ANALYSIS.md) — engine/srf 분석과 ROS 2 대응표, 남은 작업.
