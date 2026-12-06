# engine → ROS 2 네이티브 전환 분석

원본: `/Users/hyunhakim/workspace/visualkhh/source/ros2/srf-recycling-ws/engine`
(읽기 전용. 원본은 수정하지 않는다.)

## 1. 원본 규모

| 구분 | 규모 |
|---|---:|
| `engine/*.cpp` + `engine/*.hpp` + nodes/hardwares/sensors | 약 10,148줄 |
| `engine/nodes/recycler/recycler.cpp` | 3,426줄 |
| `engine/nodes/recycler/perception.cpp` | 374줄 |
| `engine/nodes/recycler/mission.cpp` | 130줄 |
| `engine/engine.cpp` + `run.cpp` | 1,070줄 |
| `engine/hardwares/*` + `engine/sensors/*` | 약 2,000줄 |
| `srf` 코어 (`../srf/engine/core`) | 약 21,166줄 |
| `srf` 헤더 (`../srf/engine/include`) | 약 8,362줄 |

`engine`은 C++20이고, `srf`라는 자체 프레임워크 위에서 돈다. `srf`는 ROS 2와 같은 개념
(Node, Topic, Service, Action, TF, Parameter, Executor, QoS)을 자체 구현하고,
Nav2·MoveIt·Cartographer·ros2_control까지 자체 구현으로 포함한다.

## 2. engine 구성

```text
Engine (engine.cpp)
├─ OpenCrControl / OpenCrImu        바퀴·팔·그리퍼·IMU (OpenCR serial)
├─ Lds03Sensor                      /scan
├─ RealSenseSensor                  /camera/color, /camera/depth
├─ PiCameraSensor                   /pi_camera/image_raw
├─ RobotStatus                      diagnostics/status
├─ Recycler                         분리수거 미션 (action=recycle)
├─ ScanObjectFilter                 scan → scan_localcostmap (기억한 물체 주변 제거)
├─ ControllerManager                diff_drive / joint_trajectory / arm_command / joint_state_broadcaster
├─ Ekf, Cartographer, MapServer     odom, map→odom, /map
├─ Nav2 (srf 구현)                  costmap/planner/controller/behavior/BT
├─ MoveIt (srf 구현)                move_action, IK, 궤적 계획/실행
├─ TwistMux, VelocitySmoother, CollisionMonitor
└─ RobotStatePublisher
```

핵심 흐름:

1. `Recycler`가 손목 RealSense + Pi 카메라 + `/scan` + `/joint_states` + TF를 구독한다.
2. 영상마다 검출기 HTTP 서버에 JPEG를 보내 물체/회수통/박스 bbox와 AprilTag를 받는다.
3. 촬영 시각의 TF와 depth로 bbox를 3D로 투영해 물체 위치·크기·긴 축을 계산한다.
4. 가까운 접근은 `/cmd_vel_recycle`로 직접, 먼 이동은 Nav2 `NavigateToPose`로 한다.
5. 집기/놓기는 `move_action`(MoveIt 유사)으로 팔 궤적을 보내고, 그리퍼를 제어한다.
6. 성공/실패 JSON을 `recycle` 액션 결과와 `recycle/status`에 남긴다.

## 3. srf 코어 분석 — 무엇을 ROS 2로 바꿔야 하나

| srf 기능 | 원본 위치 | ROS 2 대응 |
|---|---|---|
| `srf::Node`, `Context`, `Executor` | `srf/engine/core/node.cpp`, `context.cpp`, `executor.cpp` | `rclcpp::Node`, `rclcpp::Executor` |
| Topic/QoS | `core/topic.cpp`, `qos.hpp` | `rclcpp::Publisher/Subscription`, `rclcpp::QoS` |
| Service/Action | `core/service.cpp`, `core/action` | `rclcpp::Service`, `rclcpp_action` |
| Parameter | `core/parameter.cpp` | ROS 2 parameters |
| TF/URDF | `core/tf/*`, `core/urdf.cpp` | `tf2_ros`, `urdf`, `robot_state_publisher` |
| Nav2 | `core/nodes/nav2/*` | `nav2` 스택 (`nav2_msgs/action/NavigateToPose`) |
| MoveIt | `core/nodes/moveit/*`, `core/manipulation/arm_chain.cpp` | `MoveIt 2` (`moveit_msgs/action/MoveGroup`) |
| Cartographer/SLAM | `core/nodes/cartographer.cpp` | `slam_toolbox` 또는 `cartographer_ros` |
| Map server/saver | `core/nodes/map/*` | `nav2_map_server`, `nav2_map_saver` |
| Control | `core/control/*` | `ros2_control`, `controller_manager` |
| Hardware base | `core/hardware`, `engine/hardwares/*` | 표준 ROS 2 드라이버 또는 별도 하드웨어 노드 |
| Bag/network/viz | `core/net/*`, `tools/srf/bag`, `viz/*` | `rosbag2`, DDS, RViz/Foxglove |
| `srf::msgs` 값 타입 | `srf/engine/include/srf/msgs*` | ROS 2 표준 메시지 + `recycling_interfaces` |
| `srf::Json/http/base64` | `core/util/*` | 순수 유틸리티로 포팅 (프레임워크 아님) |

**결론:** srf 코어는 ROS 2가 이미 제공하는 것을 다시 구현한 것이다. 코어를 한 줄씩 포팅하는 대신
ROS 2 표준 스택으로 **대체**하고, engine 고유의 미션/기하/하드웨어 코드만 네이티브로 옮긴다.

## 4. 전환 결과 (이 워크스페이스)

| 원본 | 전환 |
|---|---|
| `engine/nodes/recycler/recycler.{hpp,cpp}` | `recycling_mission`의 `Recycler` (ROS 2 타입/액션/TF 직접 사용) |
| `engine/nodes/recycler/perception.*`, `mission.*` | `recycling_mission`으로 포팅 (ROS 2 메시지 기반) |
| `srf::Json`, `http`, `base64`, `tf_math` | `recycling_mission` 내부 순수 유틸리티로 이동 (srf 런타임 없음) |
| `recycle` srf action | `recycling_interfaces/action/Recycle` ROS 2 action |
| `recycle/stop` srf service | `std_srvs/srv/Trigger` ROS 2 service |
| `recycle/status`, `recycle/seen` | `std_msgs/msg/String` ROS 2 topic |
| `srf map_marker/upsert` | `recycling_interfaces/msg/MapMarkers` topic |
| `move_action` srf MoveIt | `recycling_interfaces/action/MoveGroup` + `recycling_move_group` → MoveIt 2 |
| `navigate_to_pose` srf Nav2 | `nav2_msgs/action/NavigateToPose` |
| OpenCR/LDS/RealSense/PiCamera | 표준 ROS 2 드라이버가 담당 (하드웨어 노드는 워크스페이스 밖) |
| srf Nav2/MoveIt/Cartographer/control | 표준 ROS 2 스택이 담당 |

### 패키지

- `recycling_interfaces`: `Recycle.action`, `MoveGroup.action`, `MapMarker(s).msg`, `KeyValue.msg`
- `recycling_mission`: `recycling_mission_node` (미션 노드)
- `recycling_move_group`: `MoveGroup` → MoveIt 2 `MoveGroup` + `GripperCommand` 어댑터
- `recycling_bringup`: launch + `recycle_goal.py`

### 인터페이스 계약

- 입력: `/scan`, `/odom`(TF), `/joint_states`, `/map`, `/tf`, `/tf_static`,
  `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/pi_camera/image_raw`
- 출력: `/cmd_vel_nav`, `/cmd_vel_recycle`, `/arm_joint_command`,
  `/recycle/status`, `/recycle/seen`, `/camera/fov`, `/map_markers`
- 액션: `/recycle` (미션), `/move_action` (팔), `/navigate_to_pose` (Nav2)
- 서비스: `/recycle/stop`, `/controller_manager/switch_controller`
- TF 프레임: `map`, `odom`, `base_footprint`, `base_link`, `base_scan`,
  `camera_color_optical_frame`, `camera_depth_optical_frame`, `pi_camera_optical_frame`,
  `end_effector_link`

## 5. 검증

- `colcon build`: 4개 패키지 통과.
- 하드웨어 없이 `recycling_mission_node` 실행:
  - `/recycle` action, `/recycle/stop` service, `/recycle/status`, `/recycle/seen` 확인.
  - 잘못된 명령 goal에 대해 JSON 결과 반환 확인.
- `recycling_move_group` 빌드 확인 (MoveIt 2 액션 서버는 실제 로봇에서 필요).

## 6. 시뮬레이션 하드웨어 계층

실기 없이 미션 노드를 검증하기 위해 `recycling_sim`을 추가했다.

- `sim_robot`: 차동구동 적분, `/odom`/TF/`/scan`/`/joint_states`/`/map`,
  팔·그리퍼 `FollowJointTrajectory` 액션
- `sim_camera`: `kinematic_view` 기반 color/depth/Pi 카메라 발행
- `sim_detector`: 로봇 자세/월드로 bbox를 만드는 HTTP `/detect` 테스트 서버
- `sim_vla`: 29-D state를 받아 관절 제안을 돌려주는 HTTP `/act` 테스트 서버
- `sim_actions`: `NavigateToPose`, `MoveGroup`, `GripperCommand`, `switch_controller` 더블

```bash
ros2 launch recycling_sim sim.launch.py
ros2 run recycling_bringup recycle_goal.py can
```

검증: `분리수거해`가 캔·페트·종이 **3개 모두 회수**까지 완료.
VLA `/act` 호출과 제안 채택(`차이 0.0 cm → 쓴다`) 확인. VLA는 `require_vla=true`로
필수이며, 서버가 없거나 제안이 3 cm 넘게 어긋나면 pick이 실패한다.

시뮬레이터 AI 노드를 끄고 원본 실기 서버를 붙일 수 있다.

```bash
ros2 launch recycling_sim sim.launch.py start_sim_ai:=false \
  detect_url:=http://127.0.0.1:8768/detect \
  vla_url:=http://127.0.0.1:8765/act
```

계약은 원본 `tools/detect_server.py` / `tools/vla_server.py`와 맞춰 뒀다.
검출기는 multipart(`info`+`image`) → `objects`/`tags`/`meta`, VLA는 29-D JSON →
`actions[8][9]` 청크다. 모델 런타임은 ROS 패키지에 넣지 않고 별도 HTTP 서버로 둔다.

원본 브랜치의 최적화도 반영했다.

- **비동기 관측**: 미션 스레드와 별도로 손목·Pi 영상을 계속 검출해 큐에 넣고,
  `wait`/Nav2/팔 이동 중에 미션 스레드가 흡수해 기억을 갱신한다.
- **정렬 미세 보정**: Nav2가 20 cm 안에 도착해도 3 cm 넘게 어긋나면 직접 맞춘다.
- **같은 자리 헛밀기 방지**: 같은 자리를 두 번 밀어도 그대로면 박스가 아닌 것으로
  보고 기억에서 지운다.
- **캔·페트 지름 고정**: 깊이로 잰 짧은 변 대신 5.3 cm를 써서 정렬 허용각을 안정화.
- **`처음위치로`**: 하던 미션을 멈추고 출발 자리로 복귀한다.

한계: 물리 엔진/광선 추적/실제 검출 모델이 아니며, 회수통 배치 완료 폐루프와
실물 타이밍은 아직 검증하지 않았다. 시뮬레이터 `sim_vla`는 학습 모델이 아니라
수치 IK 테스트 더블이다.

## 7. 남은 작업 / 리스크

1. **실제 하드웨어**: OpenCR/LDS/RealSense/PiCamera 드라이버는 표준 ROS 2 패키지로 교체해야 한다.
   이 워크스페이스에는 하드웨어 노드가 없다.
2. **MoveIt 2 설정**: `arm` 그룹, `end_effector_link`, `/moveit/move_action`이 실제 로봇에서
   동작해야 한다. `recycling_move_group`는 그 인터페이스만 어댑트한다.
3. **Nav2 설정**: 맵·costmap·BT·controller 파라미터는 로봇 bringup에서 제공해야 한다.
4. **검출기/VLA 서버**: 기존 HTTP 서버(`detect_url`, `vla_url`)를 그대로 쓴다.
5. **시뮬레이터/데이터 메이커/RL nav/bag**: 이번 전환 범위에서 제외. 필요하면 별도 패키지로 포팅한다.
6. **실기 미검증**: 실제 Pi 4·OpenCR·RealSense·MoveIt 조합에서 아직 돌려보지 않았다.
