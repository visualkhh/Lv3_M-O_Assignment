# 시스템 아키텍처 v0 (제안)

> 이 문서는 **제안 구조**다. 실제 장비·모델·좌표계가 확정되면 갱신한다.
> 실제 로봇 구성은 [hardware.md](hardware.md)를 따른다.
> 확정 값은 [decisions.md](decisions.md), 미션 값은 [mission.md](mission.md)에 기록한다.

## 1. 전체 데이터 흐름

```mermaid
flowchart LR
    OP[작업 지시] --> VLM[VLM 선택/보류]
    CAM[손목 카메라] --> VLM
    CAM --> V3D[RGB-D 3D 위치 + TF]
    VLM -->|Selection| MM[mission_manager]
    VLM -->|SELECTED| V3D
    V3D -->|target_pose| MM
    MM -->|approach_goal pick| APPROACH[LiDAR + visual servo]
    LIDAR[LiDAR /scan] --> APPROACH
    CAM -->|target_detection| APPROACH
    APPROACH -->|approach_ready| MM
    MM -->|PICK| MAN[manipulation + VLA]
    VLA[VLA 모델] -->|raw output| ADAPTER[VLA adapter/validator]
    ADAPTER -->|validated command| MAN
    MAN -->|manipulation_done| MM
    CAM -->|검수| INSPECT[inspection]
    INSPECT -->|inspection_done| MM
    MM -->|approach_goal place| APPROACH2[LiDAR/오도메트리 접근]
    APPROACH2 -->|approach_ready| MM
    MM -->|PLACE| MAN
    CAM -->|re-observe| VERIFY[배치 검증]
    VERIFY -->|verification_ok| MM
    MM --> LOG[회차 로그/ROS 2 bag]
```

### 핵심 원칙

1. 앞 단계의 **출력이 다음 단계의 입력**이 된다.
2. 모호·부재·검사 실패 시 **후속 동작을 차단**한다.
3. 모든 판단·명령·결과는 **회차 ID**로 연결한다.
4. VLA 출력은 어댑터 검사를 통과한 것만 전송한다.

## 2. 공정 상태머신

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SELECT: START
    SELECT --> LOCATE: SELECTED
    SELECT --> ABORTED: DEFERRED
    LOCATE --> APPROACH_PICK: LOCATED
    LOCATE --> ABORTED: LOCATION_FAILED
    APPROACH_PICK --> PICK: APPROACH_READY
    APPROACH_PICK --> ABORTED: APPROACH_FAILED
    PICK --> INSPECT: MANIPULATED
    PICK --> ABORTED: MANIPULATION_FAILED
    INSPECT --> APPROACH_PLACE: INSPECTED
    INSPECT --> ABORTED: INSPECTION_FAILED
    APPROACH_PLACE --> PLACE: APPROACH_READY
    APPROACH_PLACE --> ABORTED: APPROACH_FAILED
    PLACE --> VERIFY: MANIPULATED
    PLACE --> ABORTED: MANIPULATION_FAILED
    VERIFY --> DONE: VERIFIED
    VERIFY --> ABORTED: VERIFY_FAILED
    IDLE --> ABORTED: ABORT
    SELECT --> ABORTED: ABORT
    LOCATE --> ABORTED: ABORT
    APPROACH_PICK --> ABORTED: ABORT
    PICK --> ABORTED: ABORT
    INSPECT --> ABORTED: ABORT
    APPROACH_PLACE --> ABORTED: ABORT
    PLACE --> ABORTED: ABORT
    VERIFY --> ABORTED: ABORT
    DONE --> [*]
    ABORTED --> [*]
```

구현: `ros2_ws/src/mission_manager/mission_manager/state_machine.py`
- 수동 개입은 상태를 바꾸지 않고 `manual_intervention` 플래그와 사유를 기록한다.
- 종료 상태(`DONE`, `ABORTED`)에서는 이벤트를 거부한다.

## 3. 좌표계와 단위

| 프레임 | 의미 | 부모 | 단위 |
|---|---|---|---|
| `map` | 공통 지도 기준 | — | m |
| `odom` | 주행 누적 | `map` | m |
| `base_footprint` | 바닥 투영 기준 | `odom` | m |
| `base_link` | 로봇 몸체 | `base_footprint` | m |
| `base_scan` | LDS-03 | `base_link` | m |
| `imu_link` | OpenCR IMU | `base_link` | m |
| `camera_link` | 손목 RealSense (그리퍼 위) | `link5` | m |
| `camera_color_optical_frame` | RGB 광학 | `camera_color_frame` | m |
| `camera_depth_optical_frame` | 깊이 광학 | `camera_depth_frame` | m |
| `link1`~`link5` | OpenMANIPULATOR-X | `base_link`부터 체인 | m |
| `end_effector_link` | 팔 끝 | `link5` | m |
| `gripper_left_link` / `gripper_right_link` | 그리퍼 | `link5` | m |
| `target_object` | 대상 물품 | `map`/`base_link` | m |

- 실제 링크·관절 이름과 제어 인터페이스는 [hardware.md](hardware.md) §3~4를 따른다.
- 프로젝트에서는 **그리퍼 위에 장착한 손목 RealSense 1대만** 사용한다.
  - Color 640×360, Depth 424×240 (32FC1).
  - 하드웨어 저장소의 기본 전방 D435 URDF와 다르므로 프로젝트용 URDF/TF를 사용한다.
- 로봇 기준 좌표는 **m**를 기본으로 한다.
- 배치 오차는 **mm**로 기록한다.
- TF는 **촬영 시각** 기준으로 조회한다 (`lookup_transform(..., time)`).
- 단위가 다른 모델 출력은 어댑터에서만 변환하고, 변환 전/후 값을 모두 로그에 남긴다.

## 4. 토픽·서비스 (제안)

| 이름 | 타입 | 방향 | 목적 |
|---|---|---|---|
| `/project3/instruction` | `std_msgs/String` | 입력 | 작업 지시 |
| `/project3/image` | `sensor_msgs/Image` | 입력 | RGB 영상 |
| `/project3/depth` | `sensor_msgs/Image` | 입력 | 깊이 영상 |
| `/project3/selection` | `project3_interfaces/Selection` | VLM → | 선택/보류 결과 |
| `/project3/target_pose` | `geometry_msgs/PoseStamped` | 3D → | 로봇 기준 목표 위치 |
| `/project3/location_failed` | `std_msgs/String` | 3D → | 위치 추정 실패 사유 |
| `/project3/approach_goal` | `project3_interfaces/ApproachGoal` | 관리자 → | LiDAR/비전 접근 목표 |
| `/project3/target_detection` | `project3_interfaces/TargetDetection` | 손목 카메라 → | 화면 오차·거리·그립 부위 |
| `/project3/approach_ready` | `std_msgs/Bool` | 접근 제어 → | IK 거리/수거함 근접 완료 |
| `/project3/vla_raw` | `std_msgs/String` (JSON) | VLA → | 모델 원출력 |
| `/project3/vla_command` | `project3_interfaces/VlaCommand` | 어댑터 → | 검사·변환 결과 |
| `/project3/manipulation_done` | `std_msgs/Bool` | 팔 → | 조작 완료 여부 |
| `/project3/inspection_done` | `std_msgs/Bool` | 검수 → | pick 후 검수 결과 |
| `/project3/verification_ok` | `std_msgs/Bool` | 검증 → | 최종 배치 확인 |
| `/project3/mission_status` | `project3_interfaces/MissionStatus` | 관리자 → | 상태·회차·개입 플래그 |

> Nav2 `/nav_goal`, `/nav_arrived`는 현재 접근 제어에서 사용하지 않는다.
> 발제문의 SLAM·Nav2 필수 범위는 별도 증빙으로 남긴다.

서비스:

| 이름 | 타입 | 목적 |
|---|---|---|
| `/mission_manager/start` | `std_srvs/Trigger` | 새 회차 시작 |
| `/mission_manager/abort` | `std_srvs/Trigger` | 안전 중단 |

> 토픽 이름은 골격이며, 팀 구현에 맞춰 바꿔도 된다. 바꾸면 이 표와 코드의 상수를 함께 고친다.

### 4-1. 하드웨어 인터페이스 (실제 로봇)

| 이름 | 타입 | 용도 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | 차동구동 명령 |
| `/odom` | `nav_msgs/Odometry` | 휠 오도메트리 |
| `/joint_states` | `sensor_msgs/JointState` | 바퀴·팔·그리퍼 피드백 |
| `/scan` | `sensor_msgs/LaserScan` | LDS-03 (`base_scan`) |
| `/map` | `nav_msgs/OccupancyGrid` | Cartographer 지도 |
| `/imu` | `sensor_msgs/Imu` | OpenCR IMU |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 팔 4관절 |
| `/gripper_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` | 그리퍼 |
| `/camera/color/image_raw` | `sensor_msgs/Image` | D435 RGB |
| `/camera/depth/image_rect_raw` | `sensor_msgs/Image` | 정렬된 깊이 |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | RGB 보정 |

실제 로봇 기동·지도·Nav2 명령은 [hardware.md](hardware.md) §5를 따른다.

## 5. VLA 어댑터 계약

두 가지 입력 스키마를 지원한다.

### 5-1. Waffle 7축 행동 (실제 로봇 기준)

```text
schema = waffle-twist-joint-position-v1
names  = [linear_m_s, yaw_rad_s, joint1, joint2, joint3, joint4, gripper_left_joint]
units  = [m/s, rad/s, rad, rad, rad, rad, m]

LOW  = [-0.12, -0.65, -0.9π, -0.57π, -0.3π, -0.57π, -0.010]
HIGH = [ 0.12,  0.65,  0.9π,  0.5π,  0.44π,  0.65π,  0.019]
```

검사:
- 스키마 이름·축 순서·7차원
- 유한값
- 범위
- 필요 시 차체 정지 조건
- 통과한 값만 `arm_controller`/`gripper_controller` `FollowJointTrajectory`로 전송

### 5-2. Cartesian 3D 위치 (보조)

```
raw output (모델 그대로)
  → 필수 필드 확인 (frame_id, unit, position[3])
  → 유한값 확인 (NaN/Inf 거부)
  → 단위 확인 (m만 허용, mm는 허용 시 변환)
  → 프레임 확인 (기대 프레임과 일치)
  → 작업 공간 범위 확인 (x/y/z min/max)
  → 현재 위치 대비 최대 이동량 확인
  → 채택: 변환된 명령 + 사유
  → 거부: 로봇에 전송하지 않고 사유 기록
```

- 원출력, 변환값, 허용 범위, 채택/거부 사유, 전송 여부를 모두 기록한다.
- 범위 밖 후보 거부는 기록 출력·시험용 입력으로도 검증할 수 있다.
- 실제 모델 출력으로 실물 실행한 회차와 거부 시험 회차를 구분한다.
- 집기 자세는 대상 세로 정렬 후 상단/목(top_neck)을 잡는 전략을 사용한다.
  - 그리퍼 위 손목 카메라가 대상에 가리지 않도록 하기 위함이다.

구현: `ros2_ws/src/vla_bridge/vla_bridge/validator.py`

## 6. 회차 ID와 로깅

- 형식(안): `RYYYYMMDD-NN` (예: `R20261208-01`)
- 모든 로그·영상·bag·시험표에 동일 회차 ID를 사용한다.
- 함께 기록할 버전:
  - 미션 명세서 버전 (`v1`)
  - 모델 이름·버전 (VLM/VLA)
  - 프롬프트/지시 원문
  - 코드 커밋 해시
  - 지도 버전
- 회차 기록 템플릿: [tests/rounds_template.csv](tests/rounds_template.csv)

### 필수 로그 항목

| 단계 | 기록 |
|---|---|
| 선택 | 입력 영상 출처, 지시, 후보, 최초 판단, 보류 사유, 차단 여부 |
| 위치 | 검출 시각, 카메라 좌표, 사용 TF, 로봇 좌표, 단위, 실측 오차 |
| 주행 | 목표 pose, 계획 경로, 실제 궤적, 도착 여부, 장애물 대응 |
| VLA | 원출력, 변환값, 범위 검사, 채택/거부, 전송 여부, 실행 결과 |
| 조작 | 파지 시도, 낙하, 목표/실측 위치, 배치 오차, 그리퍼 분리 |
| 최종 | 성공/실패/미확인, 수동 개입 시각·사유, 사이클 타임 |

## 7. 패키지 경계

| 패키지 | 책임 | 하지 않는 일 |
|---|---|---|
| `project3_interfaces` | 공용 메시지 | 로직 |
| `mission_manager` | 상태 전이·회차 관리 | 인식/제어 직접 수행 |
| `perception` | VLM 선택, 3D 좌표 | 주행/조작 |
| `navigation` | 지도·Nav2 설정 (발제문 증빙용) | 현재 접근 제어에는 미사용 |
| `manipulation` | 팔·그리퍼 제어 | 모델 추론 |
| `vla_bridge` | 모델 출력 검사·변환 | 하드웨어 직접 제어 |
| `project3_sim` | 더미 로봇, LiDAR/카메라 접근, 조작·검수 시나리오 | 실물 하드웨어 |

## 8. 안전 정지

- LiDAR 전방 거리(`lidar_stop_m`, 예: 0.18 m) 이하이면 정지·회전한다.
- 충돌·낙하 위험 시 즉시 정지한다.
- 정지 시점의 상태·단계·원인을 기록한다.
- 수동 복구 후 재시작은 새 회차 ID로 구분한다.
- 위험 상황을 성공 회차로 합산하지 않는다.
