# project3_sim — 분리수거 더미 시뮬레이션

Docker 안에서 하드웨어 없이 **분리수거 전체 공정**을 시험하기 위한 패키지다.
실제 `turtlebot3_manipulation_*` 패키지를 대체하는 **테스트 더블**이지,
물리 시뮬레이터가 아니다.

## 흐름

```
SELECT → LOCATE → APPROACH_PICK → PICK → INSPECT
       → APPROACH_PLACE → PLACE → VERIFY → DONE
```

- **Nav2 미사용**
- 픽업 접근: LiDAR 벽 raycast + 손목 카메라 visual servo
- IK 가능 거리(프록시)에서 정지 → top/neck 그립 → pick
- pick 후 검수 → 수거함 접근 → place → 검증

## 노드

| 노드 | 역할 |
|---|---|
| `dummy_robot` | `/odom`, `/joint_states`, `/scan`(예시 맵 벽 raycast), TF, arm/gripper action |
| `dummy_camera` | 손목 카메라 Color 640×360, Depth 424×240 (합성) |
| `dummy_detector` | 손목 카메라 화면 오차·거리·grasp_part(top_neck) 계산 |
| `approach_controller` | LiDAR 정지·회피 + visual servo + IK 거리 정지 |
| `sim_manipulation` | VLA 7축 명령으로 pick, 고정 자세로 place |
| `sim_inspection` | pick 후 검수 결과 발행 |
| `sim_scenario` | 선택·3D 트리거·검증·결과 발행 |

`mission_manager`, `vla_command_filter`는 다른 패키지에서 실행된다.

## 실행

```bash
source /opt/ros/lyrical/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# 정상 (캔)
ros2 launch project3_sim sim.launch.py scene:=normal item:=can auto_start:=true

# 모호 -> 보류 -> ABORTED
ros2 launch project3_sim sim.launch.py scene:=ambiguous auto_start:=true

# 결과
ros2 topic echo /project3/sim_result --once
ros2 topic echo /project3/sim_result_detail --once
```

## 예시 맵

- 2.4 × 2.0 m, `world.py`에 좌표·벽·품목·수거함 정의
- 수거 1~3: can / paper / pet
- 수거함: can_bin / paper_bin / pet_bin
- 상세: `../../docs/map/example_layout.md`, `../../config/recycling_mission.yaml`

## 실제 로봇과 다른 점

- `dummy_detector`는 이미지 추론이 아니라 기하학적 프록시다.
- `dummy_camera`는 실제 렌더링이 아니라 고정 합성 영상이다.
- IK는 거리 프록시(0.32 m)로 대체한다. 실제로는 MoveIt IK를 조회해야 한다.
- 물리 충돌·파지력·미끄러짐을 모델링하지 않는다.

이 부분은 실제 로봇 또는 Isaac Sim에서 검증한다.
