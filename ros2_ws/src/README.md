# ROS 2 패키지 — B팀_M-O

| 패키지 | 역할 | 상태 |
|---|---|---|
| `project3_interfaces` | 공용 메시지 | 골격 |
| `mission_manager` | 상태머신 + ROS 노드 | 상태머신 구현 |
| `perception` | VLM/3D 스텁 | 안전 보류/실패 스텁 |
| `navigation` | 지도·Nav2 설정 자리 | 설정 자리 |
| `manipulation` | 팔 제어 스텁 | 안전 실패 스텁 |
| `vla_bridge` | VLA 검사·변환 | 검사기 구현 |

## 빌드

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## 실행 골격 (모델·장비 연결 전)

```bash
# 터미널 1: 상태머신
ros2 run mission_manager mission_manager

# 터미널 2: 안전 보류 스텁
ros2 run perception vlm_selector
ros2 run perception object_localizer

# 터미널 3: 회차 시작
ros2 service call /mission_manager/start std_srvs/srv/Trigger "{}"
```

모델이 없으면 VLM은 `DEFERRED`, 3D는 `location_failed`를 내고 상태머신은 `ABORTED`로 끝난다. 이게 정상적인 안전 기본값이다. 실제 모델을 붙이면서 하나씩 교체한다.
