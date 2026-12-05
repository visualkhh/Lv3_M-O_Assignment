# Docker (ROS 2 Lyrical)

호스트에 ROS 2가 없어도 컨테이너에서 빌드·실행·스모크 테스트를 한다.
베이스 이미지: `ros:lyrical` (Ubuntu 26.04) — 랩 장비와 같은 배포판

## 스모크 테스트

```bash
docker compose -f docker/compose.yaml up --build --abort-on-container-exit --exit-code-from ros2
```

확인 항목:
1. 7개 패키지 인식
2. `project3_interfaces/msg/Selection` 생성
3. 상태머신·VLA 검사기 순수 Python 테스트
4. `mission_manager` 기동 + `start` 서비스 + `state=SELECT` 확인
5. VLA JSON 입력 → 검사 통과(`accepted: true`) 확인
6. VLM 스텁이 안전하게 `DEFERRED`를 내는지 확인

## 더미 로봇 통합 시험

```bash
# 정상 완주: SELECT → 접근 → top_neck pick → 검수 → place → DONE
docker compose -f docker/compose.yaml --profile sim run --rm sim

# 다른 품목
docker compose -f docker/compose.yaml --profile sim run --rm \
  -e SIM_ITEM=pet sim

# 모호 -> 보류 -> ABORTED
docker compose -f docker/compose.yaml --profile sim run --rm \
  -e SIM_SCENE=ambiguous -e SIM_EXPECTED=false sim
```

`project3_sim`이 제공하는 것:
- 더미 로봇: `/odom`, `/joint_states`, `/scan`(예시 맵 벽 raycast), arm/gripper action
- 손목 카메라: Color 640×360, Depth 424×240
- LiDAR + 손목 카메라 접근 제어 (Nav2 미사용)
- top_neck pick, 검수, place 시나리오

실제 물리·카메라 렌더링·IK는 하지 않는다.

## 개발용 컨테이너

```bash
docker compose -f docker/compose.yaml --profile dev run --rm dev
# 컨테이너 안에서
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

호스트의 `ros2_ws`가 `/workspace/ros2_ws`로 마운트된다.
빌드 산출물(`build/`, `install/`, `log/`)은 .gitignore에 포함되어 있다.

## 참고

- Apple Silicon(arm64)에서 `ros:lyrical` 멀티아치 이미지를 사용한다.
- 컨테이너 안에서는 모든 노드가 같은 네트워크 네임스페이스라 DDS 통신이 된다.
- 실제 로봇 하드웨어·카메라·Nav2는 이 컨테이너에 포함되지 않는다. 랩 장비에서 별도 확인한다.
