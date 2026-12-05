# 개발 시작 전 확인

이 저장소는 노션 발제문 기준 골격이다. 아래를 먼저 확정한다.

1. `docs/decisions.md`의 미확정 항목 채우기
2. `docs/mission.md`를 v1로 고정
3. `config/mission.yaml`, `config/recycling_mission.yaml`, `config/vla_limits.yaml`의 TODO 값 채우기
4. 공통 맵·SLAM/Nav2 증빙 자료를 `navigation/`에 정리 (현재 접근 제어는 Nav2 미사용)
5. 손목 카메라 마운트·캘리브레이션 확인
6. 첫 평가 전 튜터 검토

## 바로 실행

```bash
docker compose -f docker/compose.yaml up --build \
  --abort-on-container-exit --exit-code-from ros2
```

ROS 2 Lyrical(우분투 26.04) 컨테이너에서 빌드와 스모크 테스트를 수행한다.

더미 로봇으로 분리수거 전체 공정을 시험하려면:

```bash
docker compose -f docker/compose.yaml --profile sim run --rm sim
# 전체 품목(can, paper, pet) + 시작 위치 복귀
docker compose -f docker/compose.yaml --profile sim run --rm \
  -e SIM_ITEMS=all sim
docker compose -f docker/compose.yaml --profile sim run --rm \
  -e SIM_SCENE=ambiguous -e SIM_EXPECTED=false sim
```

맥 브라우저에서 손목 카메라·맵·관절 상태를 보려면:

```bash
scripts/watch_mission.sh
# http://localhost:8097
```

## 안전 기본값

현재 스텁은 모델·장비가 없을 때 다음처럼 동작한다.

- VLM: `DEFERRED` → 상태머신 `ABORTED`
- 3D: `location_failed` → `ABORTED`
- VLA: 범위/프레임/단위 위반 시 `accepted=false`
- 조작: `manipulation_done=false`

일부러 실패하게 만든 것이다. 실제 모델을 붙이면서 하나씩 교체한다.
