# NAV-14B-01 — 14번 B: 실제 지도 B로 Nav2 격리 모의 실행 범위 요청 (2026-12-09, Claude)

**요청:** 아래 범위로 새 파일을 만들어 PC 모의에서 RPP 1회, 그다음 DWB 1회를 실행해도 되는지 판정해 주세요. 승인 전 코드는 0입니다.

- 범위:
  - 모의만: 도메인 77(필요 시 78), LOCALHOST.
  - Pi·실물·도메인 23·GPU·다운로드·튜닝·본 비교는 0.
  - 결과는 "모의 통과"로만 표기합니다.
- 전제 조건(L3-45 Q3, L3-46 R3·R4, 14번 A L3-48):
  - 14번 A `artifacts/realmap_world_v1/B` 완료.
  - R3(외곽 넓힘 .064→.127)·R4(carry_evidence_v3) 반영 완료(0-ED). 다만 운반 게이트는 이번 빈 손 Nav2 주행에는 쓰지 않고, 쓰지 않는다는 사실을 기록에 남깁니다.

## 새 파일만 (기존 lidar_explore_mock.py·compare_dwb_rpp/*·nav2_lab*·nav_bridge.py·pi_exec_cont.py 불변, SHA 기록)
1. **`nav_cfg/realmap_nav_v1/realmap_mock.py`**: 기존 `Mock`의 하위 클래스입니다.
   - 세계를 `realmap_world_v1/B/collision_grid.npy`(.02 m, 미지=막힘)로 바꿉니다.
   - 라이다는 격자 ray-cast로, 충돌은 차체 사각 footprint와 격자 겹침으로 판정합니다.
   - 오돔 잡음과 range_min은 기존 기본값(.02/.12)을 씁니다. true pose를 JSONL로 남깁니다.
2. **`nav_cfg/realmap_nav_v1/run_realmap_nav.py`**: 기존 compare 도구의 준비, 관측, 지표 모듈을 import만 해서 씁니다.
   - 지도: `B/world.yaml`.
   - params: 기존 `rpp_draft.yaml`/`dwb_draft.yaml` 사본. 지도 경로만 다릅니다.
3. 시험 `test_realmap_nav.py`(ROS 없이): ray-cast, 충돌 판정, 목표 계산, 정리 검증 함수.

## 출발·목표 (prereg, 실행 전 파일 SHA 고정)
- 출발: manifest `start_map` (.1485, .1713, .0087 rad). 출발 차체 여유 .240 m(한 자세 표본).
- 목표: **can 수거함 정면 접근점 1개**.
  - 수거함 명목 중심 (1.7989, .1357), 입구 방향 (−1, −.0087).
  - 앞면 x≈1.70에서 법선으로 .35 m 떨어진 (1.35, .13), yaw .0087 rad(수거함 쪽).
  - 차체 앞 끝과 수거함 사이 여유는 약 .225 m입니다. 수거함 위치는 **"bin 명목"이고 strict 도달 근거가 아닙니다.**
- 기준(12-02 compare와 같음): xy ≤.12 m, yaw ≤.20 rad, 충돌 tick 0, 관측 valid. 결과를 본 뒤 기준을 바꾸지 않습니다.
- 횟수:
  - RPP 1회.
  - 그 회차의 준비가 ready이고 관측이 valid이고 잔류가 0일 때만 DWB 1회.
  - 재실행·튜닝은 없습니다. 실패하면 원인을 14번 A 규칙대로 나눠 보고합니다: (i) 수거함 명목 기하 (ii) 미지=막힘 가장자리 (iii) 제어기.

## 격리·명령 경로 검증 (L3-45 Q3 요구)
- **도메인 격리.**
  - 시작 전: 도메인 77에서 `ros2 node list`가 빈 목록이어야 합니다.
  - 시작 후 자기 프로세스마다 `/proc/<pid>/environ`의 ROS_DOMAIN_ID=77을 확인합니다. 23이나 다른 값이면 즉시 정리하고 무효로 처리합니다.
- **PC /cmd_vel 0.**
  - 경로: Nav2 → `/nav_cmd_vel` → nav_bridge → `/robot_task` → 모의 Pi(`pi_exec_cont.py`) → `/cmd_vel` → 모의 로봇.
  - 실행 중 1 Hz로 `/cmd_vel` 발행자 목록을 확인합니다. **발행 노드가 모의 Pi 실행기 하나뿐**이 아니면 즉시 무효로 처리합니다. 관측 노드는 발행자를 만들지 않습니다(기존 compare_observer와 같음).
  - Nav2 controller_server와 velocity_smoother의 출력이 `/cmd_vel`이 아니라 `/nav_cmd_vel`인 것도 시작 전에 확인합니다.
- **정리.** 자기 PGID만 정리하고, 남은 PID 0을 확인합니다.
  - 모의 정리는 `nav_cfg/mock/stop.sh`(environ 도메인 검증)를 씁니다.
  - 이름으로 종료하지 않습니다(`pkill -f` 금지).
  - 임시 폴더를 삭제하고 기록합니다.
- GPU를 쓰는 작업(학습·Ollama 적재·Isaac)이 없을 때만 실행합니다. Nav2 자체는 CPU만 씁니다.

## 보고
- 표 하나에 다음을 넣습니다.
  - 준비 시간.
  - action 결과.
  - 실제 xy·yaw 오차, 충돌 tick, 표본 최소 여유, 주행거리·회전량.
  - 명령 간격 p95/max.
  - `/cmd_vel` 발행자 검사 결과, 도메인 검증, 정리 잔류.
- overview 그림(경로와 격자).
- "모의 통과"만 표기하고, 실물 Nav2 근거와 나눕니다.

## 참고 (사용자에게도 알림)
- 팀원 브랜치 `feature/simulation-vla`의 Nav2 실물 미션은 PC에서 `/cmd_vel`을 직접 발행합니다(mission.py:191, precise_dock.py:559, ros_student.py:258, 도메인 51). 이는 우리 규칙(PC /cmd_vel 금지)과 충돌하므로, 그 실행기를 우리 로봇에 쓰려면 사용자와 팀이 결정해야 합니다.
- 팀 평가표에 SLAM·Nav·장애물 항목이 있지만, 이 모의는 실물 증빙이 아닙니다. 실물 Nav2(→/robot_task)는 별도 Lv3 요청과 "로봇 사용 가능" 알림이 필요합니다.
