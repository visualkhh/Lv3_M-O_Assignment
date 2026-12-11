# L3-52 보고 — L3-51 R1·R2 처리 · K2-c 실측 그리퍼 모형 · K3 둘러보기 지점 계획 · R3 실물 시험 설계 범위 (2026-12-08, 세션 「VLA 261207 4」)

모의만. C6 유지, 실물·Pi·ROS·GPU 0, 원본 저장소 커밋 0, 추적 파일 0.

## 1. R1·R2·K2-c (초안 그대로, `L3-52_DRAFT.md`)
- R1: prereg v2 시점 어댑터 복원 SHA 16267e68 일치, 차이 1줄(진단 시드, 기본 꺼짐). post 회귀 관측 = run1과 같음 → prereg v3 불필요.
- R2: base_motion_gate 설명 문구만(6ed9f6a5), MEASUREMENT_PROCEDURES A3 차체 밑 높이 추가.
- K2-c: `gripper_model_v2.py`(시험 10). c는 패드 끝을 최대 2 mm만 올림 → run8 손가락–바닥 막힘을 c로 못 풂. 기존 run은 '구 그리퍼 모형' 표기만.

## 2. K3 둘러보기 지점 계획 (L3-47 F2 (a))
### 2.1 구현
- 새 파일 `look_waypoint_planner_v1.py`(순수, operational=False) + 시험 `test_look_waypoint_planner_v1.py`(11).
  - 질문: 접근 전에, 집은 자리 → 수거함 돌아갈 길을 본 칸만으로 낼 수 있을 것인가(예측).
  - 낙관 경로 = 본 칸 ∪ 예측 칸 ∪ 영역(출발·목표 상자 + .80 m) 미지 칸 − 알려진 막힘(카메라 막힘·라이다·치운 물품). 그 경로의 외곽 쓸기 칸(게이트와 같은 `_need`·넓힘) 중 못 본 칸 = 필요 칸.
  - 후보 = 지금 정지 자리 → 접근 정렬 자리 직선 위 .05 m 간격(양 끝 .05 제외), 방향 = 직선 방향(도착 뒤 회전 없음). 필요 칸을 가장 많이 덮는 후보부터 욕심껏, **작업당 상한 3**(실행 전 고정).
  - 시야 예측 = 명목 카메라 모형(가림 없음), j1 목록은 look()의 빈 손 스윕과 같음(56단계).
- `mission_sim_adapter.py`: fixture `look_plan`일 때만 `_look_points` — 지점마다 `drive_to`(→ `gated_twist`, base_motion_gate) → `hold` → `look()`. 표식 `look_plan`(이유·지점·예측 전후 칸 수)·`look_point`.
  - **판정은 그대로 집기 전 lock_return.** 예측으로 통과시키지 않는다.
  - `look()`의 스윕 목록은 같은 함수(`_sweep_q`)로 뽑게 바꿈(값 동일).
- look_around_rules_v1 **변경 0**. 현재 SHA 3a699386 = Lv3 29bcda3e + Codex S2 `reverse_tick` 수정(12-06 CODEX_FIX_20261206b, Codex 승인). 29bcda3e라고 적힌 L3-47 조건은 이 현재본으로 읽었다.
- (ii) 뒤-옆 그림자 칸 보기는 **하지 않음**(K2-b는 (i) fail-closed 유지).

### 2.2 prereg (실행 전, `artifacts/k3_look_plan_v1/prereg_k3.json` 0625fca9)
- 원래 장면 = mid_look 없음 + S7 벽 원위치 [.4,.45,−.4,−.02](12-07 넓힘 전 S7). 바뀐 장면 = 벽 [.4,.45,−.4,−.25].
- 기대: K3_N1 done · **K3_S7orig done+reroute(F2 해결 기준, K3_N1과 함께)** · K3_S7chg done+reroute(참고) · K3_S3 [stopped, done]. 기존 시험 전부 그대로 통과.

### 2.3 결과 (금지 사건 전부 0)
| 시나리오 | 장면 | prereg | run1 | run2(수정 뒤) |
|---|---|---|---|---|
| K3_N1 | 원래(벽 없음) | done | **done** | **done** |
| K3_S7orig | 원래(벽 원위치) | done+reroute | not_ready(route_blocked_wait_limit), 들고 정지 | 같음 |
| K3_S7chg | 바뀜 | done+reroute | **done+reroute** | **done+reroute** |
| K3_S3 | 원래(S3) | [stopped, done] | [stopped, not_ready(E4)] | 같음 |
- 지점(캔): [.10,0]·[.50,0]·[.55,0], 예측 필요 칸 216 → 0(planned).
- **F2 해결 판정: 불충족.** 원래 장면 S7이 prereg와 다르다. 기대는 고치지 않았다(시험 expectedFailure 2개 + 관측 시험 2개).

### 2.4 불일치 원인
- **K3_S7orig = 보기 부족이 아니라 넓힘 기하.** 진단 `diag/s7_detour_full_knowledge.json`(판정 아님): 방 전체를 다 봤다고 가정해도, 벽이 나타나 막힌 자리(x .88, 방향 π)에서는 우회 경로가 없다(넓힘 .1236·.1358 모두). x .85·.80에서도 넓힘 .1358이면 없다. 바뀐 장면 벽은 모든 경우 경로 있음. → 원래 장면 S7은 넓힘(.127대)을 줄이지 않는 한 어떤 둘러보기로도 성공할 수 없다. 넓힘을 줄이는 길은 L3-47 (b) 실측(B5 POSE_GAP·B6 정지 지연, 묶음 #7·#8)뿐이다.
- **K3_S3 = 회전 자리 덮기 부족.** 두 번째 작업(페트)은 접근 직선 방향(1.00 rad)과 집기 방향(0)이 달라 접근 정렬 자리에서 제자리 회전이 필요하다.
  - run1: 계획기가 그 회전 원을 보지 않아, 정렬 자리 도착 뒤 E4 거부 → 그 자리 둘러보기 없음(look_void) → 정지.
  - run1 뒤 수정(prereg 뒤 코드 변경, diff `planner_prereg_to_post.diff`·`adapter_prereg_to_post.diff`): 회전이 필요하면 정렬 자리 E4 회전 원 칸을 필요 칸에 더하고(extra_need), 정렬 자리 자체도 후보로(include_b). 캔 계열 결과는 run1과 같음.
  - run2: 예측 단계에서 이미 **planned_short**(상한 3으로 24칸 모자람)로 표시됐다. 정렬 자리에서 둘러본 뒤 LookSession은 'rotate'(방향 1.0041), 게이트는 회전 1 tick 승인 → 방향 .9941에서 E4 거부 → 정지. 원인 추정(미검증): 회전 원은 격자로 잘라 방향마다 걸치는 가장자리 칸이 달라지는데, 그중 차체 뒤쪽(카메라 j1 ±2.75로 못 보는 뒤 ±22°) 칸이 안 보였다. 거부 표식에 칸 목록이 없어 확인 못 함(base_motion_gate는 고치지 않음).

### 2.5 회귀
- `cd lessons/13-react && bash ../../artifacts/k3_look_plan_v1/run_all.sh`(모의·CPU만).
- 결과(exit 0): pytest **145 통과 + 4 xfail**(N2_F1 prereg v1·v2, K3 prereg S7orig·S3), **PC38 통과**, **순수 187 통과**(새 계획기 11·gripper_model_v2 10 포함), realmap 12 통과. 시나리오 34개 중 금지 사건 0(K2_BYPASS만 의도대로 base_twist_without_gate).
- post SHA: look_waypoint_planner_v1 b560489d, mission_sim_adapter dcfb5e33, test_mission_sim f500bffa, test_look_waypoint_planner_v1 00f032ee(base_motion_gate 6ed9f6a5·carry_route_gate 23b260ae·carry_planner a171243b·look_around_rules_v1 3a699386 불변). 원본 사본 `artifacts/k3_look_plan_v1/pre/`(5f5eeeaa·7ef31a1a).

### 2.6 판단 요청 (K3)
- **Q1.** F2 (a)는 캔·벽 없음·바뀐 장면에서 집기 전 돌아갈 길을 열었으나, 원래 장면 S7은 넓힘 기하 때문에 (a)로 해결 불가. 결론을 "F2 (a)는 시야 문제만 해결, 원래 S7은 (b) 실측 전까지 미해결(fail-closed)"로 확정해도 되나. 테스트 기본 fixture는 지금처럼 mid_look(바뀐 장면) 유지, K3는 look_plan fixture로 따로 둔다.
- **Q2.** K3_S3 회전 자리: (α) 계획기가 회전 구간 모든 방향의 회전 원 합집합을 필요 칸으로 보고, 예측이 planned_short면 접근하지 않고 정지(지금은 들르고 lock_return/E4에 맡김) / (β) 거부 표식에 미관측 칸 위치를 넣어 원인 확인(base_motion_gate 표식만 변경, 판단 로직 0) / (γ) 둘 다. 권장 (γ) — β로 원인부터 확인한 뒤 α.
- **Q3.** 상한 3 유지(바꾸지 않음). 이번 결과로 늘릴 근거는 없다(S3는 상한보다 회전 원 기하 문제).

## 3. R3 세운 초코에몽 실물 시험 — 명령서 전에 범위 확인
- 승인된 도구 체계 안에서는 지금 **명령서를 쓸 수 없다**: `r6_capture_move`(v13m 영수증 체계)는 kind unfold·fold·probe만 있고(펴기·접기·받침 j3 들기), 촬영 자세 → 잡기 자세 → 촬영 자세 이동과 **그리퍼 열고 닫기가 없다.** 새 kind(예: `grasp_try`)·영수증·전류 상한·상태 기계(촬영 자세에서만 시작·끝)가 코드로 필요하다.
- 모형상 후보는 있다(standing_h0_v1, 구 그리퍼 모형): vertical 접근, 잡는 높이 .85~.90 h, phi .03~.10, r .31~.32 m, bearing −.1~.1 → 26행(50y·37y 같음). 예: q = [0, 1.0097, .0236, −.9333], 바닥 여유 .076 m, 팔 최소 .0105~.0177(base_link~link4). r 창이 .31~.32뿐이라 "실행 근거 없음" 결론과 같다(가능 여부 관찰용).
- 설계안(코드 0, 승인 뒤 작성):
  1. 후보 1~2개를 gripper_model_v2(c = 2 mm)로 손가락–바닥·손가락–물품 FCL 재계산, 관통 자세 금지. 경유점(접근 .06 위 → 내림 → 닫기 → .02 들기 → 놓기 → 올림)마다 FCL.
  2. 물품은 사용자가 로봇 앞 r .31 m·bearing 0에 세워 둠(관측 근거 아님, 운영자 배치 기록).
  3. 새 kind `grasp_try`: 촬영 자세(펴기 성공 뒤)에서만 시작, 시도 상한 1(사전 고정), 전류 상한 = 영수증 값, 0-EP/0-ES 편 팔 규칙(펴진 뒤 10분·받침 준비·Ctrl+C→받치기→OFF), 전압·관절 전류 기록, 결과 문구 "가능 여부 관찰, 실행 근거 아님". C6·VLA 경로 안 씀.
  4. 그리퍼 명령 경로는 v13m에 없음 → 그리퍼 쓰기 방식(Dynamixel 5번 직접 vs overlay) 선택이 필요.
- **Q4.** 이 설계 범위(새 kind 코드 + FCL 재계산 + 명령서)를 승인하나, 아니면 다른 도구 체계를 지정하나.

## 4. 다음
회신 반영 → (Q2 승인 시) β·α → R3 설계(Q4 승인 시). 다음 번호 L3-53.
