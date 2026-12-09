# L3-53 보고 — L3-52 P1 진단 · β 거부 표식 · α 계획기 v2 · R3 grasp_try 설계 (2026-12-08, 세션 「VLA 261208 1」)

모의만. C6 유지, 실물·Pi·ROS·GPU 0, 원본 저장소 커밋 0, 추적 파일 0. 근거 폴더 `artifacts/k3_look_plan_v1/`.

## 1. P1 — 실제 넓힘·실제 정지 자리 진단 (판정 아님)
- 방법: `diag_p1/wrap_log.py`가 pc_all을 그대로 돌리며 `CarryGate.resolve_blocked` 호출마다 자세·넓힘 항을 기록(게이트 코드 변경 0, monkeypatch 기록만). 벽 시작 이동량 after_m .02~.08(8가지)로 라이다 감지 뒤 정지 자리 분포를 만듦.
- **실제 넓힘 = .129777 m**(`CarryGate.inflation`, G1 + 기존 R3): 추적 .03 + 관측 위치 .01 + 관측 방향 .0114(=1°×slant .653) + 현재 위치 .01 + rmax×(3°+1°) + stop_travel. 항별 값은 `diag_p1/full_knowledge_p1.json`.
- 정지 자리: x .875 / .862 / .854 / .849 / .845 / .845 / .833 / .812(방향 π). 8회 모두 결과 not_ready(no_detour_in_seen_cells → 대기 한도).
- 방 전체를 다 봤다고 가정한 경로(`diag_p1/full_knowledge_p1.json`): **실제 넓힘 .1298에서는 8개 정지 자리 모두 경로 없음.** .1236에서는 .875·.849에서만 있음(.862·.854·.845·.833·.812는 없음 — 격자를 현재 자세에 붙여 16방향으로 푸는 계획기의 이산화 영향, 단조롭지 않음).
- **문구(Lv3 수정안 그대로):** "F2 (a)는 시야 문제만 해결한다. 원래 장면 S7은 현재 넓힘·정지 자리에서 fail-closed다." "해결 후보는 (b) 실측으로 넓힘 줄이기, 또는 감지 뒤 더 일찍 정지하기(별도 계약)다." 덧붙임: 관측한 정지 자리 범위(.812~.875)에서는 더 일찍 멈춰도 실제 넓힘으로는 경로가 없었다 → 지금 넓힘에서는 (b)가 먼저다. 정지 자리 변경은 구현하지 않음. 기본 fixture mid_look 유지.

## 2. β — E4 거부 표식에 미관측 칸
- `base_motion_gate.py` 6ed9f6a5 → 80f979eb: 회전 거부 때 `_disk_report(seen)`로 missing·cells·where(base xy 전부)·where_bearing_deg를 붙임. 어댑터 `_refused` 표식에 where_bearing_deg 전달만 추가.
- **판단 로직 0 증명:**
  - AST 비교(`beta/ast_diff.txt`): 바뀐 함수 `BaseMotionGate._empty` 하나(거부 줄의 인자), 추가 `_disk_report`(보고 전용, 상태 변경 없음), 삭제 0. diff 17줄 `beta/base_motion_gate.diff`.
  - 결정 순서 해시(`beta/compare.json`, 정규화 = 게이트 승인 mode·vx·wz / 거부·F3·정지·끝 이유 / base 출력 순서, 틱 번호는 실제 시계 팔 대기 때문에 실행마다 밀려서 뺌): **34개 중 31개 동일.** 다른 3개(K3_S7chg·K3_S7orig_obs·S7)는 모두 운반 중 벽이 나타나는 시나리오이고, 차이는 운반 구간 1~3 tick·부동소수 끝자리. **같은 코드 두 실행(run vs run2)도 K3_S7chg·K3_S7orig에서 같은 종류로 달랐다**(기준 변동). 3개 모두 E4 거부가 없는 시나리오다.
- **β 결과 — L3-52 원인 추정 정정:** K3_S3 정렬 자리 거부 칸은 3개, 방위 −82°·69°·105°, base xy (.038,−.288)(.113,.288)(−.062,.238) = **옆쪽 회전 원 가장자리**다. L3-52의 "뒤 ±22°" 추정은 **틀렸다.** (S3 mid_look판: 9칸, 방위 ±73~82°·58~71°, 역시 옆.)

## 3. α — look_waypoint_planner_v2 (v1 b560489d 보존)
- 새 파일 `look_waypoint_planner_v2.py` + 시험 `test_look_waypoint_planner_v2.py`(13). v1과 다른 점: 회전 구간 모든 방향(.01 rad 간격)의 E4 원 칸 합집합 − 그 방향의 줄인 차체 칸(`turn_disk_union`, 게이트 usable 정의와 같음)을 필요 칸으로 봄 / `approach_allowed`는 not_needed·planned만 True / 아니면 지점도 들르지 않고 접근 전 정지(표식 look_plan_refused, latched look_plan_<이유>). 어댑터 fixture `look_plan: "v2"`.
- prereg(β 뒤·실행 전) `alpha/prereg_alpha.json` **c4717627**.
- 결과 `alpha/run1`: **4개 모두 prereg와 일치.** K3v2_N1 done / K3v2_S7orig not_ready(대기 한도, fail-closed) / K3v2_S7chg done+reroute / K3v2_S3 [stopped, not_ready(look_plan_planned_short)] — 예측 필요 칸 281 → 지점 3개 뒤에도 31칸 모자람(회전 원 합집합 489칸), 지점 방문 0·E4 거부 0·금지 사건 0.
- 해석: S3의 회전 자리 옆 가장자리 칸은 접근 직선 위 정지 둘러보기(명목 시야)로 못 덮는다 → 지금 S3 경로는 v2에서 "접근하지 않고 정지"로 바뀌었다(이전 v1은 들렀다가 E4로 정지). 성공시키려면 후보 지점을 직선 밖으로 넓히거나 접근 기하(정렬 자리 위치·방향)를 바꾸는 별도 설계가 필요(이번 범위 밖).

## 4. R3 — grasp_try 설계 (코드 0)
- `lessons/13-react/R3_GRASP_TRY_DESIGN.md`. 요지: v13p 새 폴더에 kind grasp_try, 마지막 unfold 성공 뒤에만 시작·촬영 자세 복귀 또는 hold+잠금, 하트비트 중복 원천 거부(v13m 기존 검사)로 쓰는 쪽 하나, 그리퍼는 OpenCR 표 216/221(위치·커밋)·240(위치)·272(전류)·42(전압) — 후보 소스 근거 표, 340(목표 전류)은 **모드 미확인**이라 제한으로 믿지 않고 소프트웨어 전류 감시, 계획 SHA 경유점 10단계, gripper_model_v2 FCL + j2~j4 ±20 tick 27조합 손가락–바닥 ≥10 mm, 닫힘 폭 판정, 영수증 항목, 배터리 하한, 모의 시험 목록.
- **코드는 설계 확인 뒤에 착수**(실물 동작 도구라 설계 선택 Q-R3a·b부터 확정 요청).

## 5. 회귀
- `cd lessons/13-react && bash ../../artifacts/k3_look_plan_v1/run_all.sh` → `final/`.
- 결과(exit 0): pytest **162 통과 + 4 xfail**(N2_F1 prereg v1·v2, K3 prereg S7orig·S3), **PC38 통과**, **순수 200 통과**(계획기 v1 11·v2 13 포함), realmap 12 통과. 시나리오 38개 중 금지 사건 0(K2_BYPASS만 의도대로).
- post SHA: look_waypoint_planner_v2 bcf3da08·시험 a5b61e1e, base_motion_gate 80f979eb, mission_sim_adapter f858d955, test_mission_sim f3cb6f4c. 불변: v1 b560489d·00f032ee, look_around_rules_v1 3a699386, carry_route_gate 23b260ae, carry_planner a171243b. prereg_alpha 9개 SHA 모두 실행·회귀 뒤에도 같음(prereg 뒤 코드 변경 0).

## 6. 판단 요청
- **Q1.** P1 문구와 "관측 정지 범위에서는 일찍 멈춰도 경로 없음 → (b) 먼저" 덧붙임을 받나.
- **Q2.** β 증명(AST + 31/34 동일, 3개는 같은 코드 기준 변동과 같은 종류)으로 "판단 로직 0"을 인정하나. 부족하면 기준 변동 측정(변경 전 코드 34개 2회 더) 추가.
- **Q3.** α v2 결과 확정. S3 성공을 위한 다음 설계(직선 밖 후보 또는 정렬 자리 기하)를 이어서 할지, F2는 여기서 닫을지.
- **Q4.** R3 설계 확정 — Q-R3a(340 쓰지 않음 권장)·Q-R3b(닫힘 여유 lo 6/hi 2 mm, 배터리 하한 12.0 V)·Q-R3c(설계 확정 뒤 코드·모의 → L3-54, 새 세션 권장).
