# R3 세운 초코에몽 잡기 시도 — `grasp_try` 설계 (L3-52 P3·P4, 2026-12-08, 세션 「VLA 261208 1」)

**범위:** 설계·코드·모의까지. **실물 0.** 결과 문구는 항상 "가능 여부 관찰, 실행 근거 아님". C6·VLA 경로 안 씀.
**순서(Lv3 P4):** 코드·모의 시험 → Lv3 확인 + **ToCodex 검토(필수)** → 영수증 설치 → 사용자 "로봇 사용 가능" → 실물 담당 명령서.

## 1. 도구 — v13p (v13m byte 보존)
- `artifacts/pi_capture_release_v13p/`: v13m 폴더 복사 후 `r6_capture_move.py`에 kind `grasp_try`만 추가. unfold·fold·probe 동작은 바이트 수준이 아니어도 **같은 함수·같은 상수**(diff로 보고).
- 상태 기계: `grasp_try`는 **마지막 성공이 unfold(capture_pose_reached)일 때만 시작**한다. 끝에 촬영 자세로 돌아오면 결과 `capture_pose_returned`. 돌아오지 못하면 hold + state 잠금(지금 unfold 실패 잠금과 같은 방식). 그 뒤 fold는 기존 규칙(마지막 unfold 성공 또는 grasp_try 성공 뒤)만 허용.
- 하트비트·버스 주인: v13m이 이미 하트비트를 직접 내고 "다른 하트비트 원천이 있으면(연결 플래그 1) 거부"한다 → overlay/ros2_control이 살아 있으면 시작 거부. 그리퍼도 같은 경로로만 쓴다(쓰는 쪽 하나).

## 2. 그리퍼 쓰기 — OpenCR control table SDK 경로(Dynamixel 직접 금지)
근거 = **후보 소스**(FW_GOAL_SYNC_AUDIT와 같은 단서: 실제 탑재본과 같다는 증명 없음):
`artifacts/codex_arm_smooth_recheck_20261208/turtlebot3.cpp`(Version V221004R1), `~/.arduino15/packages/OpenCR/hardware/OpenCR/1.5.3/libraries/turtlebot3_ros2/src/turtlebot3/open_manipulator_driver.cpp`, PC 드라이버 `turtlebot3_manipulation_hardware/src/opencr.cpp`·`opencr_definitions.hpp`.

| 항목 | 주소 | 형 | 쓰기 조건 / 단위 |
|---|---|---|---|
| 그리퍼 목표 위치 | 216 | int32 tick | 221 = 1 커밋. 펌웨어는 `get_connection_state_with_ros2_node()`(하트비트 창) 안에서만 Dynamixel ID 15 GOAL_POSITION으로 보냄 |
| 그리퍼 현재 위치 | 240 | int32 tick | 읽기 |
| 그리퍼 현재 전류 | 272 | int16 | 읽기, 2.69 mA/단위(v13m MA_PER_UNIT과 같음) |
| 그리퍼 profile acc / vel | 300 / 324 | int32 | 305 / 329 커밋. v13m은 이 둘을 **쓰지 않음**(부팅 값 그대로). grasp_try도 쓰지 않음(제안) |
| 그리퍼 목표 전류 | 340 | int16 | 343 커밋 → Dynamixel GOAL_CURRENT. PC 드라이버는 활성화 때 80(≈215 mA)을 씀 |
| 배터리 전압 | 42 | uint32 ×100 | 읽기(시작 하한 검사) |
- 위치 단위: m(손가락 이동) = rad × (−0.015)(`RAD_TO_METER`), rad↔tick은 관절과 같은 변환(`convert_radian_to_tick`).
- **목표 전류(340)는 전류 기반 위치 모드(5)에서만 제한으로 작동한다.** 모드 레지스터는 OpenCR 표에 없어 이 경로로 읽을 수 없다 → **모드 미확인**. 그래서 닫힘 전류 상한은 340에 기대지 않고 **소프트웨어 감시**(272를 주기적으로 읽어 상한 넘으면 즉시 그 자리 위치로 목표 재설정 = hold, 그다음 열기)로 강제한다. 340 쓰기 여부는 Q-R3a.

## 3. 계획(SHA 연결) — 경유점
촬영 자세(확인된 present) → ① j1 정면(bearing 0) → ② 접근: 잡기 자세 위 .06 m(그리퍼 열림) → ③ 수직 내림(.005 m 간격) → ④ 닫기 → ⑤ 판정 → ⑥ .02 m 들기 → ⑦ 같은 자리 .02 m 내리기(놓기) → ⑧ 열기 → ⑨ .06 m 올림 → ⑩ 촬영 자세 복귀.
- ⑤ 판정 실패(아래 §5)면 ⑥⑦ 건너뛰고 ⑧⑨⑩.
- 경유점마다 관절 걸음 ≤ .05 rad(h0 prereg와 같음), v13m과 같은 커밋·되읽기·전류 감시. 계획 JSON(schema `r6_capture_move_plan_v2`, kind `grasp_try`)에 경유점·그리퍼 목표·기대 전류·FCL 요약을 넣고 SHA를 영수증에 묶는다.

## 4. 후보 자세와 안전 계산(P4)
- 출발 후보(구 그리퍼 모형, standing_h0_v1): vertical, frac .85~.90, phi .03~.10, r .31~.32, bearing 0. 예 q = [0, 1.0097, .0236, −.9333].
- **재계산(새 스크립트 `grasp_try_plan_v1.py`, prereg 먼저):** gripper_model_v2(c = 2 mm)로 경유점 전부와 보간 구간에서
  - 손가락–바닥, 손가락–물품(접근 중 ≥3 mm, 잡기 정지 위치 = 물품 폭에서 접촉), 팔–차체, 라이다 75/83/91(≥10 mm).
  - **처짐 섭동:** j2~j4 각각 −20/0/+20 tick 조합 27개 전부에서 손가락–바닥 ≥ 10 mm. 미달 후보는 버림.
  - 결과가 0이면 R3 명령서는 쓰지 않고 그 사실을 보고한다.
- 물품은 운영자가 로봇 앞 r(후보 값)·bearing 0에 세워 둔다(운영자 배치 기록, 관측 근거 아님). 시도 직전 D435 사진 1장 저장(근거 아님).

## 5. 닫힘 판정
- 닫힌 뒤 손가락 끝 간격 w_c(240 → 간격 변환, gripper_model_v2 close_on과 같은 식)가 [물품 폭 − 여유_lo, 물품 폭 + 여유_hi] 밖이면(헛잡음 = 너무 닫힘, 과닫힘/미닫힘 포함) **들지 않고 연다.** 여유 값은 prereg에 고정(제안 lo = 6 mm, hi = 2 mm; 초코에몽 50/37 mm 면, 마주 보는 면은 운영자 배치 기록).
- 닫는 동안 그리퍼 전류 > 영수증 상한 → hold → 열기.

## 6. 영수증(v13p `operation_approval.json` 초안, 설치는 Lv3·Codex 뒤)
`grasp_try: {plan_sha256, max_joint_current_ma, max_gripper_close_current_ma, battery_min_v, budget_per_boot: 1, attempts_max: 1, automatic_retry: false, start_requires: "last unfold success (capture_pose_reached)", end: "capture_pose_returned or hold+lock"}`
- 배터리 하한(제안 12.0 V, 0-EQ 실측 12.37 V 정상 기준) 미만이면 시작 거부.
- 기록: 전압(시작·끝), 관절 4개·그리퍼 전류 시계열, 그리퍼 위치, 판정, D435 사진 경로.

## 7. 운용 규칙(0-EP/0-ES 그대로)
펴진 뒤 10분 안, 받침 준비, 문제 때 Ctrl+C → hold → 받치기 → OFF. 시도 1회(사전 고정), 자동 재시도 없음.

## 8. 모의 시험(코드 뒤)
가짜 OpenCR(기존 v13m 시험의 가짜 장치 확장): 정상 / 하트비트 원천 중복 거부 / 마지막 unfold 아님 거부 / 배터리 하한 거부 / 닫힘 전류 초과 → hold·열기 / 닫힘 폭 범위 밖 → 들지 않고 열기 / 복귀 실패 → 잠금 / 그리퍼 221 커밋이 하트비트 창 밖이면 거부 / 기존 unfold·fold·probe 시험 그대로 통과.

## 9. Lv3 확인 요청
- **Q-R3a:** 340(목표 전류) 쓰기 — (i) 쓰지 않음(부팅 값, 소프트웨어 감시만) / (ii) 영수증 값으로 1회 쓰고 되읽기. 모드 미확인이라 (i) 권장.
- **Q-R3b:** 닫힘 판정 여유 lo 6 mm·hi 2 mm, 배터리 하한 12.0 V를 prereg 값으로 써도 되나.
- **Q-R3c:** 코드 착수 전 이 설계로 확정하나(새 세션에서 코드·모의 → L3-54).

## 10. Lv3 L3-53 확정 조건 G1~G6 (2026-12-08) — 위 본문보다 우선
- Q-R3a = (i). **G1** 340은 쓰지 않는다. 시작 전에 340을 **읽기만** 해서 기록(쓰기 0). 같은 부팅에서 overlay가 80을 썼을 수 있으므로 "부팅 값"이라고 단정하지 않는다.
- 배터리 시작 하한 12.0 V 승인. **G5** 실행 중 11.5 V 미만이면 즉시 hold + 정지 → 운영자가 받치고 OFF. 관절 전류 상한은 기존 영수증 체계(≤900 mA).
- **G2 닫기(§5 대체):** 닫기 목표 = 물품 폭 − 10 mm(prereg). 접촉 판정 = 그리퍼 전류 ≥ 접촉 임계, 또는 위치 변화 < 임계가 N회 연속. 접촉하면 즉시 목표를 현재 위치로 다시 씀(hold, 조임 제한). 빈손이면 폭−10까지 닫혀 w_c < 폭−6 → 실패·열기. **성공 = w_c ∈ [폭−6, 폭+2] 그리고 접촉 이벤트 있음.** prereg 고정: 감시 주기(목표 ≤20 ms, 실제 주기 기록), 접촉 임계, N, 닫기 최대 시간. 상한 초과는 hold → 열기. 모의 시험에 빈손 닫힘 → 실패·열기, 접촉 → 목표 재설정 추가.
- **G3 배치 오차:** 손가락–물품 FCL(내림 중 ≥3 mm)을 배치 오차 r ±10 mm·옆 ±10 mm·yaw ±10° 조합 전부에서 통과해야 후보. 통과한 범위를 명령서의 배치 허용치로(바닥 표시). 그리퍼 벌림 실측 72.5 mm 사용.
- **G4:** ① 촬영 자세 j1 ≈1.333 → 0 회전과 ⑩ 복귀 스윕을 보간 FCL에 넣음(라이다 75/83/91·차체). 처짐 ±20 tick 27조합은 손가락–바닥과 ③④ 정지 자세의 손가락–물품에도.
- **G6 순서:** grasp_try_plan_v1 prereg → 계산(결과 0이면 명령서 없이 보고) → v13p 코드·모의 → Lv3 + ToCodex 필수 → 영수증 → "로봇 사용 가능" → 실물 담당. v13p 구현은 새 세션 가능. 다음 번호 L3-54.
