# 03. 시험 · 측정 · 지표

> 발제문 2-4 규칙에 따라 **연습 / 평가용 단위 시험 / 평가용 전체 공정 시험**을 나눈다. 시험 전에 회차 ID · 용도 · 기대값을 정하고, 끝난 연습 회차를 나중에 평가용으로 바꾸지 않는다.
> 표시: **실물** = 실제 로봇 · 센서 / **오프라인** = 실물 사진 · 기록으로 PC에서 계산 / **모의** = mock · 시뮬레이션.

## 1. 현재 근거 요약

| 기능 | 근거 | 구분 | 결과 | 위치 (`ros2_ws/src/` 기준) |
|---|---|---|---|---|
| 물품 검출(YOLO11n, 5클래스) | 채택 기준 A1 ~ A6 | 오프라인 | 1. EB-360 콜라 재현율 1.000(15장), 없는 장 오검출 0.000(44장)<br>2. val 클래스별 재현율 0.977 ~ 1.000, mAP50 0.994<br>3. 4.8 ms/장(GPU) | `artifacts/yolo_item_v1/RESULTS.md` |
| 〃 한계 | 가까운 거리 | 오프라인 | EB-480c 재현율 0.266. 정밀 재기 단계 0.278, 운반 단계 0.000이라 찾기 확인에만 쓴다 | `lessons/13-react/YOLO_NEAR_PLAN_20261210.md` |
| 학습 자료 | 원주 촬영 3,479장 | 실물 라벨 | 사용자가 모든 장의 상자를 검토했다(수정 304) | `artifacts/orbit_share_v1/`, `artifacts/orbit_train_v1/review/` |
| YOLO 실물 판정 | 사진 메타 `*yolo_*.json` 5건 | **실물** | 응답 147 ~ 151 ms. 포켓볼 찾기에서 초코에몽 후보 2개를 3/3장으로 빼고 포켓볼을 통과시켰다 | `artifacts/demo_photos/launch_261211131718/` |
| 3D 위치 | 치수 재기, 재측정 이동 | 오프라인(실물 깊이) | 1. 세운 콜라 폭 +2.0 mm(p90 +3.6), 높이 ±2 ~ 3 mm | `artifacts/trash_shape_o1_v2/` |
| 카메라 보정 | 바닥 평면 맞춤 53장 | **실물** | pitch 4.35°(sd 0.4°). 보정 뒤 바닥 기울기 0.2 ~ 0.8° | `artifacts/bin_tag_v1/camfix_144026/` |
| 주행 오차 | odom 대 라이다 ICP | **실물** | odom이 회전을 4.6 ~ 5.8% 더 셈(카펫), 후진 −9.6%, 카메라 예측 대 ICP 1.2 cm | `artifacts/seen_floor_v1/` |
| 잡음 판정 | HELD-LIFT 13회 | **실물** | 새 판정 13/13이 사람 판정과 일치(그리퍼 판정만으로는 3/13) | `lessons/13-react/HELD_LIFT_REQUEST_20261211.md`, `artifacts/held_lift_v1/` |
| 팔 펴기 | 보고서 8개 | **실물** | 도달 5, 정지 2(1323 mA hold 1, j3 고착 1), 빈 파일 1 | `artifacts/first_bin_20261210/reports/smooth_front_*.json` |
| Nav2 목표 주행 | NAV-14B RPP · DWB 각 1회 | 모의 | 목표 xy 오차 0.089 / 0.074 m, 충돌 0 | `artifacts/nav14b_v1/` |
| VLA | V0 holdout 1회 | 오프라인 | wz 부호 일치 0.991. vx는 상수 기준선과 같고, grip은 상수보다 나쁨. RESULTS.md에 "실물 판단 근거 아님"으로 적혀 있음 | `artifacts/vla_v0/RESULTS.md` |
| VLA v5 | holdout 1회(2026-12-13) | 오프라인 | 찾기 회전 · 큰 접근 모두 기준선보다 낫지 않음, 수거함 찾기 · 운반은 자료 부족으로 학습 안 함 → **학습 시도 멈춤**(사용자 결정) | `artifacts/vla_v1_team_v5/RESULTS.md` |
| bag 녹화기 | 녹화 도구 시험 | 모의 | 58/58 PASS. 이 도구(`rec_bag`)로는 실물 녹화 0회. 평가 회차 bag은 `mission_all.sh bag`으로 녹화했다(아래 줄) | `artifacts/dataset_rec_v1/test_runs/` |
| 미션 bag 녹화 | `mission_all.sh bag`(MISSION-BAG-01, 2026-12-12) | 모의 · **실물** | 모의: 도메인 78 시험 PASS(`/mission/event` 4개, records·pi_health 생성). 실물: 평가 회차 R1 ~ R4와 무효 R3V2 · R4V 녹화 6회. **카메라 영상 0장**(Pi에 `compressed_image_transport`가 없어 압축 영상 토픽 미발행), R3V2는 녹화기가 정상 마감되지 않아 reindex로 복구 | `lessons/13-react/mission_run_v2/test_mission_bag.sh`, [results/bags/](results/bags/README.md) |
| 지시 해석(LLM) | `llm_mission.py` 대화 13회(12-11) | **실물** | 지시 원문 → gemma4:e4b JSON → 물품 목록. 모호한 지시를 되물은 횟수 22번(예: "우유팩 버려" → "초코맛인가요, 말차맛인가요?"). **평가 회차(12-13)도 LLM 대화로 지시했다**([이슈 #9](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/9)) | `artifacts/llm_mission/*/talk.jsonl`(PC, 저장소 밖) |

## 2. 실물 개발 회차 기록 (연습 — 평가 지표 아님)

- 원자료: Pi `search_spin.py`가 단계마다 남긴 사진 메타 JSON(`ros2_ws/src/artifacts/demo_photos/launch_*/`, 사진 자체는 git 제외).
- 회차 ID: `RUN_ID = %Y%m%dT%H%M%S`.
- 표 생성:
  ```bash
  python3 docs/tools/real_runs.py ros2_ws/src/artifacts/demo_photos > docs/results/real_runs.csv
  ```
- 결과: [results/real_runs.csv](results/real_runs.csv) — 2026-12-10 ~ 12-11, 로봇 23, **67회차**.
- 이 회차들은 개발 · 조정 중에 실행한 **연습**이다. 평가용으로 미리 지정하지 않았으므로 성공률 · 처리량에 넣지 않는다. 기능 동작의 근거로만 쓴다.

**물품을 지정한 `--bin` 회차 43개의 종료 코드**

| 종료 코드 | 0 | 2 | 3 | 4 | 5 | 9 | 13 | 14 | 130 | 기록 없음 |
|---|---|---|---|---|---|---|---|---|---|---|
| 회차 수 | 2 | 4 | 5 | 5 | 6 | 3 | 8 | 6 | 3 | 1 |

- 물품 구성: 세운 콜라 40, 세운 초코에몽 1, 세운 포켓볼 1, 누운 콜라 1.

**대표 회차**

| 회차 ID | 물품 | 종료 | 내용 |
|---|---|---|---|
| 20261211T094239 | 콜라 세움 | 0 | 첫 넣기 성공. inside 0.075 / lateral 0.009 m. 사진 메타 09:42:42 ~ 09:44:29 |
| 20261211T132049 | 포켓볼(라벨) 세움 | 0 | 3품 미션 중 넣기 성공. inside 0.08 / lateral 0.01 m. 13:20:54 ~ 13:23:38. YOLO가 방해물 2개를 뺌 |
| 20261211T131842 | 초코에몽 세움 | 3 | 태그 32 수거함을 세 바퀴 돌아도 못 찾음(수거함 방향 배치 문제) |
| 20261211T132354 | 콜라 누움 | 3 | 후보 0개 |
| 20261211T105913 | 콜라 세움 | 13 | 집기 · 운반 성공, 정렬점 보정 0.354 m · 15°가 한도 초과(긴 회전으로 odom 누적 오차) |
| 20261211T112820 | 콜라 세움 | 13 | 집기 · 운반 성공, 보정 0.014 m인데 라이다 일치율 0.82 < 0.85(뒤에 사람) → 이후 FRONT-FRAC-01로 정면 ±90°만 판정하도록 수정 |
| 20261211T103100 | 콜라 누움 | 0 | 누운 집기(O4) 성공. 집어서 그 자리에 내려놓기까지(`--pick`만) |

- 3품 미션 한 번(launch 261211131718: 처음 보기 3이동 → 초코 → 포켓볼 → 누운 콜라)의 결과는 넣기 1/3이다.
  - PC `mission.jsonl` 원본: [results/practice/20261211T131748/mission.jsonl](results/practice/20261211T131748/mission.jsonl).
  - 물품 구간 시간: 초코 103.8 s(종료 3) · 포켓볼 174.6 s(종료 0) · 누운 콜라 167.3 s(종료 3).
  - 첫 물품 시작부터 마지막 물품 끝까지 8.0분. 처음 보기 3이동 시간은 기록에 없다.
  - 물품 사이에 사람 확인(Enter)이 2번 있었다.
- 평가 회차부터는 실행한 사람이 `mission.jsonl`, `pick_*.json`, 사진(링크)을 [results/rounds/](results/rounds/)`<회차 ID>/`에 모아 올린다.

**PC 미션 실행기 기록(연습, 2026-12-11, 물품 회차 32개)**
- 표: [results/practice_missions.csv](results/practice_missions.csv).
- 생성: `python3 docs/tools/mission_runs.py ~/waffle-mpx-lyrical/artifacts/mission_run_v2 > docs/results/practice_missions.csv`.
- 위 사진 메타 표(67회차)와 겹치는 회차가 있다. 이 표는 PC가 본 물품 단위 결과다.

| 종료 코드 | 0 넣음 | 5 앞 막힘 정지 | 130 사람 Ctrl+C | 3 못 찾음 | 14 누운 물품 재기 실패 | 2 YOLO 도메인 오류(고침) | 13 정렬점 실패 | 4 바퀴 쓰기 오류 | 9 |
|---|---|---|---|---|---|---|---|---|---|
| 회차 수 | 2 | 7 | 6 | 5 | 5 | 3 | 2 | 1 | 1 |

- 물품: 콜라 17(세움 9 · 누움 8), 포켓볼 라벨 세움 7, 초코에몽 8(세움 1 · 누움 7).

**자동 교사 기록(연습, 2026-12-10 ~ 11, 콜라만 43회차)**
- 잡음 19(세움), 누운 콜라 잡음 1.
- 나머지 23: 정지 9 · 못 찾음 4 · 재기 실패 3 · 누운 것 건너뜀 3 · 빈손 2 · 누움 판정 2.
- 원본: PC `artifacts/auto_teach_data/<시각>/ep_*/row.json`(저장소 밖).

## 3. 지표 (평가용 회차 기준)

> "실측" 칸은 2026-12-13 평가 회차의 실제 기록이다([results/eval_rounds.csv](results/eval_rounds.csv)). 전체 미션 E-20261213-R1 ~ R4(+무효 R3V · R3V2 · R4V), 찾기 단위 시험 E-20261213-U01 ~ U16이다. 온창범이 Pi `pick_*.json` · `console_*.log`, PC bag `records/`(talk · mission jsonl) · `bag_info`, 로봇 단계 사진에서 옮겼다(1f999ab).
> 평가 회차는 `search_spin` 98d913fa에서 시작했고 전체 미션 회차 사이에 판이 두 번 바뀌었다([01 §8-1](01_mission_map.md#8-1-평가-회차-중-바뀐-코드)). "근거 · 원인" 칸은 그 판의 코드와 회차 기록이다.

| 지표 | 식 | 실측 | 근거 · 원인 | 우리 연습 실측(평가 아님, §2) |
|---|---|---|---|---|
| 자율 성공률 | 개입 없이 완료가 확인된 전체 공정 평가 회차 ÷ 시작한 전체 공정 평가 회차 | **0 / 4**(무효 R3V · R3V2 · R4V를 넣어도 0 / 7) | 네 회차 모두 첫 물품(콜라)에서 멈춰 Ctrl+C. R1: 세운 초코에몽(.24 m)이 접근을 막고 확인 거리 밖이라 무한 대기. R2: 초코에몽 치우기 집기가 빈손 → 대기, 다시 명령한 뒤 운반 길 상한(12) · 수거함 못 찾음(3 ×2). R3: 찾기 회전 막힘 뒤 물러서기 불가 · J1 보기의 막은 물체 때문에 대기 · 사용자 확인 뒤 콜라를 잡아 운반했지만 정렬점 앞 실제 점에서 무한 대기. R4: 처음 보기 회전이 기억한 세운 콜라로 멈춘 뒤(치지 않음) 물러서기 불가로 무한 대기, 다시 명령은 YOLO 응답 없음(종료 2) | 3품 미션 1회: 넣기 1/3, 물품 사이 Enter 2번 → 자율 완료 0/1 |
| 사이클 타임 | `mission.jsonl` start → end(완료 또는 중단) | 3.4 · 14.6 · 10.7 · 4.4분(R1 · R2 · R3 · R4, **모두 중단까지**. 무효 R3V2 12.1분) | 첫 Pi 실행 → 마지막 기록 시각(csv `start_time` · `end_time`). `mission.jsonl`에는 물품 구간 초만 있어 회차 전체는 Pi 실행 시각으로 잰다 | 3품 미션 1회: 첫 물품 시작 → 끝 8.0분(물품 103.8 · 174.6 · 167.3 s), 처음 보기 3이동 시간 기록 없음 |
| 처리량 | 자율 완료 지시 수 ÷ 평가 회차 사이클 타임 합(h) | **0 지시/h**(자율 완료 0 ÷ 33.1분, R1 ~ R4) | — | 0 지시/h(자율 완료 0) |
| 물품 단위 넣기 | 넣음 ÷ 시도 물품 | **0 / 12**(지시 물품 3품 × 4회차) | 실제로 시작한 물품은 네 회차 모두 콜라뿐이다(`--bin` 실행 10번: R1 1 · R2 4 · R3 4 · R4 1, 넣음 0. R3 · R4의 마지막 1번씩은 시작 거부 2). 포켓볼 · 초코에몽은 시작 못 함 | PC 기록 32 물품 회차 중 2(6 %). 사람 Ctrl+C 6 · 오류 4 포함 |
| 배치 오차 | 목표점 대비 실측(mm), 측정법은 [01 §5](01_mission_map.md#5-판정-성공--실패--미확인) | **측정 대상 없음**(넣은 물품 0) | 코드 계산 lateral 0.009 · 0.010 m, 앞 입구로 밀어 넣으면 안쪽 0.075 ~ 0.08 m(연습) | **줄자 실측 없음.** 코드 계산 lateral 9 · 10 mm(2회)만 있음 |
| 대상 판단 정확도 | (VLM 미사용) 유형별 최초 판단 정답 ÷ max(3, 유효 회차) | **5 / 9**: 정상 3/3 · 모호 0/3 · 부재 2/3(U08 ~ U16) | 모호(같은 종류 2개)는 코드에 보류 동작이 없어 가까운 것을 찾거나(U11 · U15 종료 0) 못 찾음(U12 종료 3) → 모두 오답. 부재 U16은 회전 중 미끄러짐 감시(odom 33.1° 대 라이다 23.5°)로 종료 15 | 모호한 **지시**는 LLM이 22번 되물음. 못 찾음 → 종료 3(팔 동작 없음) 5회 |
| VLA 실행 | 원출력 → 검사 → 실물 실행 · 거부 | **미수행** | main 기준(온창범 구현)의 실물 경로에 VLA 없음, v5는 1회 학습 · 평가에서 기준선 못 넘어 학습 시도 멈춤([01 §4](01_mission_map.md#4-vla-담당-동작)) | 팀 경로 0. 참고: 김민식 학생 VLA 단독 연습(별도 브랜치, 평가 미사용) 실물 집기 126판 중 49(+5?, +5?는 접촉 전류로만 성공이 추정되는 판)([05 §2](05_vla_benchmark.md#2-지금까지의-결과-조건이-서로-다름)) |

계산은 §5 양식 CSV에서 한다. 실패 · 중단 · 미확인 · 개입 회차도 분모에서 빼지 않는다.

## 4. 시험 계획 (11차 회의 2026-12-11 결정: 항목마다 최소 5회)

담당 배정(v1, 2026-12-13 고침): 평가 시험 실행은 온창범(처음 배정 포켓몬 소다 · 대상 판단 김현하에서 바꿈), bag 재생 · 재계산은 김민식(R1 ~ R4 재현, 원 회차와 일치 — [04 §5](04_bag_replay.md#5-재현-결과표)). 지표 계산 · 문서는 김현하.

- "집기 성공" = 잡음 판정 통과 후 들기까지(종료 코드로는 `--pick`에서 0).
- "회수 성공" = `--bin` 종료 0 + 넣은 뒤 사진 확인.
- 아래 "실측" 칸은 12-13 실제 평가 기록이다. 회차별 원본(회차 ID · 종료 코드 · 사진 · bag)은 [results/rounds/](results/rounds/)에 있다.
- 포켓몬 소다 집기 단위 시험 기록은 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)에 첨부했다. 전체 미션에서는 첫 물품(콜라)에서 멈춰 포켓볼은 시작하지 못했다.

| 구분 | 조건 | 횟수(세움 / 누움) | 실측 세움 | 실측 누움 | 담당 | 비고 · 원인 |
|---|---|---|---|---|---|---|
| 집기 | 포켓몬 소다 — 라벨 있음 | 5 / 5 | [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) 첨부 | [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) 첨부 | 온창범 | 누움은 집기 창이 0.32 m 한 점이라 거의 늘 종료 14([이슈 #4](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/4)) |
| 집기 | 포켓몬 소다 — 라벨 없음 | 5 / 5 | [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) 첨부 | [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) 첨부 | 온창범 | 투명 페트는 깊이가 거의 안 잡혀 후보 단계에서 불리(보류) |
| 전체 미션 | 한 번에 3품 | 4 / — | **4회, 넣기 0/3 ×4** — [R1](results/rounds/E-20261213-R1/links.md) · [R2](results/rounds/E-20261213-R2/links.md) · [R3](results/rounds/E-20261213-R3/links.md) · [R4](results/rounds/E-20261213-R4/links.md). 무효 3([R3V](results/rounds/E-20261213-R3V/links.md) 배터리 소진 · [R3V2](results/rounds/E-20261213-R3V2/links.md) 회차 중 손으로 옮김 · [R4V](results/rounds/E-20261213-R4V/links.md) 배터리) | — | 전원 | 평가용 전체 공정 시험(자율 성공률 · 사이클 타임 · 처리량). 회차 사이 코드 변경은 [01 §8-1](01_mission_map.md#8-1-평가-회차-중-바뀐-코드) |

**우리 연습 실측(평가 아님 — 위 "실측" 칸에 옮겨 적지 않는다, 원자료 §2)**

| 물품 · 자세 | PC 미션 회차(12-11) | 결과 | 그 밖의 실물 근거 |
|---|---|---|---|
| 포켓볼 라벨 세움 | 7 | 넣음 2(종료 0) · 막힘 5 ×2 · 14 · 9 · 130 | — |
| 콜라 세움 | 9 | 넣음 0(2 ×3 YOLO 도메인 · 13 ×2 · 5 · 4 · 3 · 130) | `--bin` 단독 넣음 1(094239), 자동 교사 잡음 19/43 |
| 콜라 누움 | 8 | 넣음 0(130 ×3 · 3 ×3 · 14 · 5) | O4 단독 잡고 내려놓기 1(103100), 자동 교사 누운 잡음 1 |
| 초코에몽 세움 | 1 | 0(종료 3, 태그 32 못 찾음) | — |
| 초코에몽 누움 | 7 | 0(5 ×3 · 14 ×3 · 130) | — |
| 라벨 없는 페트 · 말차 · 찌그러짐 | 0 | — | 찌그러짐은 원주 촬영·인식 평가만(집기 실물 0) |

단위 시험 (결정 v1)

| 시험 | 내용 | 담당 | 실측 |
|---|---|---|---|
| 대상 판단 | 정상 · 모호 · 부재 유형별로 서로 다른 장면 3개 이상. 최초 판단과 집기 차단 여부 | 온창범 | 정상 3/3 · 모호 0/3 · 부재 2/3(U08 ~ U16, 세운 콜라, `find_check --scene`, YOLO 켬). 모호는 코드에 보류 동작이 없어 v1 정답(보류)과 다르다. 찾기만 해서 집기 차단 여부는 안 봤다 |
| 찾기 위치 | 테이프로 표시한 7곳에 세운 콜라를 놓고 찾기(`find_check --scene pos`) | 온창범 | 찾음 4/7(U01 ~ U07, 실패 행 포함). **결과 뒤 변경:** 첫 회 U01(1.05 m)이 못 찾음(종료 3: 먼 덩어리 YOLO 0/3, 잘림 확인 8번이 회전 시간 상한을 다 씀)으로 끝난 뒤, 놓는 거리를 0.40 ~ 0.90 m로 좁혔다. 못 찾음 종료 3 ×2, 종료 255 1(Pi 기록 없음). 찾은 4번의 추정 위치 오차 14.6 · 45.7 · 58.7 · 101.9 mm. 원본 [find_check_20261213.csv](results/find_check_20261213.csv) |
| VLA | 같은 물품을 다른 위치에 세움 1회 · 눕힘 1회, 원출력 · 검사 · 전송 · 거부 기록 | — | **미수행**(main 기준 경로에 VLA 없음, [01 §4](01_mission_map.md#4-vla-담당-동작)) |

## 5. 평가용 회차 기록 양식

[results/eval_rounds.csv](results/eval_rounds.csv) 한 줄 = 한 회차. 회차별 폴더는 [results/rounds/](results/rounds/)`<회차 ID>/`다.

- 회차 ID: `E-<날짜>-R<n>` 전체 미션, `R<n>V` 무효 회차, `U<nn>` 단위 시험.
- 12-13 평가 회차는 온창범이 실제 기록(bag 정보 · `records/` · `pick_<RUN>.json` · `talk.jsonl` · 사진)으로 올렸다: 전체 미션 R1 ~ R4 + 무효 R3V · R3V2 · R4V, 찾기 단위 시험 U01 ~ U16.
- bag: R1 `mission_20261213T145123`, R2 `mission_20261213T151215`, R3 `mission_20261213T163305`, R4 `mission_20261213T173559`, 무효 R3V2 `mission_20261213T161845` · R4V `mission_20261213T170807`(본체는 노션에 올리고 링크, [results/bags/](results/bags/README.md)). R3V는 bag을 지웠다.
- 넣은 물품이 없어 release_check(넣은 뒤 사진)는 0장이다. 위에서 찍은 시작 배치 사진은 없고, 배치는 `placement_round_draw.json`(번호 자리 · 세움 / 누움만 맞춤)이다.

| 열 | 내용 |
|---|---|
| `round_id` | 시작 전에 부여. 예: `E-20261213-R1`. Pi `RUN_ID`(들)와 `mission.jsonl` 폴더명을 같이 적는다 |
| `purpose` | `practice` / `unit` / `full` (시작 전 지정) |
| `test_kind` | 예: `pick`, `place`, `target_judgement`, `pos3d`, `vla`, `mission` |
| `scene_type` | 대상 판단 단위 시험일 때 `normal` / `ambiguous` / `absent` |
| `mission_version` / `commit` | 명세서 버전, 시연 커밋 해시 |
| `env` / `input_source` | `real` / `sim` / `offline`, `live` / `recorded_output` / `test_input` |
| `instruction` | LLM 대화가 만든 `--items` 값(단위 시험은 `search_spin` 인자). 지시 원문은 `talk.jsonl` |
| `item` / `orientation` / `condition` / `start_pose` | 물품, 세움 · 누움, 정상 · 찌그러짐 · 라벨, 무작위 시작 위치(layout x, y, 각) |
| `expected` | 시작 전 기대 결과 |
| `start_time` / `end_time` | 사이클 타임 계산용 |
| `exit_code` / `result` | Pi 종료 코드, `success` / `fail` / `unknown` / `aborted` / `hold` |
| `intervention` / `intervention_time` / `intervention_reason` | 사람 개입 여부 · 시각 · 사유 |
| `auto_retries` | 자동 재관측 · 재시도 횟수 |
| `place_target_xy_mm` / `place_actual_xy_mm` / `place_error_mm` | 배치 오차(정한 측정법) |
| `gripper_released` | 넣은 뒤 그리퍼 분리 관측(사진 · 영상) |
| `evidence` | 영상 링크 + 시각, `pick_<RUN>.json`, 사진 폴더 |
| `notes` | 실패 원인, 수정 · 재시험 회차 ID |

## 6. 코드 회귀 시험 (온창범 작성)

| 묶음 | 실행 | 기록된 결과 |
|---|---|---|
| 모의 미션 · 주행 게이트 | `cd lessons/13-react && python3 -m pytest -q test_start_zone_rule_v1.py test_k2a_body_v1.py test_base_motion_gate.py test_carry_route_gate.py test_mission_sim.py` | 130 passed, 2 xfailed (`artifacts/k2a_body_v1/tests.txt`) |
| PC 대화 · 라우터 | `python3 -m pytest -q test_pc_all*.py` | 38 passed |
| 미션 실행기 | `python3 mission_run_v2/test_mission_run.py` | 명령서에 ALL PASS로 적혀 있음 |
| 스크립트형 시험 | `python3 lessons/13-react/tests/<파일>.py`(pytest가 아니라 `ok()` 출력 + 종료 코드) | 예: `test_trash_shape_o1.py` PASS 15 |

- 위 결과는 원래 개발 PC(Ubuntu, ROS 2 Lyrical, `~/waffle-mpx-lyrical`)의 기록이다.
- 이 저장소만 받은 macOS 같은 환경에서는 PIL · rclpy · cv2 등이 없어 대부분 돌지 않는다.
