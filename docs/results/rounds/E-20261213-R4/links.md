# E-20261213-R4

> 같은 줄: [../../eval_rounds.csv](../../eval_rounds.csv). 실제 기록(Pi `pick_*.json`·`console_*.log`, PC bag `records/`)에서 옮겼다.

| 항목 | 값 |
|---|---|
| 시험 | 전체 미션 3품(평가 회차 4) |
| 지시(대화) | 콜라 세워져 있고, 포켓볼 페트 세워져 있고, 초코에몽 세워져 있고 다 치워 |
| 대화 입력 | vla_skill_v2 b5ad1e86 --scene |
| 배치 | round_draw seed 4: coke250 Space3 세움 / pokeball_soda220_label Space2 세움 / chocoemong190_choco Space1 세움. 번호 자리·세움/누움만 맞춤(정확한 좌표·방향은 안 맞춤, 사용자) |
| 판 | search_spin f31211c0 · mission_run 74c207f9 |
| 넣기 | 0/3 |
| 결과 | fail |
| 개입 | Ctrl+C 1번, 대화로 "뒤로 30cm"·"그리퍼 비었어" — 처음 보기 −31° 회전이 기억 장애물(진짜 세운 콜라)로 멈춘 뒤 물러서기 불가로 무한 대기 · 두 번째 미션 YOLO 응답 없음(종료 2) |
| bag | `mission_20261213T173559` — [../../bags/E-20261213-R4/bag_info.txt](../../bags/E-20261213-R4/bag_info.txt), 본체는 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) |
| 영상 | 사용자가 따로 촬영(이어 붙이지 않은 영상, 회차 ID·커밋 보이게) — [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)(장면 시각은 노션 페이지). bag 영상은 0장(Pi에 compressed_image_transport 없음). 로봇 단계 사진은 photos/(21개) |
| 시작 배치 사진 | 위에서 찍은 사진 없음. 로봇 시작 시점 사진은 photos/의 첫 사진 |
| release_check | 넣은 물품 없음 → 넣은 뒤 사진 0장 |
| 비고 | 넣기 0/3. 결과 뒤 변경: START-ZONE-01·REAR-EDGE-01(search_spin 397ad23d)·HELD-WORDS-01(llm_mission fe4989eb). |

## 실행(Pi `pi/pick_<run>.json`)

| run | 명령 | 종료 코드 | 무엇이 있었나 |
|---|---|---|---|
| `20261213T173707` | `--turn 31` | 0 | 처음 보기 회전 |
| `20261213T173727` | `--move 0.583 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/missio` | 0 | 처음 보기 직진(빈 지도 시작, 다시 본 빈 바닥으로 지운 장애물 77칸) |
| `20261213T173755` | `--turn -31` | 130 | −31° 회전 전 기억 장애물(세운 콜라, 오른앞 .18 m)로 막힘 — 치지 않음 → 물러서기 "뒤 .05 옆 −.15 본 빈 칸 아님"으로 불가 → 대기 → Ctrl+C |
| `20261213T173954` | `--move -0.3` | 0 | 사용자 대화 "뒤로 30cm" |
| `20261213T174119` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 2.5 --` | 2 | 미션 다시: YOLO 노드 응답 없음(bag /yolo_item/request 1·result 0) → 시작 거부(2). 대화 "라 세워져…"(첫 글자 빠짐)를 LLM이 콜라 누움으로 바꿈 |
