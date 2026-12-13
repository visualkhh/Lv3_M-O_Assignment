# E-20261213-R3

> 같은 줄: [../../eval_rounds.csv](../../eval_rounds.csv). 실제 기록(Pi `pick_*.json`·`console_*.log`, PC bag `records/`)에서 옮겼다.

| 항목 | 값 |
|---|---|
| 시험 | 전체 미션 3품(평가 회차 3) |
| 지시(대화) | 콜라 누워 있고, 라벨있는 포켓볼 페트 세워져 있고, 초코맛 초코에몽 세워져 있고 다 치워 |
| 대화 입력 | vla_skill_v2 b5ad1e86 --scene(장면 답하기만, 미션 실행은 llm_mission 그대로) |
| 배치 | round_draw seed 3: coke250 Space2 누움 / pokeball_soda220_label Space3 세움 / chocoemong190_choco Space1 세움. 번호 자리·세움/누움만 맞춤(정확한 좌표·방향은 안 맞춤, 사용자) |
| 판 | search_spin 4d66e8bf · mission_run 1ece2320 |
| 넣기 | 0/3 |
| 결과 | fail |
| 개입 | Ctrl+C 3번, 대화로 "뒤로 30cm", 사용자 "앞에 낮은 장애물 없어" — 찾기 회전 막힘 뒤 물러서기 불가 · J1 보기 거짓 낮은 장애물 칸 · 운반 정렬점 앞 실제 점에서 무한 대기 |
| bag | `mission_20261213T163305` — [../../bags/E-20261213-R3/bag_info.txt](../../bags/E-20261213-R3/bag_info.txt), 본체는 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) |
| 영상 | 사용자가 따로 촬영(이어 붙이지 않은 영상, 회차 ID·커밋 보이게) — [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)(장면 시각은 노션 페이지). bag 영상은 0장(Pi에 compressed_image_transport 없음). 로봇 단계 사진은 photos/(129개) |
| 시작 배치 사진 | 위에서 찍은 사진 없음. 로봇 시작 시점 사진은 photos/의 첫 사진 |
| release_check | 넣은 물품 없음 → 넣은 뒤 사진 0장 |
| 비고 | 3회차(사용자 12-13: 옛 3회차 161253은 손으로 옮긴 오류로 무효, 이 실행이 3회차). 결과 뒤 변경: CARRY-SELF-01(search_spin 53238558)·SETASIDE-REMEASURE-01(d517c3e7). |

## 실행(Pi `pi/pick_<run>.json`)

| run | 명령 | 종료 코드 | 무엇이 있었나 |
|---|---|---|---|
| `20261213T163440` | `--turn 31` | 0 | 처음 보기 회전 |
| `20261213T163454` | `--move 0.583 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/missio` | 0 | 처음 보기 직진 |
| `20261213T163515` | `--turn -31` | 0 | 처음 보기 회전 |
| `20261213T163531` | `--move 0.4 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/mission_` | 0 | 처음 보기 +.40 직진 |
| `20261213T163549` | `--tag-survey --mem /home/pa23/p3_demo_search/mem/mission_20261213T1633` | 0 | 태그 조사(TAG-SURVEY) |
| `20261213T163623` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 2.5 --` | 130 | 찾기 회전 막힘(x .20 y −.14) → ROT-BACK 물러서기가 "뒤 .10 옆 −.15 본 빈 칸 아님"으로 불가 → 대기 → Ctrl+C |
| `20261213T163710` | `--move -0.3` | 0 | 사용자 대화 "뒤로 30cm" |
| `20261213T163740` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 2.5 --` | 130 | 콜라 찾음(YOLO 3/3) → J1 보기(j1 .76)에서 낮은 장애물 칸 5개(사진엔 세운 초코에몽이 사각에) → 비켜 갈 자리 0 → 대기 → Ctrl+C |
| `20261213T164023` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 2.5 --` | None | 사용자 "앞에 낮은 장애물 없어" 뒤 콜라 잡음·운반 → 본 바닥 길 실패(정렬점 둘레 미관측) → 지나온 길 9점 되짚기 → 통로 점(든 콜라 라이다 점) 막힘·재출발 반복 → 정렬점 앞 .40 실제 점 무한 대기 → Ctrl+C(종료 기록 None) |
| `20261213T164509` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 2.5 --` | 2 | 다시 명령: 팔이 운반 자세(콜라 든 채)라 시작 거부(2) |
