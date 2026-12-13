# E-20261213-R3V2

> **무효**(사용자 12-13: 회차 중 손으로 옮긴 오류 → 이 실행은 없애고 다음 실행 `163305`를 3회차 [E-20261213-R3](../E-20261213-R3/links.md)로).

> 같은 줄: [../../eval_rounds.csv](../../eval_rounds.csv). 실제 기록(Pi `pick_*.json`·`console_*.log`, PC bag `records/`)에서 옮겼다.

| 항목 | 값 |
|---|---|
| 시험 | 전체 미션 3품(평가 회차 3) |
| 지시(대화) | 콜라 누워 있고, 라벨있는 포켓볼 페트 세워져 있고, 초코맛 초코에몽 세워져 있고 다 치워 |
| 대화 입력 | vla_skill_v2 e7bea14b --scene(장면 답하기만, 미션 실행은 같음) |
| 배치 | round_draw seed 3: coke250 Space2 누움 / pokeball_soda220_label Space3 세움 / chocoemong190_choco Space1 세움. 번호 자리·세움/누움만 맞춤(정확한 좌표·방향은 안 맞춤, 사용자) |
| 판 | search_spin 5b3d8c36 · mission_run fa0c366c |
| 넣기 | 0/3 |
| 결과 | void(무효) |
| 개입 | Ctrl+C 2번, 대화로 출발 지점 이동·"뒤로 30cm", 미션 다시 명령 — 찾기 회전이 세운 페트에 막혀 무한 대기 · 접근 막힘 뒤 물러서기 불가로 무한 대기 |
| bag | `mission_20261213T161845` — [../../bags/E-20261213-R3V2/bag_info.txt](../../bags/E-20261213-R3V2/bag_info.txt), 본체는 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) |
| 영상 | bag 영상 0장: Pi에 compressed_image_transport가 없어 압축 영상 토픽이 발행되지 않음. 로봇 단계 사진은 photos/(81개) |
| 시작 배치 사진 | 위에서 찍은 사진 없음. 로봇 시작 시점 사진은 photos/의 첫 사진 |
| release_check | 넣은 물품 없음 → 넣은 뒤 사진 0장 |
| 비고 | bag 녹화기가 정상 마감 안 됨 → reindex, 16:24:55 뒤 없음. 결과 뒤 변경: ROT-BACK-01(search_spin 4d66e8bf). |

## 실행(Pi `pi/pick_<run>.json`)

| run | 명령 | 종료 코드 | 무엇이 있었나 |
|---|---|---|---|
| `20261213T161253` | `--turn 31` | 0 | 처음 보기 회전 |
| `20261213T161308` | `--move 0.583 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/missio` | 0 | 처음 보기 직진 |
| `20261213T161328` | `--turn -31` | 0 | 처음 보기 회전 |
| `20261213T161348` | `--move 0.4 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/mission_` | 5 | 처음 보기 +.40 직진 막힘(5) |
| `20261213T161627` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 2.5 --` | 130 | 수거함 태그 30 찾음 → 콜라 찾기 회전이 오른앞 .30 m 세운 페트에 막힘 → 무한 대기 → Ctrl+C(장면 답 "콜라 캔"은 잘린 페트를 YOLO가 오인) → 뒤에 ROT-BACK-01 |
| `20261213T162017` | `--turn 31` | 0 | 출발 지점에서 처음 보기 다시 |
| `20261213T162032` | `--move 0.583 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/missio` | 0 | 처음 보기 직진 |
| `20261213T162052` | `--turn -31` | 0 | 처음 보기 회전 |
| `20261213T162108` | `--move 0.4 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/mission_` | 5 | 처음 보기 +.40 막힘(5) |
| `20261213T162211` | `--move -0.3` | 0 | 사용자 대화 "뒤로 30cm" |
| `20261213T162321` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 2.5 --` | 130 | 콜라 찾음(YOLO 3/3) → 접근 띠 낮은 장애물 → 비켜 갈 자리 0 → 물러서기 .07 m가 "본 빈 칸 아님"으로 불가 → 무한 대기 → Ctrl+C |
