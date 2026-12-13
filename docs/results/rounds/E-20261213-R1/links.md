# E-20261213-R1

> 같은 줄: [../../eval_rounds.csv](../../eval_rounds.csv). 실제 기록(Pi `pick_*.json`·`console_*.log`, PC bag `records/`)에서 옮겼다.

| 항목 | 값 |
|---|---|
| 시험 | 전체 미션 3품(평가 회차 1) |
| 지시(대화) | 콜라 누워 있고, 포켓볼 페트 누워 있고, 초코에몽 세워져 있고 다 치워 |
| 대화 입력 | llm_mission 131c3dc4(gemma4:e4b) |
| 배치 | round_draw seed 1: coke250 Space2 누움 / pokeball_soda220_label Space3 누움 / chocoemong190_choco Space1 세움. 번호 자리·세움/누움만 맞춤(정확한 좌표·방향은 안 맞춤, 사용자) |
| 판 | search_spin 98d913fa · mission_run a1695546 |
| 넣기 | 0/3 |
| 결과 | fail |
| 개입 | Ctrl+C 1번 — 콜라 접근이 세운 초코에몽(.24 m)에 막혀 무한 대기 |
| bag | `mission_20261213T145123` — [../../bags/E-20261213-R1/bag_info.txt](../../bags/E-20261213-R1/bag_info.txt), 본체는 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) |
| 영상 | bag 영상 0장: Pi에 compressed_image_transport가 없어 압축 영상 토픽이 발행되지 않음. 로봇 단계 사진은 photos/(45개) |
| 시작 배치 사진 | 위에서 찍은 사진 없음. 로봇 시작 시점 사진은 photos/의 첫 사진 |
| release_check | 넣은 물품 없음 → 넣은 뒤 사진 0장 |
| 비고 | 사용자: 초코에몽이 출발점에 너무 가까이 배치, 벽이 가까워 우회·후진 확인 불가. 뒤에 SETASIDE-NEAR-01로 고침(결과 뒤 변경). |

## 실행(Pi `pi/pick_<run>.json`)

| run | 명령 | 종료 코드 | 무엇이 있었나 |
|---|---|---|---|
| `20261213T145236` | `--turn 31` | 0 | 처음 보기 회전 |
| `20261213T145251` | `--move 0.583 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/missio` | 0 | 처음 보기 직진 |
| `20261213T145312` | `--turn -31` | 0 | 처음 보기 회전 |
| `20261213T145328` | `--move 0.4 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/mission_` | 5 | 처음 보기 +.40 직진 막힘(5, 미션은 계속) |
| `20261213T145410` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 1.5 --` | 130 | 콜라(누움) 1.01 m 찾음 → .45 다가가다 세운 초코에몽(base .243 m)에 막힘 → 우회 길 0·비켜 갈 자리 0 → 치우기 확인 0/10(인식 거리 .35 밖) → 무한 대기 → Ctrl+C |
