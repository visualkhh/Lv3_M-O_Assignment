# E-20261213-R3V

> 같은 줄: [../../eval_rounds.csv](../../eval_rounds.csv). 실제 기록(Pi `pick_*.json`·`console_*.log`, PC bag `records/`)에서 옮겼다.

| 항목 | 값 |
|---|---|
| 시험 | 전체 미션 3품(평가 회차 3, 무효) |
| 지시(대화) | 콜라 누워 있고, 라벨있는 포켓볼 페트 세워져 있고, 초코맛 초코에몽 세워져 있고 다 치워 |
| 대화 입력 | llm_mission 131c3dc4(gemma4:e4b) |
| 배치 | round_draw seed 3: coke250 Space2 누움 / pokeball_soda220_label Space3 세움 / chocoemong190_choco Space1 세움. 번호 자리·세움/누움만 맞춤(정확한 좌표·방향은 안 맞춤, 사용자) |
| 판 | search_spin 5b3d8c36 · mission_run fa0c366c |
| 넣기 | 0/3 |
| 결과 | void |
| 개입 | Ctrl+C — 배터리 소진으로 도중 끝남 → 무효, 같은 배치로 다시 함(사용자) |
| bag | 없음(지움) |
| 영상 | bag 영상 0장: Pi에 compressed_image_transport가 없어 압축 영상 토픽이 발행되지 않음. 로봇 단계 사진은 photos/(33개) |
| 시작 배치 사진 | 위에서 찍은 사진 없음. 로봇 시작 시점 사진은 photos/의 첫 사진 |
| release_check | 넣은 물품 없음 → 넣은 뒤 사진 0장 |
| 비고 | 무효 회차. bag은 사용자가 지움(배터리 소진 회차). Pi 기록·사진만 남김. |

## 실행(Pi `pi/pick_<run>.json`)

| run | 명령 | 종료 코드 | 무엇이 있었나 |
|---|---|---|---|
| `20261213T154342` | `--turn 31` | 0 |  |
| `20261213T154355` | `--move 0.583 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/missio` | 0 |  |
| `20261213T154417` | `--turn -31` | 0 |  |
| `20261213T154430` | `--move 0.4 --move-alt 0.3 --mem /home/pa23/p3_demo_search/mem/mission_` | 0 |  |
| `20261213T154448` | `--tag-survey --mem /home/pa23/p3_demo_search/mem/mission_20261213T1542` | 0 |  |
| `20261213T154524` | `--pick --item coke250 --orientation lying --bin --bin-max-carry 2.5 --` | 130 | 배터리 소진으로 끝남(무효) |
