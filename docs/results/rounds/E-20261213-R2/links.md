# E-20261213-R2

> 같은 줄: [../../eval_rounds.csv](../../eval_rounds.csv). 실제 기록(Pi `pick_*.json`·`console_*.log`, PC bag `records/`)에서 옮겼다.

| 항목 | 값 |
|---|---|
| 시험 | 전체 미션 3품(평가 회차 2) |
| 지시(대화) | 콜라 세워져 있고, 포켓볼 페트 누워 있고, 초코에몽 세워져 있고 다 치워 |
| 대화 입력 | llm_mission 131c3dc4(gemma4:e4b) |
| 배치 | round_draw seed 2: coke250 Space2 세움 / pokeball_soda220_label Space3 누움 / chocoemong190_choco Space1 세움. 번호 자리·세움/누움만 맞춤(정확한 좌표·방향은 안 맞춤, 사용자) |
| 판 | search_spin 06747257 · mission_run ef5d483b |
| 넣기 | 0/3 |
| 결과 | fail |
| 개입 | Ctrl+C 1번, 대화로 "뒤로 30cm", 미션 다시 명령 3번 — 초코 집기 빈손 뒤 대기 · 처음 보기 실패 뒤 다시 명령 |
| bag | `mission_20261213T151215` — [../../bags/E-20261213-R2/bag_info.txt](../../bags/E-20261213-R2/bag_info.txt), 본체는 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) |
| 영상 | bag 영상 0장: Pi에 compressed_image_transport가 없어 압축 영상 토픽이 발행되지 않음. 로봇 단계 사진은 photos/(192개) |
| 시작 배치 사진 | 위에서 찍은 사진 없음. 로봇 시작 시점 사진은 photos/의 첫 사진 |
| release_check | 넣은 물품 없음 → 넣은 뒤 사진 0장 |
| 비고 | 결과 뒤 변경: TF-START-01·CARRY-2.5(search_spin 5b3d8c36·mission_run fa0c366c). |

## 실행(Pi `pi/pick_<run>.json`)

| run | 명령 | 종료 코드 | 무엇이 있었나 |
|---|---|---|---|
| `20261213T151348` | `--turn 31` | None | 처음 보기 회전: launch 직후 라이다 TF 없음 → 종료 1(종료 코드 기록 None) → 뒤에 TF-START-01 |
| `20261213T151430` | `--pick --item coke250 --orientation standing --bin --bin-max-carry 1.5` | 130 | 콜라 찾음 → 초코에몽이 막음 → SETASIDE-NEAR .13 m 물러섬 → 초코 집기 얕게 잡혀 빈손 → 대기 → Ctrl+C |
| `20261213T152022` | `--move -0.3` | 0 | 사용자 대화 "뒤로 30cm" |
| `20261213T152055` | `--pick --item coke250 --orientation standing --bin --bin-max-carry 1.5` | 12 | 옆으로 비켜 가 콜라 잡음 → 운반 길 1.60 m > 상한 1.5 → 내려놓음(12) → 뒤에 CARRY-2.5 |
| `20261213T152358` | `--pick --item coke250 --orientation standing --bin --bin-max-carry 1.5` | 3 | 수거함 못 찾음(3): 실행 사이 odom 회전 누적으로 기억 위치 어긋남(추정) |
| `20261213T152634` | `--pick --item coke250 --orientation standing --bin --bin-max-carry 1.5` | 3 | 같음(3) |
