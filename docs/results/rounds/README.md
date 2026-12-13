# docs/results/rounds — 평가 회차 원본

평가 회차 하나 = 폴더 하나: `docs/results/rounds/<회차 ID>/` (예: `E-20261213-R1/`, 실제 기록만). 같은 줄을 [../eval_rounds.csv](../eval_rounds.csv)에도 적는다.

| 파일 | 어디서 | 비고 |
|---|---|---|
| `mission.jsonl` | PC `lessons/13-react/artifacts/mission_run_v2/<YYYYmmddTHHMMSS>/` | 전체 공정 회차 |
| `pick_<RUN>.json`, `console_<RUN>.log` | Pi `~/p3_demo_search/reports/` | 물품마다 |
| 사진 메타 `*.json` | Pi `~/p3_demo_search/photos/launch_*/` (`pull_photos.sh`) | jpg는 크면 팀 노션 링크 |
| `start.jpg` | 시작 배치 사진(무작위 위치 · 세움/눕힘) | 발제문: 회차 ID로 시작 사진 연결 |
| `links.md` | 영상 링크 + 장면 시각 | 평가자가 열 수 있는 링크 |

- 큰 파일(bag 본체 · 영상 · 큰 로그)은 용량 때문에 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)에 올리고 `links.md`에는 링크만 둔다(온창범).
- 시험 전에 회차 ID · 용도(practice / unit / full) · 기대값을 먼저 정해 csv에 적는다.
- 실패 · 중단 · 미확인 · 개입 회차도 폴더를 만든다(지우지 않음).
- 평가 회차를 실행한 사람이 위 파일을 올린다(담당은 [03 §4](../../03_tests_metrics.md#4-시험-계획-11차-회의-2026-12-11-결정-항목마다-최소-5회)).
