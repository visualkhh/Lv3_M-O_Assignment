# docs — 산출물 문서

저장소 첫 안내는 [../README.md](../README.md), 개인 기여는 [../contributions.md](../contributions.md)다. 기준 코드는 온창범 구현(`ros2_ws/src`) 하나다.

## 문서

| 문서 | 내용 |
|---|---|
| [01_mission_map.md](01_mission_map.md) | 미션 명세서 v1 · 맵 · 시작 배치 · 작업 지시(LLM 대화) · 판정 · 변경 이력 · 평가 회차 중 바뀐 코드 |
| [02_system_design.md](02_system_design.md) | 시스템 구조도 · 공정 순서 · 좌표계 · 단위 · 토픽 · 안전 장치 |
| [03_tests_metrics.md](03_tests_metrics.md) | 기능별 시험 · 실물 회차 기록 · 지표(평가 실측) · 시험 계획 · 회차 기록 양식 |
| [04_bag_replay.md](04_bag_replay.md) | ROS 2 bag 녹화 · 재생 · 재계산, 재현 결과표 |
| [05_vla_benchmark.md](05_vla_benchmark.md) | VLA 모델 비교: 김민식 학생 VLA 대 온창범 VLA(이슈 #6) |
| [map/](map/README.md) | 경기장 지도 v1(연습용) |

## 결과 자료 `results/`

| 위치 | 내용 |
|---|---|
| [results/eval_rounds.csv](results/eval_rounds.csv) | 평가 회차 한 줄 = 한 회차(전체 미션 R · 무효 V · 단위 시험 U). 열 설명은 [03 §5](03_tests_metrics.md#5-평가용-회차-기록-양식) |
| [results/rounds/](results/rounds/README.md) | 회차별 폴더: `links.md` · Pi `pick_*.json` · `console_*.log` · PC `records/` · 사진 · 배치 |
| [results/bags/](results/bags/README.md) | 평가 회차 bag 정보(`bag_info.txt` · `metadata.yaml`). 본체 · 영상 · 큰 로그는 팀 노션 링크 |
| [results/find_check_20261213.csv](results/find_check_20261213.csv) | 찾기 위치 · 대상 판단 단위 시험 원본(U01 ~ U16) |
| [results/real_runs.csv](results/real_runs.csv) | 실물 개발 회차 67(연습, 평가 아님) |
| [results/practice_missions.csv](results/practice_missions.csv) · [results/practice/](results/practice/) | PC 미션 실행기 연습 기록 |
| [results/vla_kms/](results/vla_kms/README.md) · [results/vla_ocb/](results/vla_ocb/README.md) | VLA 기록: 김민식(실물 연습) · 온창범(오프라인) |

## 표 생성 도구 `tools/`

| 스크립트 | 만드는 표 |
|---|---|
| [tools/real_runs.py](tools/real_runs.py) | `results/real_runs.csv`(Pi 사진 메타 → 실물 개발 회차) |
| [tools/mission_runs.py](tools/mission_runs.py) | `results/practice_missions.csv`(PC `mission.jsonl` → 물품 회차) |

명령은 [03 §2](03_tests_metrics.md#2-실물-개발-회차-기록-연습--평가-지표-아님)에 있다.
