# 개인 기여 기록 — B팀_M-O

> 발제문 요구: 단순 작업 목록이 아니라 **본인 구현, 직접 시험, 다른 팀원 코드 리뷰, 시스템 설명**의 근거를 남긴다. 평가자가 모든 링크를 열 수 있어야 한다.
> 저장소: https://github.com/visualkhh/Lv3_M-O_Assignment · 팀 노션: https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47
> 진행 방식: 올라운더로 각자 자기 로봇에서 전체 공정을 구현하다가, 2026-12-11 11차 회의에서 팀 구현을 온창범 코드 하나로 통일했다([README §2](README.md#2-진행-방식과-기준-결정)).
> 평가 회차의 "실제 결과"는 시험 담당자가 확인한 값이다. 회차별 원본은 `docs/results/rounds/`에 있다.
> 이미 채운 칸은 팀 저장소 · 브랜치 · 개인 저장소 · 노션 기록에서 옮긴 것이다. 본인이 읽고 틀린 곳은 고친다.

## 팀원

| 이름 | 역할 | GitHub |
|---|---|---|
| 김현하 | 팀장 | https://github.com/visualkhh |
| 김민식 | 팀원 | https://github.com/minsikim-42 |
| 온창범 | 팀원 | https://github.com/Onbeom |

## 기여 요약

| 팀원 | 구현 | 직접 시험 | 타인 리뷰 | 시스템 설명 |
|---|---|---|---|---|
| 김현하 | 팀 저장소 초기 구조 · 시뮬레이션 미션(12-05), 브랜치(페트 자동 교사), 산출물 문서 | 평가 시험 실행은 온창범이 대신함. 평가 기록으로 지표 계산 | PR #1 병합, PR #7 추가 커밋 검토(이슈 #8 댓글) | PC 미션 실행기 · 판정(회차 20261211T132049) |
| 김민식 | `feature/simulation-vla`: Isaac 교사-학생 VLA(v1 ~ v12), 실물 학생 실행기, 정밀 도킹, 물품 검출기, Nav2 미션 · 순찰 실행기, VLA 입출력 설계안, VLA 비교 문서([05](docs/05_vla_benchmark.md)) | 실물 학생 집기 7개 버전 126판 중 49(+5?), 수거함 투입 7(연습). 평가: bag 재생 · 재계산(R1 ~ R4, 원 회차와 일치) | PR #7 `docs/04` 재계산 규칙을 원 코드와 대조 | v9 순찰 `patrol-1207-191909` 세운 캔 수거 |
| 온창범 | `ros2_ws/src` 전체(팀 기준 구현), `firmware/` | 실물 개발 회차 67(연습). 평가: 전체 미션 4회(+무효 3) · 찾기 · 대상 판단 단위 시험 16 실행, bag 녹화 | PR #7 산출물 문서 리뷰 완료(이상 없음). 리뷰하며 `docs/04 §3` 녹화 명령 · `docs/03 §2 · §3` 원본 · `docs/01 §8` 기준 SHA 보완 | 회차 20261211T132049로 작성 |

## 김현하

### 담당 기능
- **팀 저장소**:
  - 초기 구조와 시뮬레이션 미션(12-05 `main` 커밋 `a1e4427` ~ `1c6d939`)
  - 페트 자동 교사 PC · Pi 실행 스크립트 `feature/pet-auto-teach`(12-11, 미병합)
- **산출물 문서**: README, `docs/01` ~ `05`, `docs/map`, 실물 회차 표 생성(`docs/tools/real_runs.py`)
- **경기장 지도 v1**(`docs/map/arena_map_v1.*`): 시뮬레이션 미로 배치를 그린 정답 지도(연습용)
- **평가**: 평가 회차 기록으로 지표 계산([docs/03 §3](docs/03_tests_metrics.md#3-지표-평가용-회차-기준)). 처음 맡은 포켓몬 소다 집기 · 대상 판단 단위 시험은 온창범이 대신 맡았다(2026-12-13)

### Issue / PR
| 구분 | 링크 | 내용 |
|---|---|---|
| PR(병합) | https://github.com/visualkhh/Lv3_M-O_Assignment/pull/1 | 온창범 PR #1 병합(리뷰 코멘트 없음) |
| Issue(작성) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5 | bag 저장 요청 → 담당 온창범 |
| Issue(작성) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/6 | 모델 벤치마크(김민식 모델 대 온창범 VLA) 비교 문서 요청 → 담당 김민식 |
| 브랜치 | https://github.com/visualkhh/Lv3_M-O_Assignment/tree/feature/pet-auto-teach | 페트 자동 교사 PC · Pi 실행 스크립트(`ros2_ws/lessons-pc-auto-teach.sh`, `lessons-pi-auto-teach.sh`). PR 없음 |
| PR | https://github.com/visualkhh/Lv3_M-O_Assignment/pull/7 | 산출물 문서(README · docs · contributions) 전면 재작성(`feature/docs-rewrite`) — 리뷰어 온창범 · 김민식 |

### 직접 수행한 시험
평가 시험 실행은 모두 온창범이 대신 맡았다(2026-12-13, 아래 온창범 칸 "평가 회차 기록"). 김현하는 그 기록으로 지표(자율 성공률 0/4 · 사이클 타임 · 처리량 · 물품 넣기 0/12 · 대상 판단 5/9)를 계산해 [docs/03 §3 · §4](docs/03_tests_metrics.md#3-지표-평가용-회차-기준)에 적었다.

### 타인 코드 리뷰
| PR | 리뷰한 코드 위치 | 의견 / 검증 결과 |
|---|---|---|
| [#7](https://github.com/visualkhh/Lv3_M-O_Assignment/pull/7) 온창범 · 김민식 추가 커밋([이슈 #8 검토 댓글](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/8#issuecomment-7666315661)) | `docs/01` §8 · `docs/03` · `docs/04` §3-1이 가리키는 `mission_all.sh` · `llm_mission.py` · `mission_run` a1695546 · `search_spin` 98d913fa | 문서가 가리키는 코드가 main · 원격 브랜치 어디에도 없음 → 마감 전 main 반영 요청. `49(+5?)` 표기 설명 누락, `docs/tools/mission_runs.py` 인자 없을 때 Traceback 지적 |

### 시스템 설명
- **설명에 사용한 회차**: 20261211T132049가 들어 있는 3품 미션(launch 261211131718)
- **담당 기능 입력 / 출력** (PC 미션 실행기 `mission_run_v2/mission_run.py`와 판정)
  - 입력: 작업 지시 `--items chocoemong190_choco,pokeball_soda220_label,coke250:lying`, `--first-view`, `--run`(Pi 회차 순서로 복원한 값, 원 명령 기록은 저장소에 없음)
  - 출력: 물품마다 Pi로 보내는 ssh 명령(`search_spin.py --pick --bin …`), 종료 코드 판정(done / skip / stop / unknown), `mission.jsonl`
- **앞 단계 → 내 단계 → 다음 단계 연결**
  1. 시작 전과 물품마다: Pi 파일 SHA를 승인표와 대조했다. 4번 모두 "Pi SHA 일치"(다르면 종료 2).
  2. 처음 보기 3이동(종료 0 ×3)을 했다.
  3. 초코: 종료 3 → skip으로 판정하고 다음 물품으로 넘어갔다.
  4. 포켓볼 전: 사람이 Enter를 쳤다(`human_check`). 포켓볼: 종료 0 → done으로 판정했다.
  5. 누운 콜라 전: 사람이 Enter를 쳤다(`human_check`). 누운 콜라: 종료 3 → skip으로 판정했다.
  6. 결과: 넣기 1/3이다.
- **확인하지 못한 한계**
  - 이 회차의 `mission.jsonl` 원본: [docs/results/practice/20261211T131748/mission.jsonl](docs/results/practice/20261211T131748/mission.jsonl)(2026-12-12 추가, 물품별 Pi 명령·종료 코드·사람 확인 포함).
  - Enter는 v1에서 개입으로 기록하므로, 같은 결과라도 자율 성공에는 들어가지 않는다.

## 김민식

### 담당 기능
- **교사-학생 VLA**(`feature/simulation-vla`, 2026-12-02 ~ 12-11, `simulation_vla_ws/`)
  - Isaac Sim 6.1 장면을 만들었다: 경기장, 실측 물품(실물 사진 텍스처), 찌그러짐 4종, 손목 D435 실측 내부값 fx 607.94, 앞 Pi 카메라(v11부터).
  - 규칙 교사(`sim/project3_teacher.py`)로 시연을 만들고 학생 VLA를 학습했다. 학생 체크포인트 16개(v1 ~ v12), 그중 7개 버전(v4, v6 ~ v9, v11, v12)을 실물에서 시험했다.
  - 학생 구조: 고정 SmolVLM2-500M 특징 + 1초 행동 묶음 헤드(0.1 s × 10). v8 손목 CNN 눈, v9 마지막 접근 주행, v10 지시 물품 · 물품 없음 정지, v11 정렬 깊이 · 앞 Pi 카메라, v12 Pi 빼기 학습 · 자세 입력.
  - 버전 기록: `simulation_vla_ws/docs/versions/`, 회고: `simulation_vla_ws/docs/2026-12-11-retrospective.md`
  - 실물 시험 스크립트: `tools/real_combo.py`(v11 · v12 콤보를 `--student` 하나로), `real_v11_exec.sh` · `real_v12_exec.sh`(학생 단독), `topic_rates.py`(토픽 Hz · 지연), `grip_to.py`. 12-13 `/tmp`에서 저장소로 옮김(옮긴 뒤 실물 재실행 없음)
  - Pi 수정 기록 `tools/pi_patches/`: 12-09 Pi에서 실행한 패치 5개(카메라 런치 · 깊이 프로필 · 영상 전송 JPEG q80 · 앞 Pi 카메라 xacro · 그리퍼 하한 30 mm)
- **실물 실행기** `learning/ros_student.py`
  - 입력: 손목 RGB(v11부터 깊이 · Pi 카메라 추가), 지시문, 관절값. 출력: 차체 vx · wz(v9부터), 팔 4관절 · 그리퍼 목표.
  - 속도 · 관절 한계는 잘라서 보내고, 추론 > 0.3 s 또는 영상 나이가 −0.1 ~ 0.45 s 밖이면 보내지 않는다.
  - `--trace`로 RGB · 원출력(`chunk`) · 평균 명령(`action`) · 실제 보낸 명령(`sent`) · 추론 시간을 기록한다.
- **정밀 도킹** `learning/precise_dock.py`: 손목 깊이 · 색으로 지시한 대상을 고른다. 후보가 여럿이거나 불확실하면 멈춘다.
- **물품 검출기** `learning/item_detector.py`(YOLO-seg, 12-10): 물품과 세움 · 눕힘을 판별해 정밀 도킹 · 학생에 넘긴다.
- **전체 미션 실행기** `learning/mission.py`: Nav2(AMCL)로 구역 주행 또는 순찰 → 정밀 접근 → VLA 집기 → 수거함 투입 → 손목 깊이로 수거함 안을 다시 봐서 완료 확인.
- **회차 생성기** `tools/draw_round.py`: 세 물품을 서로 다른 구역에 배정하고, 구역 안 위치 · 세움/눕힘 · 방향을 시드로 무작위로 뽑는다.
- **노션 설계안**: [Project 3 새 VLA 입출력 설계안](https://app.notion.com/p/teamsparta/Project-3-VLA-2a12dc3ef51482f5a58d812cac210fff)(12-08)
  - 입력: RGB 640×360, 깊이 424×240, 프롬프트, 관절 5
  - 출력: twist, 관절 목표 청크, 그리퍼 닫기 확률, 클래스 8모드
- **VLA 비교 문서**: [docs/05_vla_benchmark.md](docs/05_vla_benchmark.md)(이슈 #6)
  - 같은 조건 비교는 v9(손목 RGB만)와 v12(+ 깊이 · 앞 Pi · 자세)를 둘 다 같은 배치에 번갈아 잰다. 인계 거리는 버전이 배운 범위 안(v9 10 ~ 25 cm, v12 눕힘 약 5 cm · 세움 0 ~ 10 cm).
  - v9 손 배치 눕힌 물품 성공 5판 중 4판은 VLA가 아니라 코드 장치 `StallClose`가 그리퍼를 닫았다고 표시했다.
- **평가**: bag 재생 · 재계산 — 평가 회차 R1 ~ R4 bag을 재생해 대상 선택 · 명령 전송을 다시 계산, 원 회차와 일치(2026-12-13, [docs/04 §5](docs/04_bag_replay.md#5-재현-결과표))

### Issue / PR
| 구분 | 링크 | 내용 |
|---|---|---|
| Issue(담당) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/6 | 본인 모델과 온창범 VLA 벤치마크 비교 → [docs/05_vla_benchmark.md](docs/05_vla_benchmark.md)(2026-12-13). 지금까지의 결과 정리와 같은 조건 비교 방법까지. 같은 조건 시험은 미실시 |
| 커밋(`feature/docs-rewrite`) | [f607a6b](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/f607a6b1) · [6161cbe](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/6161cbe1) · [c55022b](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/c55022b8) | 김민식 담당 칸 · VLA 비교 문서 · `docs/04` 재계산 규칙 대조 → v9 눕힌 물품 성공 판의 `StallClose` 표시 → 같은 조건 비교를 v9 · v12 둘 다로 |
| PR 리뷰 | https://github.com/visualkhh/Lv3_M-O_Assignment/pull/7 | 산출물 문서 PR — `docs/04` 재계산 규칙을 원 코드와 대조(아래 "타인 코드 리뷰") |
| 브랜치 | https://github.com/visualkhh/Lv3_M-O_Assignment/tree/feature/simulation-vla | 교사-학생 VLA, 실물 실행기, 정밀 도킹, 물품 검출기, Nav2 미션 · 순찰 실행기, 회고. main에 병합하지 않음, PR 없음 |
| 커밋(`feature/simulation-vla`, 12-13) | [ec3d810](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/ec3d810) · [a3ae5d1](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/a3ae5d1) · [c0830dc](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/c0830dc) · [6d727d9](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/6d727d9) · [1bd946a](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/1bd946a) | 실물 시험 스크립트 · Pi 수정 기록을 저장소로 옮김 → 회고의 커밋 해시 정정 → 회고 요약에 가장 많이 간 3물품 미션(v11 `mission-1210-181514`: PET 수거, 종이팩은 사람이 말차 → 초코로 바꾼 뒤 수거, 캔 실패) 추가 → 버전별 교사 시연 · 학생 평가 대표 에피소드 영상 추가 → 대표 에피소드 문서에 버전별 변경점 · 결과 요약 · 버전 문서 링크 추가 |
| 커밋(main, 12-13) | [80e6538](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/80e6538) | 12-13 밤 실기 순찰 미션(v9 학생, `mission.py patrol --detector`) 코드 스냅샷을 [submission_20261213_v9_mission/](submission_20261213_v9_mission/README.md)에 복사(기준 `feature/simulation-vla-v9-mission` f06edec + 12-13 작업분, 시험 114 통과 기재). 영상 · 체크포인트 제외 |

### 직접 수행한 시험 (시뮬레이션 · 연습, 평가 회차 아님)
평가 시험: bag 재생 · 재계산(E-20261213-R1 ~ R4) — 대상 선택 · 보류, 명령 전송 · 거부가 원 회차와 **일치**했다. 배치 · 그리퍼 분리는 넣은 물품이 없어 대상 없음([docs/04 §5](docs/04_bag_replay.md#5-재현-결과표)). 재계산 출력은 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)에 있다. 아래는 본인 VLA 연습 기록이다.

| 회차 ID | 시험 종류 | 기대값 | 실제 결과 | 증거 |
|---|---|---|---|---|
| Isaac 시드 280 · 281 | 학생 VLA 집기(시뮬레이션) | 집기 성공 | v1 2/6, v2 1/6, **v3 6/6** | `simulation_vla_ws/README.md` "학생(VLA) 학습과 단독 시험" |
| Isaac 시드 100 ~ 109 | 교사 시연(v6 장면) | 성공 | 30/30(기존 장면 27/30) | 같은 README "손가락 충돌체 (v6)" |
| Isaac 시드 300 ~ 309 | 찌그러진 캔 · 종이팩 교사 | 성공 | 20/20 | 같은 README "손상 물품 충돌체 (v6)" |
| Isaac v9 평가 | 학생 집기(시뮬레이션, 10 ~ 25 cm 접근) | 집기 성공 | 57/60, 손상 27/30 | `simulation_vla_ws/docs/versions/v09.md` |
| Isaac v12 평가(시드 280 ~ 299, 손상 440 ~ 449) | 학생 집기(실물 규칙 켬) | 집기 성공 | 잡기 43/53, 물품 없음 정지 7/7, 손상 24/29. 실패 10개는 모두 눕힌 물품 | `simulation_vla_ws/docs/versions/v13-plan.md` "정하기 전에 볼 것" |
| 2026-12-04 실물 | 규칙 집기 `teacher_grasp`(기준선, 도킹 자세 시작) | 들어 올림 | 10/12(종이팩 2/2, PET 4/6, 캔 4/4) | 회고 §7.5, `~/waffle_mpx/learning_runs/grasp-20261204-*/grasp.json`(저장소 밖) |
| 2026-12-06 실물 | v8 학생 집기(세운 캔 · 종이팩, 누운 종이팩 · 페트) | 잡기 | 10/22<br>1. 세운 캔 미끄러짐(집게 중심이 11 mm 앞)<br>2. 세운 종이팩은 팔 처짐으로 손끝 46 mm 낮음<br>3. 누운 두 물품은 닫지 않음 → 도착 대기 · 정지 감지 닫기를 추가 | [docs/results/vla_kms/real-results_v4-v9.csv](docs/results/vla_kms/real-results_v4-v9.csv), 회고 §7.3.2 |
| 2026-12-07 · 12-11 실물 | v9 학생 집기(손 배치 단독 + 순찰) | 잡기 · 수거 | 손 배치 7/14, 순찰 집기 4/9, 수거함 투입 3(`patrol-1207-191909` 세운 캔 · PET, `patrol-1211-153626` 누운 캔). 손 배치 눕힌 물품 성공 5판 중 4판(145333 · 154109 · 154324 · 154510)은 `StallClose`가 그리퍼를 닫음 | [real-results_v4-v9.csv](docs/results/vla_kms/real-results_v4-v9.csv), [patrol-1207-191909_mission.jsonl](docs/results/vla_kms/patrol-1207-191909_mission.jsonl), 회고 §7.3.3 · §7.6 |
| 2026-12-10 실물 | v11 학생 집기(손 배치, 정밀 접근 뒤 콤보, 구역 미션) | 잡기 · 수거 | 손 배치 2/7, 콤보 5(+5?)/23, 미션 집기 5/8, 수거함 투입 4. 눕힌 캔은 7판 모두 팔을 안 내림(실물 Pi 화면이 원인) | [real-results_v11-v12.csv](docs/results/vla_kms/real-results_v11-v12.csv), `simulation_vla_ws/docs/versions/v11.md` |
| 2026-12-11 실물 | v12 학생 집기(손 배치, 콤보, 순찰) | 잡기 · 수거 | 손 배치 3/14, 콤보 1/3, 순찰 집기 3/9, 수거함 투입 0. 학습한 자리보다 먼 배치에서 팔을 안 내림 | [real-results_v11-v12.csv](docs/results/vla_kms/real-results_v11-v12.csv), 회고 §5.9 |
| 2026-12-07 ~ 12-11 실물 | Nav2(AMCL) 미션 · 순찰 주행 | 목표 도착 | 구역 이동 13/13, 물품 접근 27/28, 수거함 이동 9/11, 순찰 정지점 14/25(실패 11 중 9가 `patrol-1211-132943` 한 실행). 장애물 우회 시험 기록 없음 | 회고 §6.6, `~/waffle_mpx/learning_runs/{mission,patrol}-*/mission.jsonl`(저장소 밖) |

### 타인 코드 리뷰
| PR | 리뷰한 코드 위치 | 의견 / 검증 결과 |
|---|---|---|
| [#7](https://github.com/visualkhh/Lv3_M-O_Assignment/pull/7) 산출물 문서 | `docs/04 §4` 대상 선택 · 보류 ↔ `L/demo_nav_pick_test_20261207/pi/yolo_check.py` | 규칙(같은 클래스, conf ≥ 0.62, 깊이 ROI 덮음 ≥ 0.5, 3장 중 2장)은 코드와 같다. 빠진 것: ① 깊이 ROI는 `/yolo_item/result`에 없고 `pick_<RUN>.json`의 `yolo.per_frame[].roi`에만 있다 ② 3장 중 한 장이라도 2.0 s 안에 안 오거나 req · stamp · 모델 · τ · 해상도가 다르면 2/3 판정 전에 후보 전체를 뺀다(fail-closed). bag에는 늦게 온 결과도 남으므로 요청 → 결과 수신 2.0 s 조건을 같이 적용해야 한다 ③ 결과는 통과 / 다른 물품 / 확인 안 됨 3가지다 → `docs/04 §4` 표 고침 |
| #7 | `docs/04 §4` 명령 전송 · 거부 ↔ `pi_exec_cont.py` | 저장소에 판이 2개다. `L/demo_nav_pick_test_20261207/pi/pi_exec_cont.py`(SPEED-X2, twist 상한 0.16 / 0.40)와 `L/pi_exec_cont.py`(옛 판, 0.08 / 0.20). `mission_run.py`의 `APPROVED_PI_SHA`에 `pi_exec_cont.py`가 없어 Pi에 깔린 판을 시작 때 확인하지 않는다 → 평가 회차에 sha256을 적도록 함. 그 밖에 clamp는 `twist`에만 쓰이고(전진 · 후진은 0.08 고정, 회전은 0.20), 정지는 앞 ±20° 구역의 세 번째 가까운 점 < 0.30 m(0.22 m 이하 무시), 0.30 ~ 0.70 m 감속, `/scan` 1 s 끊김 정지, 램프(0.25 m/s² · 1.5 rad/s²)가 있다. 정지 사유는 토픽이 아니라 로그로만 남는다 → `docs/04 §4` 표 고침 |
| #7 | `docs/04 §4` 완료 판정 ↔ `search_spin.py` `deliver()` | `inside`는 수거함 앞 끝 위치(라이다 재고정 결과 `bin_reloc_used`)와 link1 TF로 계산해 `/tf`만으로는 다시 못 구한다 → 입력에 `pick_<RUN>.json`의 `bin_reloc_used` · `bin_final` 추가. 팔을 더 뻗은 회차는 `inside`가 측정값이 아니라 목표값으로 기록되므로 ±5 mm 일치 예측은 뻗지 않은 회차에만 쓴다. 옆 오차 판정은 `|lateral − tip_y| ≤ 0.12 − 물품 반폭 − 0.02`(`drop_lateral_ok`)다 → `docs/01 §5` 문구도 고침 |

### 시스템 설명
- **설명에 사용한 회차**: `patrol-1207-191909` 세운 캔(v9, 2026-12-07 19:20 ~ 19:24, 연습). 기록 [patrol-1207-191909_mission.jsonl](docs/results/vla_kms/patrol-1207-191909_mission.jsonl)
- **담당 기능 입력 / 출력** (학생 VLA v9)
  - 입력: 손목 D435 RGB, 지시문("세워진 캔을 집어 들어 올려"), 관절값
  - 출력: 1초 묶음(10스텝)의 차체 vx · wz, 팔 4관절 · 그리퍼 목표 → `ros_student.py`가 속도 · 한계를 잘라 `/cmd_vel`, `/arm_controller` · `/gripper_controller`로 보낸다
- **앞 단계 → 내 단계 → 다음 단계 연결**
  1. 순찰 첫 정지점에서 손목 깊이로 9방향을 보고, 세운 캔을 0.59 m에서 찾았다.
  2. Nav2가 캔 앞 접근점으로 갔다(19:20:41, 위치 오차 8.8 cm · 방향 0.7°).
  3. 정밀 도킹이 종료 0으로 끝났고(19:20:55), 집기 전 검사에서 거부가 없었다.
  4. 학생 VLA v9가 다가가 내려 쥐었다. 그리퍼 4.1 mm · 0.229 A로 쥠(`held: true`)을 판정했다(19:21:58).
  5. Nav2로 캔 수거함 앞까지 갔다(19:22:36, 위치 오차 4.4 cm · 방향 6.1°).
  6. 넣은 뒤 손목 깊이로 수거함 안을 다시 봤다. 바닥 위 점 2,844개, 높이 p95 149.8 mm, 점 중앙이 수거함 중심에서 (3.0, 27.5) mm → `complete: true`(19:23:05).
  7. 들어온 길로 0.61 m 물러나(19:23:54) 다음 정지점으로 순찰을 이었다. 같은 실행에서 세운 PET도 넣었고, 종이팩은 두 번 놓쳤다.
- **확인하지 못한 한계**
  - 연습 실행이라 회차 ID · 기대값을 미리 정하지 않았고, bag · 영상이 없다.
  - 배치는 줄자로 재지 않았다. (3.0, 27.5) mm는 수거함 위치를 지도 도면 값으로 둔 깊이 점의 중앙값이다.
  - 이 순찰은 차체 전진 · 회전 한도(BaseFence)를 넣기 전에 시작했다.
  - 같은 날 v9의 다른 순찰 2개(`184648`, `193524`)와 구역 미션 20개는 수거 0이었다(회고 §6.6).

## 온창범

### 담당 기능
- Pi 런타임 `search_spin.py`: 찾기 · 3D 위치 · 다가가기 · 집기 · 운반 · 넣기
- PC 미션 실행기 `mission_run_v2/mission_run.py`, YOLO 물품 확인(`yolo_item/`)
- LLM 미션 대화 `mission_run_v2/llm_mission.py`(로컬 gemma4:e4b, 되묻기 · 이동 · 회전 · 출발점 / 처음 보기 자리 가기)와 미션 bag 녹화 `mission_all.sh bag`. 평가 회차도 이 대화로 실행([이슈 #9](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/9))
- 평가 회차 사이 코드 수정: SETASIDE-NEAR-01 · TF-START-01 · CARRY-2.5, 3회차 뒤 ROT-BACK-01([docs/01 §8-1](docs/01_mission_map.md#8-1-평가-회차-중-바뀐-코드))
- 평가 시험 실행(김현하 담당분 포함, 2026-12-13): 전체 미션, 찾기 위치 · 대상 판단 단위 시험, 포켓몬 소다 집기(기록은 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) 첨부)
- 평가 회차 실제 기록 정리 · 업로드: 전체 미션 R1 ~ R4 + 무효 R3V · R3V2 · R4V, 찾기 단위 시험 U01 ~ U16, bag 정보([docs/results/rounds/](docs/results/rounds/README.md), [docs/results/bags/](docs/results/bags/README.md))
- 원주 촬영 · 학습 자료, 자동 교사(`auto_teach.py`), VLA v5 1회 학습 · 평가(기준선 못 넘음 → 학습 시도 멈춤, 2026-12-13 결정)
- VLA 오프라인 시험판(고정 SmolVLM2 특징 + ridge): V0 다가가기(12-10), 탐색판(12-11), 잡기 v6(12-12) · v7(12-13), v5(12-13). 결과 모음 [docs/results/vla_ocb/](docs/results/vla_ocb/README.md). 모두 오프라인, 실물 0회
- VLA 비교 문서 보완: [docs/05_vla_benchmark.md](docs/05_vla_benchmark.md) §1 온창범 열 · §2-2 · §2-4 · §6(이슈 #6)
- Pi 드라이버 패치, OpenCR 펌웨어 스크립트, 팀원 Pi 준비 스크립트

### Issue / PR
| 구분 | 링크 | 내용 |
|---|---|---|
| PR(병합) | https://github.com/visualkhh/Lv3_M-O_Assignment/pull/1 | 팀 정책 채택 — 워크스페이스를 `ros2_ws/src`로 교체 |
| Issue | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/2 | 자동 교사 팀원 로봇 값 요청(로봇 번호 · 팔 영점 · 맡은 물품). 영점 파일을 `~/arm_poses.json`으로 정정하는 댓글. #3은 중복으로 닫음 |
| Issue | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/4 | 누운 페트(pokeball) 잡기 후보 실물 시험 부탁(잡기 거리 0.275 ~ 0.305 m) |
| Issue(담당) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5 | 테스트 중 나온 bag 저장 — 진행은 [docs/results/bags/](docs/results/bags/) |
| Issue(작성) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/9 | 미션 지시 해석: 헤드 파일 → 로컬 LLM(gemma4) 변경 내용과 평가 중 코드 변경 — 문서 반영 요청 → [docs/01 §3 · §8-1](docs/01_mission_map.md#3-작업-지시--대상-판단), [docs/02](docs/02_system_design.md) |
| 커밋 | `bbb07e9`, `541d6e9`, `0b0e420`, `e0ce9f3`, `c27a759` 등 | main 직접 커밋(PR 없음) — 워크스페이스 교체, VLA v5, 영점 정정, 팀원 Pi 준비, 펌웨어 |
| 커밋(`feature/docs-rewrite`, 이슈 #6) | [c9e4ab7](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/c9e4ab7) · [d523801](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/d523801) | VLA 탐색판 · 잡기 v6 · v7 코드 · 사전 등록 · 결과 원본 → VLA 비교 문서에 온창범 VLA 결과(V0 · 탐색 · v6 · v7) · 참고 모델 · 의견 보완 |
| 커밋(`feature/docs-rewrite`) | [1f999ab](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/1f999ab) | 실제 기록으로 평가 회차 1 ~ 3(+무효 1) · 찾기 단위 시험 16 추가(Pi `pick_*.json` · `console_*.log`, PC bag `records/` · `bag_info`, 로봇 단계 사진, 배치, `find_check.csv`) |
| 커밋(main, 12-13 평가 뒤) | [94bc92b](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/94bc92b) · [df42e05](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/df42e05) · [68c778c](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/68c778c) · [52a91d7](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/52a91d7) · [4257732](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/4257732) · [42fe732](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/42fe732) · [9589cc6](https://github.com/visualkhh/Lv3_M-O_Assignment/commit/9589cc6) | 시연 판 Pi 미션 폴더(`search_spin` 397ad23d) · PC 실행기(`mission_run` c6eb49d6, 대화 입력 `vla_skill_v1/`) · 추가 측정 명령서 → 최종 Pi 폴더(`search_spin` f5fe6508: ROT-BLOCK-03 · J1-CARRY-01 · ALIGN-LOOK-01 등) · 최종 PC 실행기(`mission_run` 33097c9e) → TF-WAIT-01 설치(`search_spin` 44c0d263 · `mission_run` 8edee0ea). 변경 이유는 [docs/01 §8-1](docs/01_mission_map.md#8-1-평가-회차-중-바뀐-코드) |

### 직접 수행한 시험 (실물 · 오프라인, 연습 — 평가 집계 아님)
| 회차 ID | 시험 종류 | 기대값 | 실제 결과 | 증거 |
|---|---|---|---|---|
| 20261211T094239 | 콜라 세움 `--bin` | 넣기(종료 0) | 종료 0, inside 0.075 / lateral 0.009 m | `ros2_ws/src/artifacts/demo_photos/launch_261211094214/` |
| 20261211T132049 | 3품 미션 중 포켓볼 | 넣기(종료 0) | 종료 0, inside 0.08 / lateral 0.01 m | `ros2_ws/src/artifacts/demo_photos/launch_261211131718/` |
| 20261211T103100 | 누운 콜라 집기(O4) | 잡고 내려놓기 | 종료 0 | `ros2_ws/src/artifacts/demo_photos/launch_261211103046/` |
| 전체 | 개발 회차 67 | — | [docs/results/real_runs.csv](docs/results/real_runs.csv) | |
| VLA V0 (12-10, 오프라인) | 다가가기 바퀴 + 그리퍼 폭 | 기준선보다 나음 | wz 부호 .991 / 상수 .579. vx · 그리퍼 폭은 기준선 수준 이하 → 방향(wz)만 근거 | `ros2_ws/src/artifacts/vla_v0/RESULTS.md` |
| VLA 탐색판 (12-11, 오프라인) | 찾기 · 다가가기 바퀴, 검증 2/7회차 | 기준선보다 나음 | search vx MAE 22 % 나음, approach vx 7.5 %(기준 10 % 미달). 사전 기준 최소 회차 미달 → 탐색용 | [RESULTS.md](ros2_ws/src/artifacts/vla_v1_team_explore_20261211/RESULTS.md) |
| VLA 잡기 v6 (12-12, 오프라인) | 팔 목표 + vx, 검증 6/29회차 | 기준선보다 나음 | 세 지표 모두 기준선 못 넘음 | [RESULTS.md](ros2_ws/src/artifacts/vla_grasp_v6/RESULTS.md) |
| VLA 잡기 v7 (12-13, 오프라인) | 사진 → 물품 위치(팔은 IK), v6와 같은 6회차 | 위치 p90 ≤ .010 m | p90 .061 m(평균 기준선 .111 m) → 불합격. 같은 holdout 두 번째 사용이라 독립 검증 아님 | [RESULTS.md](ros2_ws/src/artifacts/vla_grasp_v7/RESULTS.md) |
| VLA v5 (12-13, 오프라인) | 찾기 회전 · 큰 접근 · 수거함 찾기 · 운반 바퀴, 검증 6/28회차 | 기준선보다 나음 | 찾기 · 큰 접근 모두 기준선보다 낫지 않음, 수거함 찾기 · 운반은 자료 부족으로 학습 안 함 → **학습 시도 멈춤** | [RESULTS.md](ros2_ws/src/artifacts/vla_v1_team_v5/RESULTS.md) |

### 평가 회차 기록 (실물, 2026-12-13 — 평가 집계)
| 회차 ID | 시험 종류 | 기대값 | 실제 결과 | 증거 |
|---|---|---|---|---|
| E-20261213-R1 | 전체 미션 3품(콜라 누움 · 포켓볼 누움 · 초코에몽 세움) | 3품 넣기 | 넣기 0/3, fail. 콜라 접근이 세운 초코에몽(.24 m)에 막혀 무한 대기 → Ctrl+C | [links.md](docs/results/rounds/E-20261213-R1/links.md) |
| E-20261213-R2 | 전체 미션 3품(콜라 세움 · 포켓볼 누움 · 초코에몽 세움) | 3품 넣기 | 넣기 0/3, fail. 초코 집기 빈손 → Ctrl+C, 다시 명령 뒤 운반 길 상한(12) · 수거함 못 찾음(3 ×2) | [links.md](docs/results/rounds/E-20261213-R2/links.md) |
| E-20261213-R3V | 전체 미션 3품(R3과 같은 배치) | 3품 넣기 | 무효(배터리 소진) | [links.md](docs/results/rounds/E-20261213-R3V/links.md) |
| E-20261213-R3V2 | 전체 미션 3품(R3과 같은 배치) | 3품 넣기 | 무효(회차 중 손으로 옮긴 오류). 넣기 0/3 | [links.md](docs/results/rounds/E-20261213-R3V2/links.md) |
| E-20261213-R3 | 전체 미션 3품(콜라 누움 · 포켓볼 세움 · 초코에몽 세움) | 3품 넣기 | 넣기 0/3, fail. 찾기 회전 막힘 뒤 물러서기 불가 · 거짓 낮은 장애물 칸 · 운반 정렬점 앞에서 무한 대기, 마지막은 시작 거부(2) | [links.md](docs/results/rounds/E-20261213-R3/links.md) |
| E-20261213-R4V | 전체 미션 3품(R4와 같은 배치) | 3품 넣기 | 무효(배터리 소진) | [links.md](docs/results/rounds/E-20261213-R4V/links.md) |
| E-20261213-R4 | 전체 미션 3품(콜라 · 포켓볼 · 초코에몽 모두 세움) | 3품 넣기 | 넣기 0/3, fail. 처음 보기 회전이 기억 장애물(세운 콜라)로 멈춘 뒤 물러서기 불가로 무한 대기 → Ctrl+C, 다시 미션에서 YOLO 응답 없음(2) | [links.md](docs/results/rounds/E-20261213-R4/links.md) |
| E-20261213-U01 ~ U07 | 찾기 위치(세운 콜라, 테이프 7곳) | 찾음(종료 0) | 4/7, 위치 오차 14.6 ~ 101.9 mm | [find_check_20261213.csv](docs/results/find_check_20261213.csv) |
| E-20261213-U08 ~ U16 | 대상 판단(정상 · 모호 · 부재 각 3) | 정상 찾음 · 모호 보류 · 부재 못 찾음 | 정상 3/3 · 모호 0/3 · 부재 2/3 | [find_check_20261213.csv](docs/results/find_check_20261213.csv) |
| — | 포켓몬 소다 집기(라벨 있음 · 없음, 세움 · 누움 각 5) | 집기 성공 | [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) 첨부 | [docs/03 §4](docs/03_tests_metrics.md#4-시험-계획-11차-회의-2026-12-11-결정-항목마다-최소-5회) |

### 타인 코드 리뷰
| PR | 리뷰한 코드 위치 | 의견 / 검증 결과 |
|---|---|---|
| [#7](https://github.com/visualkhh/Lv3_M-O_Assignment/pull/7) 산출물 문서 | `docs/04 §3` 녹화 명령 | 위치 인자 토픽은 ROS 2 Lyrical `ros2 bag record`에서 `unrecognized arguments`로 실패 → `--topics` 추가(PC에서 재현). 미션과 같이 녹화하는 `mission_all.sh bag` 절(§3-1) 추가 |
| #7 | `docs/03 §2 · §3` | 저장소에 없다던 3품 미션 `mission.jsonl` 원본 추가, PC 미션 기록 32 물품 회차 표(`practice_missions.csv`, 생성기 `docs/tools/mission_runs.py`)와 지표별 연습 실측 칸 추가 |
| #7 | `docs/01 §8` · 기준 SHA | v1이 기준으로 삼은 `search_spin` d18e124a · `mission_run` 3171ab53 뒤에 코드가 바뀌었다(98d913fa · a1695546) → 변경 이력 줄 추가, 평가 회차에 판을 적도록 함 |
| [#7 변경 요청](https://github.com/visualkhh/Lv3_M-O_Assignment/pull/7) | `docs/results/eval_rounds.csv` · `rounds/` · `docs/03` 실측 | 문서의 평가 회차가 Pi 실제 기록(시각 · run id)과 맞지 않음 → 삭제 요청. 실제 기록으로 다시 올림(1f999ab) |

### 시스템 설명
- **설명에 사용한 회차**: 20261211T132049(3품 미션 중 포켓볼 넣기, 종료 0)
- **담당 기능 입력 / 출력** (`search_spin.py --pick --bin`)
  - 입력:
    - `--item pokeball_soda220_label`
    - 손목 D435 컬러 · 정렬 깊이 · `camera_info`
    - `/scan`, `/odom`, `/joint_states`, tf
    - PC YOLO 결과 `/yolo_item/result`
  - 출력:
    - 바퀴: `/robot_task`(→ Pi `pi_exec_cont` → `/cmd_vel`)
    - 팔 · 그리퍼: `joint_trajectory`
    - 기록: 종료 코드, `pick_<RUN>.json`, 단계별 사진 메타
- **앞 단계 → 내 단계 → 다음 단계 연결**
  1. PC `mission_run.py`가 지시(`--items`)와 SHA 대조를 마치고 ssh로 이 회차를 시작했다.
  2. 수거함 태그를 찾았다.
  3. 깊이 후보 중 YOLO가 초코에몽 후보 2개를 3/3장으로 빼고 포켓볼을 통과시켰다.
  4. 0.42 m에서 다시 재고 IK로 집었다.
  5. 운반 → 정렬점 라이다 재고정 → 넣기(inside 0.08 / lateral 0.01 m)를 했다.
  6. 종료 0을 PC가 `done`으로 분류하고, 사람 확인(Enter) 뒤 다음 물품(누운 콜라)으로 넘어갔다.
- **확인하지 못한 한계**
  - 넣은 뒤 그리퍼 분리와 배치는 자동으로 다시 관측하지 않는다(사진 `binafter`를 사람이 봄).
  - TF를 이미지 촬영 시각이 아니라 최신 값으로 조회한다.
  - 이 회차의 `mission.jsonl` 원본: [docs/results/practice/20261211T131748/mission.jsonl](docs/results/practice/20261211T131748/mission.jsonl)(2026-12-12 추가, 물품별 Pi 명령·종료 코드·사람 확인 포함).
