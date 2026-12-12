# 개인 기여 기록 — B팀_M-O

> 발제문 요구: 단순 작업 목록이 아니라 **본인 구현, 직접 시험, 다른 팀원 코드 리뷰, 시스템 설명**의 근거를 남긴다. 평가자가 모든 링크를 열 수 있어야 한다.
> 저장소: https://github.com/visualkhh/Lv3_M-O_Assignment · 팀 노션: https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47
> 진행 방식: 올라운더로 각자 자기 로봇에서 전체 공정을 구현하다가, 2026-12-11 11차 회의에서 팀 구현을 온창범 코드 하나로 통일했다([README §2](README.md#2-진행-방식과-기준-결정)).
> 평가 회차 칸의 값은 **예측(실측 아님)**이다. 시험 뒤 "실제 결과" 칸을 채운다.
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
| 김현하 | 개인 구현 `srf-recycling-ws`(시뮬레이터 · SLAM/Nav2/MoveIt · SmolVLA), 팀 저장소 초기 구조 · 시뮬레이션 미션(12-05), 브랜치 2개(ROS 2 변환, 페트 자동 교사), 산출물 문서 | 시뮬레이션 통합 시험(11-29), 실기 SmolVLA 집기(12-11). 평가: 페트 집기 · 대상 판단 · 전체 미션 기록 | PR #1 병합. 리뷰 예정: 김민식 `simulation-vla` | PC 미션 실행기 · 판정(회차 20261211T132049) |
| 김민식 | `feature/simulation-vla`: Isaac 교사-학생 VLA(v1 ~ v10), 실물 학생 실행기, 정밀 도킹, Nav2 전체 미션 실행기, VLA 입출력 설계안 | Isaac 학생 시험(v3 6/6), 교사 시연(v6 30/30), 실물 v8 집기(12-06). 평가: 종이팩 집기 · VLA 단위 시험 · Nav · bag 재현 | 리뷰 예정: 산출물 문서 PR | 학생 VLA 집기(2026-12-06 실물 v8) |
| 온창범 | `ros2_ws/src` 전체(팀 기준 구현), `firmware/` | 실물 개발 회차 67(연습). 평가: 콜라 집기 · 회수 · 3D 실측 · SLAM 비교 | 리뷰 예정: 산출물 문서 PR | 회차 20261211T132049로 작성 |

## 김현하

### 담당 기능
- **올라운더 단계 개인 구현**: `srf-recycling-ws`(개인 저장소 `github.com/visualkhh/ros2`, 2026-10-27 ~ 12-11)
  - 같은 엔진으로 실기와 MuJoCo 시뮬레이터를 돌린다(2.4 × 2.0 m 미로, 물품 · 상자 · 회수통 모형).
  - SLAM(cartographer) · Nav2 · MoveIt · YOLO-OBB 검출 · SmolVLA 집기 · 웹 Viz를 묶었다.
  - 장면은 `normal` / `multi` / `ambiguous` / `absent`로 바꿔 돌린다.
- **팀 저장소**:
  - 초기 구조와 시뮬레이션 미션(12-05 `main` 커밋 `a1e4427` ~ `1c6d939`)
  - ROS 2 변환 브랜치 `feature/convert-srf-to-ros2`(12-06, 미병합)
  - 페트 자동 교사 PC · Pi 실행 스크립트 `feature/pet-auto-teach`(12-11, 미병합)
- **산출물 문서**: README, `docs/01` ~ `05`, `docs/map`, 실물 회차 표 생성(`docs/tools/real_runs.py`)
- **경기장 지도 v1**(`docs/map/arena_map_v1.*`): srf 시뮬레이터의 정답 지도
- **평가 시험 담당(v1)**: 포켓몬 소다 집기(라벨 있음 · 없음), 대상 판단 단위 시험, 전체 미션 회차 기록 · 지표 계산

### Issue / PR
| 구분 | 링크 | 내용 |
|---|---|---|
| PR(병합) | https://github.com/visualkhh/Lv3_M-O_Assignment/pull/1 | 온창범 PR #1 병합(리뷰 코멘트 없음) |
| Issue(작성) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5 | bag 저장 요청 → 담당 온창범 |
| Issue(작성) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/6 | 모델 벤치마크(김민식 모델 대 온창범 VLA) 비교 문서 요청 → 담당 김민식 |
| 브랜치 | https://github.com/visualkhh/Lv3_M-O_Assignment/tree/feature/pet-auto-teach | 페트 자동 교사 PC · Pi 실행 스크립트(`ros2_ws/lessons-pc-auto-teach.sh`, `lessons-pi-auto-teach.sh`). PR 없음 |
| 브랜치 | https://github.com/visualkhh/Lv3_M-O_Assignment/tree/feature/convert-srf-to-ros2 | srf 미션의 ROS 2 변환, HIL 시뮬레이션, 3품 미션 검증. PR 없음 |
| PR | 브랜치 `feature/docs-rewrite` | 산출물 문서(README · docs · contributions) 전면 재작성 — 리뷰어 온창범 · 김민식 |

### 직접 수행한 시험 (평가 회차 아님)
| 회차 ID | 시험 종류 | 기대값 | 실제 결과 | 증거 |
|---|---|---|---|---|
| 2026-11-29 시뮬레이션 | 통합 시험(MoveIt · Nav · 명령 규칙 · bag) | 각 기능 통과 | 1. MoveIt TCP 오차 1.4 mm<br>2. Nav 장애물 앞 정지 후 도착<br>3. bag 52토픽 9,508 msgs, dropped 0<br>4. 단위 시험 srf 99 · sim 5 · bag 5 · ws 56 통과<br>5. VLM 정상 선택은 실패 | `srf-recycling-ws/documents/test-report-2026-11-29.md` |
| 2026-12-11 실기 | SmolVLA 캔 집기 | 잡기 | joint1 offset ±0.05 rad 둘 다 못 쥠. 원인은 좌우보다 닫는 때가 늦은 것 → offset 0으로 되돌림 | `srf-recycling-ws` git 로그(12-11 `tune(vla)`, `revert(vla)`) |
| E-포켓볼-라벨-세움 ×5 | 집기 | 예측 4/5 | (시험 후) | `docs/results/rounds/` |
| E-포켓볼-라벨-누움 ×5 | 집기 | 예측 0/5(이슈 #4) | (시험 후) | |
| E-대상판단 ×9 | 정상 · 모호 · 부재 각 3 | 예측 3/3 · 0/3 · 3/3 | (시험 후) | |

### 타인 코드 리뷰
| PR | 리뷰한 코드 위치 | 의견 / 검증 결과 |
|---|---|---|
| (예정) `feature/simulation-vla` PR | `learning/ros_student.py` 전송 전 검사(속도 · 관절 한계 · 지연 0.3 s / 0.45 s) | 리뷰할 점: 범위 밖 후보를 "자르기"가 아니라 "거부 · 미전송"으로 기록하는지(발제문 VLA ⑤) |

### 시스템 설명
- **설명에 사용한 회차**: 20261211T132049가 들어 있는 3품 미션(launch 261211131718)
- **담당 기능 입력 / 출력** (PC 미션 실행기 `mission_run_v2/mission_run.py`와 판정)
  - 입력: 작업 지시 `--items chocoemong190_choco,pokeball_soda220_label,coke250:lying`, `--first-view`, `--run`(Pi 회차 순서로 복원한 값, 원 명령 기록은 저장소에 없음)
  - 출력: 물품마다 Pi로 보내는 ssh 명령(`search_spin.py --pick --bin …`), 종료 코드 판정(done / skip / stop / unknown), `mission.jsonl`
- **앞 단계 → 내 단계 → 다음 단계 연결**
  1. 시작 전: Pi 파일 11개 SHA를 대조했다(다르면 종료 2).
  2. 처음 보기 3이동(종료 0 ×3)을 했다.
  3. 초코: 종료 3 → skip으로 판정하고 다음 물품으로 넘어갔다.
  4. 포켓볼: 종료 0 → done으로 판정했다. 사람이 Enter를 쳤다.
  5. 누운 콜라: 종료 3 → skip으로 판정했다.
  6. 결과: 넣기 1/3이다.
- **확인하지 못한 한계**
  - 이 회차의 `mission.jsonl` 원본: [docs/results/practice/20261211T131748/mission.jsonl](docs/results/practice/20261211T131748/mission.jsonl)(2026-12-12 추가, 물품별 Pi 명령·종료 코드·사람 확인 포함).
  - Enter는 v1에서 개입으로 기록하므로, 같은 결과라도 자율 성공에는 들어가지 않는다.

## 김민식

### 담당 기능
- **교사-학생 VLA**(`feature/simulation-vla`, 12-08 커밋 7개, `simulation_vla_ws/`)
  - Isaac Sim 6.1 장면을 만들었다: 경기장, 실측 물품, 찌그러짐 4종, 손목 D435 실측 내부값 fx 607.94.
  - 스크립트 교사(`sim/project3_teacher.py`)로 시연을 만들고 학생 VLA를 학습했다.
  - 학생 구조: 고정 SmolVLM2-500M + 행동 묶음 헤드(`train_chunk.py`). v8은 손목 눈 CNN, v9는 접근 주행 포함, v10은 지시 물품 조건 · 물품 없음 정지.
- **실물 실행기** `learning/ros_student.py`
  - 입력: 손목 RGB, 지시문, 관절값. 출력: 팔 4관절 · 그리퍼 목표.
  - 속도 · 관절 한계를 자르고, 추론 > 0.3 s 또는 영상 > 0.45 s면 보내지 않는다.
  - `--trace`로 RGB · 원출력 · 평균 명령 · 실제 보낸 명령을 기록한다.
- **정밀 도킹** `learning/precise_dock.py`: 손목 깊이 · 색으로 지시한 대상을 고른다. 후보가 여럿이거나 불확실하면 멈춘다.
- **전체 미션 실행기** `learning/mission.py`: Nav2(AMCL)로 구역 주행 → 정밀 접근 → VLA 집기 → 수거함 투입 → 새 관측으로 완료 확인.
- **회차 생성기** `tools/draw_round.py`: 세 물품을 서로 다른 구역에 배정하고, 구역 안 위치 · 세움/눕힘 · 방향을 시드로 무작위로 뽑는다.
- **노션 설계안**: [Project 3 새 VLA 입출력 설계안](https://app.notion.com/p/teamsparta/Project-3-VLA-2a12dc3ef51482f5a58d812cac210fff)(12-08)
  - 입력: RGB 640×360, 깊이 424×240, 프롬프트, 관절 5
  - 출력: twist, 관절 목표 청크, 그리퍼 닫기 확률, 클래스 8모드

### Issue / PR
| 구분 | 링크 | 내용 |
|---|---|---|
| Issue(담당) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/6 | 본인 모델과 온창범 VLA 벤치마크 비교 문서 — TODO(김민식): 벤치마킹 문서 작성(공통 시험 조건 · 성공률 · 시간 · 오차 비교) |
| 브랜치 | https://github.com/visualkhh/Lv3_M-O_Assignment/tree/feature/simulation-vla | 교사-학생 VLA, 실물 실행기, Nav2 미션 실행기. PR 없음 |

### 직접 수행한 시험 (시뮬레이션 · 연습, 평가 회차 아님)
| 회차 ID | 시험 종류 | 기대값 | 실제 결과 | 증거 |
|---|---|---|---|---|
| Isaac 시드 280 · 281 | 학생 VLA 집기(시뮬레이션) | 집기 성공 | v1 2/6, v2 1/6, **v3 6/6** | `simulation_vla_ws/README.md` "학생(VLA) 학습과 단독 시험" |
| Isaac 시드 100 ~ 109 | 교사 시연(v6 장면) | 성공 | 30/30(기존 장면 27/30) | 같은 README "손가락 충돌체 (v6)" |
| Isaac 시드 300 ~ 309 | 찌그러진 캔 · 종이팩 교사 | 성공 | 20/20 | 같은 README "손상 물품 충돌체 (v6)" |
| 2026-12-06 실물 | v8 학생 집기(세운 캔 · 종이팩, 누운 종이팩 · 페트) | 잡기 | 1. 세운 캔 미끄러짐(집게 중심이 11 mm 앞)<br>2. 세운 종이팩은 팔 처짐으로 손끝 46 mm 낮음<br>3. 누운 두 물품은 닫지 않음 → 도착 대기 · 정지 감지 닫기를 추가 | 같은 README "실물 실행기". 원본 `learning_runs/real-results.csv`는 저장소에 없음 |
| E-초코 · 말차 세움 ×10 | 집기 | 예측 각 3/5 | (시험 후) | `docs/results/rounds/` |
| E-VLA-세움 / 눕힘 | 학생 VLA 집기 단위 시험(`--trace`) | 예측: 세움 성공, 눕힘 실패 가능 | (시험 후) | |
| E-Nav ×3 | Nav2 목표 주행 · 장애물 | 예측: 도착, 우회 일부 실패 | (시험 후) | |

### 타인 코드 리뷰
| PR | 리뷰한 코드 위치 | 의견 / 검증 결과 |
|---|---|---|
| (예정) 산출물 문서 PR | `docs/04_bag_replay.md` 재계산 항목 · `docs/03` VLA 단위 시험 | 리뷰할 점: 재계산 규칙이 원 코드(`yolo_check.py`, `pi_exec_cont.py`)와 같은지 |

### 시스템 설명
- **설명에 사용한 회차**: 2026-12-06 실물 v8 집기(세운 종이팩)
- 담당 기능 입력 / 출력 (학생 VLA):
  - 입력: 손목 D435 RGB, 지시문(예: "누운 캔을 집어"), 관절값
  - 출력: 1초 묶음(10스텝)의 팔 4관절 · 그리퍼 목표 → 코드가 속도 · 한계를 검사하고 `/arm_controller` · `/gripper_controller`로 보낸다
- **앞 단계 → 내 단계 → 다음 단계 연결**
  1. 정밀 도킹(`precise_dock.py`)이 손목 깊이 · 색으로 세운 종이팩을 고르고 도킹 자세까지 차체를 옮겼다.
  2. 준비 자세 뒤 학생 VLA가 12.5 s 동안 0.1 s마다 팔 · 그리퍼 목표를 냈다.
  3. 코드가 속도 · 한계를 검사해 보냈다.
  4. 쥠은 그리퍼 전류로 확인했다.
  5. 다음 단계는 미션 실행기의 수거함 투입이다.
- **확인하지 못한 한계**
  - VLA는 잡기 위치를 교사와 4 mm 차이로 요청했지만, 팔이 관절마다 4 ~ 10° 처져 손끝이 46 mm 낮고 28 mm 짧은 곳에서 닫혔다.
  - 실물 결과 원본(`real-results.csv`)이 저장소에 없다.

## 온창범

### 담당 기능
- Pi 런타임 `search_spin.py`: 찾기 · 3D 위치 · 다가가기 · 집기 · 운반 · 넣기
- PC 미션 실행기 `mission_run_v2/mission_run.py`, YOLO 물품 확인(`yolo_item/`)
- 원주 촬영 · 학습 자료, 자동 교사(`auto_teach.py`), VLA 계획 v5
- Pi 드라이버 패치, OpenCR 펌웨어 스크립트, 팀원 Pi 준비 스크립트

### Issue / PR
| 구분 | 링크 | 내용 |
|---|---|---|
| PR(병합) | https://github.com/visualkhh/Lv3_M-O_Assignment/pull/1 | 팀 정책 채택 — 워크스페이스를 `ros2_ws/src`로 교체 |
| Issue | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/2 | 자동 교사 팀원 로봇 값 요청(로봇 번호 · 팔 영점 · 맡은 물품). 영점 파일을 `~/arm_poses.json`으로 정정하는 댓글. #3은 중복으로 닫음 |
| Issue | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/4 | 누운 페트(pokeball) 잡기 후보 실물 시험 부탁(잡기 거리 0.275 ~ 0.305 m) — 결과 댓글 대기 |
| Issue(담당) | https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5 | 테스트 중 나온 bag 저장 — 진행은 [docs/results/bags/](docs/results/bags/) |
| 커밋 | `bbb07e9`, `541d6e9`, `0b0e420`, `e0ce9f3`, `c27a759` 등 | main 직접 커밋(PR 없음) — 워크스페이스 교체, VLA v5, 영점 정정, 팀원 Pi 준비, 펌웨어 |

### 직접 수행한 시험 (실물, 연습 — 평가 집계 아님)
| 회차 ID | 시험 종류 | 기대값 | 실제 결과 | 증거 |
|---|---|---|---|---|
| 20261211T094239 | 콜라 세움 `--bin` | 넣기(종료 0) | 종료 0, inside 0.075 / lateral 0.009 m | `ros2_ws/src/artifacts/demo_photos/launch_261211094214/` |
| 20261211T132049 | 3품 미션 중 포켓볼 | 넣기(종료 0) | 종료 0, inside 0.08 / lateral 0.01 m | `ros2_ws/src/artifacts/demo_photos/launch_261211131718/` |
| 20261211T103100 | 누운 콜라 집기(O4) | 잡고 내려놓기 | 종료 0 | `ros2_ws/src/artifacts/demo_photos/launch_261211103046/` |
| 전체 | 개발 회차 67 | — | [docs/results/real_runs.csv](docs/results/real_runs.csv) | |
| E-콜라 정상 · 찌그러짐 ×20 | 집기(세움 · 누움) | 예측 세움 5/5 · 4/5, 누움 3/5 · 2/5 | (시험 후) | `docs/results/rounds/` |
| E-회수 ×15 | 캔 · 페트 · 종이팩 넣기 | 예측 4/5 · 3/5 · 2/5 | (시험 후) | |
| E-3D ×5 | 3D 위치 실측 | 예측 1 ~ 2 cm | (시험 후) | |

### 타인 코드 리뷰
| PR | 리뷰한 코드 위치 | 의견 / 검증 결과 |
|---|---|---|
| [#7](https://github.com/visualkhh/Lv3_M-O_Assignment/pull/7) 산출물 문서 | `docs/04 §3` 녹화 명령 | 위치 인자 토픽은 ROS 2 Lyrical `ros2 bag record`에서 `unrecognized arguments`로 실패 → `--topics` 추가(PC에서 재현). 미션과 같이 녹화하는 `mission_all.sh bag` 절(§3-1) 추가 |
| #7 | `docs/03 §2 · §3` | 저장소에 없다던 3품 미션 `mission.jsonl` 원본 추가, PC 미션 기록 32 물품 회차 표(`practice_missions.csv`, 생성기 `docs/tools/mission_runs.py`)와 지표별 연습 실측 칸 추가(평가 실측 칸은 그대로 비움) |
| #7 | `docs/01 §8` · 기준 SHA | v1이 기준으로 삼은 `search_spin` d18e124a · `mission_run` 3171ab53 뒤에 코드가 바뀌었다(98d913fa · a1695546) → 변경 이력 줄 추가, 평가 회차에 판을 적도록 함 |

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
