# B팀_M-O — 재활용품 수거 로봇 (프로젝트 3 · 물류/공정 자동화 시나리오)

[PA] Physical AI 1기 **프로젝트(3) 물류/공정 자동화 시나리오 구현** 팀 저장소입니다.

- 팀: **B팀_M-O** — 김현하(팀장), 김민식, 온창범
- GitHub: https://github.com/visualkhh/Lv3_M-O_Assignment
- 발제문: https://app.notion.com/p/teamsparta/3-4252dc3ef51480a1b27bf5191d5eae3e
- 팀 노션: https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47
- 코드 기준: 2026-12-11 11차 회의에서 **온창범의 구현(`ros2_ws/src`) 하나로 통일**하기로 정했습니다. 이 저장소의 문서는 모두 그 코드를 기준으로 씁니다.

## 1. 한눈에 보기

**미션 한 문장**
출발 지점(▶)에서 출발한 TurtleBot3 Waffle + OpenManipulator-X 로봇이 경기장 바닥의 지정 재활용품(콜라 캔 · 포켓몬 소다 페트 · 초코에몽 팩)을 손목 D435로 찾아 집고, AprilTag로 구분된 수거함(캔 30 · 페트 31 · 종이팩 32)에 종류대로 넣습니다.

```
작업 지시(말 → 로컬 LLM gemma4:e4b → 물품 목록, 모호하면 되묻기)
 → 수거함 찾기(AprilTag)
 → 물품 찾기(깊이 후보 + YOLO 확인)
 → 3D 위치(D435 깊이 → odom 좌표)
 → 다가가기 · 다시 재기(0.42 m)
 → IK 집기 · 잡음 판정
 → 운반(본 바닥 A* / 지나온 길)
 → 정렬점 라이다 재고정
 → 수거함 앞 입구로 넣기
 → 후진 · 정면 자세 복귀
 → 다음 물품
```

| 문서 | 내용 |
|---|---|
| [docs/01_mission_map.md](docs/01_mission_map.md) | 미션 명세서 v1 · 맵 · 시작 배치 · 판정 · 변경 이력 |
| [docs/02_system_design.md](docs/02_system_design.md) | 시스템 구조도 · 공정 순서 · 좌표계 · 단위 · 토픽 · 안전 장치 |
| [docs/03_tests_metrics.md](docs/03_tests_metrics.md) | 기능별 시험 · 실물 회차 기록 · 지표 · 시험 계획 |
| [docs/04_bag_replay.md](docs/04_bag_replay.md) | ROS 2 bag 기록 · 재생 · 재계산 |
| [docs/05_vla_benchmark.md](docs/05_vla_benchmark.md) | VLA 모델 비교: 김민식 학생 VLA 대 온창범 VLA(이슈 #6) |
| [contributions.md](contributions.md) | 개인 기여(Issue · PR · 리뷰 · 시험) |

## 2. 진행 방식과 기준 결정

**역할 방식: 올라운더.** 팀 노션 "역할 분담"에서 세 명 모두 `all rounder`로 정했다.
- 기능별로 나누지 않고 각자 자기 TurtleBot으로 전체 공정(인식 · 주행 · 집기 · VLA)을 끝까지 만들어 보기로 했다.
- 그다음 가장 잘 동작하는 구현을 팀 기준으로 고르기로 했다.

| 날짜 | 회의 / 기록 | 내용 |
|---|---|---|
| 11-27 ~ 12-01 | 1 ~ 3차 회의 | 발제 파악, 포지션 · 진행 방향, 발제 변경 내용 팀간 공유 |
| 12-02 ~ 12-05 | 4 ~ 5차 회의, git (김현하) | 시스템 · 노드 설계, 시뮬레이션 미션 구현(모의 상태 기계 · VLA 검사기 · Docker). 12-05 커밋 `a1e4427` ~ `1c6d939` |
| 12-04 | 6차 회의 | 실제 환경 맞춤 준비(실물 자료 수집 · 라벨링 시작) |
| 12-07 | 7차 회의 "미션 소프트웨어 선정" | 각자 **실제로 움직이는 TurtleBot**을 만들어 돌려 본 뒤 미션 수행 소프트웨어를 고르기로 했다 |
| 12-08 | 8차 전략회의 | 김민식 · 김현하 로봇의 VLA 학습 결과로 최종 시험하기로 했다. 공통 VLA 입출력 초안: 입력 RGB · 깊이 640×360 + 프롬프트, 출력 twist + 관절 5 + 물품 클래스 |
| 12-08 | 브랜치 `feature/simulation-vla` (김민식) | Isaac 교사-학생 VLA(v1 ~ v12, 12-11 종료), 실물 학생 실행기, 정밀 도킹, 물품 검출기, Nav2 전체 미션 · 순찰 실행기 |
| 12-09 ~ 12-10 | 9 ~ 10차 회의 | VLA 학습 전략 수정, **개인별 TurtleBot 진행**(각자 실물 미션) |
| 12-11 | 브랜치 `feature/pet-auto-teach` (김현하) | 온창범 자동 교사를 페트 담당으로 돌리는 PC · Pi 실행 스크립트 |
| 12-11 | PR [#1](https://github.com/visualkhh/Lv3_M-O_Assignment/pull/1) (온창범 작성, 김현하 병합) | "팀 정책 채택 — 워크스페이스를 `ros2_ws/src`로 교체". 온창범 구현(`on_ros2_ws`, 12-09 ~ 12-11 커밋 85개)이 `ros2_ws/src`가 되고 이전 시뮬레이션 패키지는 삭제됐다 |
| 12-11 | 11차 회의 "문서작업 방향" | **온창범 구현 하나를 기준으로 진행**하기로 했다. 같은 날 실물 넣기 성공(콜라 run 20261211T094239, 3품 미션 중 포켓볼 run 20261211T132049). 성공률 시험 항목(항목마다 최소 5회)을 정했다 → [docs/03 §4](docs/03_tests_metrics.md#4-시험-계획-11차-회의-2026-12-11-결정-항목마다-최소-5회) |
| 12-12 | 문서 재작성 | 이전 문서 · 자산(scaffold README · docs · ai · docker · scripts)을 지우고, 산출물을 온창범 코드 기준으로 처음부터 다시 썼다. 이슈 [#5](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5)(bag), [#6](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/6)(모델 벤치마크)을 등록했다 |
| 12-13 | [이슈 #9](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/9) (온창범) | 미션 지시 해석을 로컬 LLM(gemma4:e4b) 대화로 바꿈. 평가 회차도 LLM 대화로 실행. 평가 회차 사이 코드 변경(SETASIDE-NEAR-01 · TF-START-01 · CARRY-2.5)은 [01 §8-1](docs/01_mission_map.md#8-1-평가-회차-중-바뀐-코드) |
| 12-13 | 평가 회차(실물) | 전체 미션 4회(+무효 3) 넣기 0/3 ×4 → 자율 성공률 0/4. 찾기 단위 시험 16: 찾기 위치 4/7, 대상 판단 정상 3/3 · 모호 0/3 · 부재 2/3. 원본 [docs/results/rounds/](docs/results/rounds/), 지표 [docs/03 §3](docs/03_tests_metrics.md#3-지표-평가용-회차-기준) |
| 12-13 | 평가 뒤 코드(main) | 온창범: 5 ~ 11회차(평가 집계 아님)에서 나온 문제를 고친 최종 판 `search_spin` 44c0d263 · `mission_run` 8edee0ea → [docs/01 §8-1](docs/01_mission_map.md#8-1-평가-회차-중-바뀐-코드). 김민식: v9 학생 순찰 미션 스냅샷 [submission_20261213_v9_mission/](submission_20261213_v9_mission/README.md) |

- 기준을 하나로 정한 뒤에도 팀원은 같은 코드로 자기 로봇에서 시험한다. 절차: `team_pi_setup.sh`, `AUTO_TEACH_COMMANDS_TEAM.md`, 로봇별 영점 `~/arm_poses.json`.
- 팀원 로봇의 자동 교사 자료는 VLA v5 학습에 합친다([이슈 #2](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/2)).
- 다른 팀원 모델과 온창범 VLA의 비교는 [docs/05_vla_benchmark.md](docs/05_vla_benchmark.md)([이슈 #6](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/6))에 정리했다.

## 3. 저장소 구조

```
.
├── README.md                      # 이 문서: 설치·실행·정지·초기화
├── contributions.md               # 개인 기여 기록
├── docs/                          # 산출물 문서 (+ results/ 실물 회차 표, tools/ 표 생성 스크립트)
├── firmware/                      # OpenCR 공식 펌웨어(V230127R1)와 올리기·컴파일 스크립트
└── ros2_ws/src/                   # 온창범 구현 (원본 설명: ros2_ws/src/README.md)
    ├── lessons/13-react/          # 주 작업 폴더 (튜터 저장소 waffle-mpx-lyrical의 같은 경로에 복사해 실행)
    │   ├── mission_run_v2/        # PC 미션 실행기 (mission_run.py)
    │   ├── demo_nav_pick_test_20261207/pi/   # Pi 런타임: search_spin.py(찾기·집기·운반·넣기), pi_exec_cont.py, auto_teach.py …
    │   ├── yolo_item/             # PC YOLO 물품 확인 노드
    │   ├── team_pi_setup/         # 팀원 Pi 준비 스크립트
    │   ├── vla_v1_team_v5.py      # VLA 학습 계획 v5 (사전 등록)
    │   └── *.md                   # 설계·명령서·요청/보고 기록
    ├── artifacts/                 # 결과 요약(사진·대용량 제외), COLCON_IGNORE
    ├── patches/                   # 튜터 저장소 Pi 드라이버 패치
    ├── tools/                     # lyrical_env.bash, cyclonedds_rx.xml, FCL 탐침
    ├── arm_poses.json             # 로봇 23 팔 영점 (로봇마다 다름)
    └── sim/                       # 외부 데이터셋 기준선(운영 미사용)
```

> 발제문: "기존 저장소를 쓰는 팀은 `project3/`에 정리". 이 저장소는 프로젝트 3 전용으로 새로 만든 저장소(첫 커밋 `a1e4427` 2026-12-05)라서 루트를 그대로 씁니다.
>
> 튜터 원본 저장소(`waffle-mpx-lyrical`)의 파일은 넣지 않았습니다. 실행할 때는 그 저장소(Pi 쪽 커밋 `da12a58` 기준)에 이 코드를 같은 경로로 복사합니다.

## 4. 장비 · 환경

| 구분 | 내용 |
|---|---|
| 로봇 | TurtleBot3 Waffle(MPX) + OpenManipulator-X(관절 4 + 그리퍼), R6 설정(튜터 `project3_cameras:=true`, 바닥 집기용 관절 범위) |
| 센서 | 손목 RealSense D435(컬러 640×360 + 깊이 424×240 → 컬러에 정렬, 30 fps), LiDAR(`/scan` 약 10 Hz) |
| 컴퓨터 | Raspberry Pi(로봇 · ROS 2 노드 · search_spin) + PC(미션 실행기 · YOLO 노드 · 감시) |
| 소프트웨어 | ROS 2 **Lyrical**(`/opt/ros/lyrical`), `rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID` = 로봇 번호(로봇 23 → 23) |
| 펌웨어 | OpenCR 공식 `turtlebot3_manipulation.opencr` V230127R1, 수정 없음 → [firmware/README.md](firmware/README.md) |
| 원칙 | **PC는 `/cmd_vel`·`/robot_task`를 발행하지 않습니다.** 바퀴는 Pi의 `pi_exec_cont.py`만 움직입니다. teleop은 같이 켜지 않습니다. |

## 5. 설치 (로봇마다 처음 한 번)

근거: [`ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md`](ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md) §0~2.

```bash
# PC: 경로·로봇 지정
export R=<이 저장소 clone 경로>/ros2_ws/src
export P3_PI=<user>@<host>.local
export ROBOT_DOMAIN=<로봇 번호>

# 1) Pi 드라이버 5파일 패치 (오른쪽 바퀴 부호, 관절 profile, write 왕복 줄이기, enforce_command_limits=false)
scp $R/patches/pi_base_waffle_mpx_5files.diff $P3_PI:
ssh $P3_PI 'cd ~/waffle-mpx-lyrical && git log -1 --format=%h && git status --short \
  && git apply --check ~/pi_base_waffle_mpx_5files.diff && git apply ~/pi_base_waffle_mpx_5files.diff \
  && sha256sum turtlebot3_manipulation_hardware/src/opencr.cpp'

# 2) Pi에서 드라이버 빌드
cd ~/waffle-mpx-lyrical && source /opt/ros/lyrical/setup.bash \
  && colcon build --packages-select turtlebot3_manipulation_hardware turtlebot3_manipulation_bringup turtlebot3_manipulation_description

# 3) PC: 팀원 Pi 준비 (펴기 묶음 · 집기 런타임 · 경로 맞춤)
P3_PI=$P3_PI ROBOT_DOMAIN=$ROBOT_DOMAIN R=$R bash $R/lessons/13-react/team_pi_setup/team_pi_setup.sh

# 4) 미션 수거함 태그 표 설치 (로봇 23은 12-11 완료)
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/install_mission_tags_to_pi.sh
```

설치 후 확인할 것:
- 바퀴 방향: 바퀴를 띄운 채 `python3 search_spin.py --move 0.10`, `--turn 30`을 실행해 방향을 봅니다.
- 팔 영점: Pi의 `~/arm_poses.json`은 **반드시 자기 로봇에서 잰 값**이어야 합니다. 로봇 23 값(`_j1_front` .7563, offsets .0245/.6243/.0276)을 복사하면 안 됩니다. → [`ros2_ws/src/README_ARM_POSES.md`](ros2_ws/src/README_ARM_POSES.md)
- 펌웨어 복구가 필요할 때만: [firmware/README.md](firmware/README.md)

## 6. 실행 (매번, 실행 순서대로)

근거: [`MISSION_RUN_V2_COMMANDS_20261211.md`](ros2_ws/src/lessons/13-react/MISSION_RUN_V2_COMMANDS_20261211.md), [`AUTO_TEACH_COMMANDS_TEAM.md`](ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md).

0. **배치**: 수거함 3개와 로봇을 [docs/01_mission_map.md §2](docs/01_mission_map.md) 배치표대로 놓습니다. 수거함의 열린 면과 태그는 경기장 안쪽을 보게 합니다.

```bash
# 1) PC: 다른 로봇과 섞이지 않는지 확인
source $R/tools/lyrical_env.bash; ROS_DOMAIN_ID=$ROBOT_DOMAIN ros2 node list

# 2) Pi T1 (launch 꺼짐, 팔 접힘 상태): 디스크 확인(≥1000 MB) 후 팔 펴기
df -m / | tail -1
bash ~/p3_capture_runtime_v13l/unfold_only.sh

# 3) Pi T1: 집기 launch (640x360). 화면에 "[카메라] 640x360 fx 454.4 배율 0.750"이 나와야 함
bash ~/p3_demo_search/start_pick_demo_360.sh

# 4) PC T3: 팔 감시 (경고 표시만, 자동 판정 아님)
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && \
  ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml python3 arm_watch.py

# 5) PC T5: YOLO 물품 확인 노드 (없으면 search_spin이 시작을 거부 → 종료 2)
ROS_DOMAIN_ID=23 bash ~/waffle-mpx-lyrical/lessons/13-react/yolo_item/run_node.sh

# 6) PC T4: 미션 — 먼저 dry(명령·판정만 출력), 확인 후 --run
cd ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2
python3 mission_run.py --items coke250,pokeball_soda220_label,chocoemong190_choco --first-view
python3 mission_run.py --items coke250,pokeball_soda220_label,chocoemong190_choco --first-view --run
#   누운 물품은 이름 뒤에 :lying  (예: coke250:lying)
#   물품 사이마다 화면 확인 후 Enter(계속) / q(정지)

# 6') 평가 회차: 말로 지시 (LLM 대화, 이슈 #9) — 탭 4개(+bag 탭), 4번 탭이 LLM 대화
P3_BAG_SPLIT=0 bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh bag
#   4번 탭 예) 콜라 세워져 있고, 포켓볼 페트 누워 있고, 초코에몽 세워져 있고 다 치워
#   빈칸(자세 · 라벨 · 맛)은 되묻는다. '취소'면 안 함. 끝내기: q 또는 Ctrl+D
```

- `mission_run.py`는 기본이 dry이고, `--run`일 때만 로봇을 움직입니다. 시작할 때와 물품마다 Pi 파일 11개의 SHA를 승인값과 대조하고, 다르면 시작하지 않습니다(종료 2).
- LLM 대화는 행동 하나만 고르고 실행은 같은 `mission_run.main`이 합니다. 대화 · LLM 출력 · 종료 코드는 PC `artifacts/llm_mission/<시각>/talk.jsonl`에 남습니다.
- 미션 기록은 PC `artifacts/mission_run_v2/<YYYYmmddTHHMMSS>/mission.jsonl`에, 물품별 Pi 보고서는 `~/p3_demo_search/reports/pick_<RUN>.json`에 남습니다.
- 사진은 Pi `~/p3_demo_search/photos/launch_*/`에 저장됩니다. PC로 가져올 때는 `demo_nav_pick_test_20261207/pi/pull_photos.sh`를 씁니다.

## 7. 안전 정지 · 초기화 · 종료

| 상황 | 명령 / 절차 |
|---|---|
| 실행 중 즉시 정지 | 실행 중인 터미널에서 **Ctrl+C**. 바퀴는 멈추고 팔은 그 자리에서 토크를 유지합니다. SIGHUP·SIGTERM도 같은 정지 경로를 탑니다. |
| 자동 정지(코드) | Pi `pi_exec_cont`: 앞(후진 시 뒤) ±20°에 0.30 m 안 물체가 있으면 정지합니다. 명령 lease(twist 0.6 s, 주행 8 s)가 끝나면 정지하고, `/scan`이 1 s 넘게 끊겨도 정지합니다. |
| 팔이 운반·들기 자세에 남았을 때 | `source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py --home` |
| 종료 코드 4 · 9 · 11~13 | 물품을 든 채일 수 있습니다. **팔 아래를 받치고** 사람이 확인합니다([종료 코드 표](docs/01_mission_map.md#5-판정-성공--실패--미확인)). |
| 물품 · 수거함 초기화 | 넣은 물품은 사람이 꺼냅니다. 배치표대로 다시 놓고 **새 회차 ID**로 시작합니다. |
| 끄기 | 팔뚝·손목 받치기 → T1 launch Ctrl+C → `sudo poweroff` → 받친 채 전원 끄기 → 팔 내려놓기. 자동 접기·자동 Pi 종료는 없습니다. |
| 자동 교사 정지 | `touch ~/p3_demo_search/auto_teach/STOP` (다시 쓸 때 `rm`) |

## 8. 제출 정보

- 최종 시연 커밋: `65abc3b`(2026-12-13 23:57, 23:59 이전 `main`의 마지막 커밋). 확인: `git log -1 --format='%H %ad' --before='2026-12-13 23:59' origin/main`.
- 시연 영상 · 로그 링크: 회차마다 [docs/results/rounds/](docs/results/rounds/)`<회차 ID>/links.md`에 있고, 영상 · bag 본체는 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)에 있다. 재현용 bag 목록은 [docs/results/bags/](docs/results/bags/)에 있다.
- 보안: 비밀번호 · API 키 · 토큰 · 개인정보는 코드 · 영상 · 로그 · 스크린샷에 넣지 않습니다.
