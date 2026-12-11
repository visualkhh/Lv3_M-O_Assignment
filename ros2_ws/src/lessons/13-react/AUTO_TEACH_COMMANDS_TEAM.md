# 자동 집기 교사 — 팀원용 명령서 (12-11)

자동 교사는 로봇이 물품 하나를 찾아 집고, 그 자리에 내려놓은 뒤 물러나 돌기를 반복합니다. 그 과정을 VLA 학습 자료(교사 자료)로 모읍니다.
- 담당: 캔(`coke250`)은 팀 정책 담당이 맡고, 나머지 두 종류는 팀원이 하나씩 맡습니다(아래 §4 표의 `--item`).
- 원본 명령서: `AUTO_TEACH_COMMANDS_20261210.md`(같은 폴더). 둘이 다르면 원본이 맞습니다. 이 문서는 경로와 팀원 로봇 설정만 바꿔 적었습니다.
- **다른 로봇에서 처음부터 깔아 본 적은 없습니다.** 모든 값은 로봇 23(pa23)에서 확인했습니다. 처음 한 번은 사람이 붙어서 봅니다.

## 0. 변수 (PC 터미널마다 먼저)
```bash
export R=<clone한 디렉토리>/Lv3_M-O_Assignment/ros2_ws/src   # 예: ~/git/Lv3_M-O_Assignment/ros2_ws/src
export P3_PI=<pi 사용자>@<pi 호스트>.local                     # 예: pa23@pa23.local
export ROBOT_DOMAIN=<내 로봇 ROS_DOMAIN_ID>                    # 로봇마다 다르게(같은 방 로봇끼리 겹치면 서로 명령이 섞임)
```
- 저장소 받기: `git clone https://github.com/visualkhh/Lv3_M-O_Assignment.git` 뒤 `git checkout main && git pull`. 이후에는 `git pull`만.
- 아래 PC 명령은 모두 `$R` 기준입니다. Pi 쪽 폴더(`~/p3_...`)는 Pi 홈 기준입니다.

## 1. 처음 한 번: PC 준비
- Ubuntu, ROS 2 Lyrical, CycloneDDS.
- ROS 환경 `$R/tools/lyrical_env.bash`(수업 기본 저장소 것과 같음)와 CycloneDDS 받기 버퍼 설정 `$R/tools/cyclonedds_rx.xml`(16 MB)은 저장소에 들어 있습니다. 아래 명령이 상대 경로로 부릅니다.
- YOLO용 파이썬 `~/yolo-venv`(ultralytics 8.4.189·torch, CPU로 충분). 저장소에 없으니 각자 만듭니다.
  - 가중치는 저장소의 `$R/artifacts/yolo_item_v1/train/weights/best.pt`(SHA 826d588a)를 씁니다.
- PC→Pi ssh 키 로그인(비밀번호 없이)이 되어야 합니다(설치·자료 받기가 ssh·rsync).

## 2. 처음 한 번: Pi에 복사할 것 (PC에서 실행)
전제: 수업 기본 Pi 이미지(Pi `~/waffle-mpx-lyrical` = 수업 저장소 커밋 `da12a58`), OpenCR 펌웨어는 공식 그대로(로봇 23도 펌웨어는 안 바꿈). 자세한 이유는 `$R/lessons/13-react/team_repo_20261210b/CLONE_SETUP.md`.

**2-0. Pi 기본 드라이버 수정 5개 (먼저, 한 번)** — 로봇 23 Pi의 `~/waffle-mpx-lyrical`에 들어 있는 수정 전부입니다(오른쪽 바퀴 부호 교정 `opencr.cpp` 포함). 아래 overlay 빌드가 `opencr.cpp` SHA `850187eb…`를 요구해서, 이 수정이 없으면 빌드가 `STOP: opencr.cpp SHA differs`로 멈춥니다. (예전 `patches/turtlebot3_manipulation_hardware.diff`는 이 중 2개만 들어 있습니다.)
```bash
scp $R/patches/pi_base_waffle_mpx_5files.diff $P3_PI:
ssh $P3_PI 'cd ~/waffle-mpx-lyrical && git log -1 --format=%h && git status --short && git apply --check ~/pi_base_waffle_mpx_5files.diff && git apply ~/pi_base_waffle_mpx_5files.diff && sha256sum turtlebot3_manipulation_hardware/src/opencr.cpp'
```
- 커밋이 `da12a58`이 아니거나 `git status`에 이미 바뀐 파일이 보이면 멈추고 캔 담당에게 묻습니다. `git apply --check`가 실패해도 멈춥니다.
- 마지막 줄이 `850187eb73bcc061…`이면 됩니다. 그다음 Pi에서 `cd ~/waffle-mpx-lyrical && source /opt/ros/lyrical/setup.bash && colcon build --packages-select turtlebot3_manipulation_hardware turtlebot3_manipulation_bringup turtlebot3_manipulation_description`.
- **바퀴 방향 확인(3-2 launch 뒤 처음 한 번, Lv3 순서).** 부호가 그 로봇에 안 맞으면 바닥에서 `--move`가 제자리 회전이 되고, `--move`는 앞 띠만 검사해서 옆 사람·물체에 닿을 수 있습니다. 그래서 바퀴를 띄우고 먼저 봅니다.
  1. 차체 밑을 받쳐 **바퀴를 바닥에서 띄웁니다.** 팔은 접힘이거나 받친 상태로 둡니다.
  2. Pi에서 `source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && python3 search_spin.py --move 0.10` → **두 바퀴가 모두 앞으로** 도는지 눈으로 봅니다. 이어서 `python3 search_spin.py --turn 30` → **왼쪽 바퀴는 뒤로, 오른쪽 바퀴는 앞으로** 도는지 봅니다. (띄운 상태라 라이다가 회전을 못 봐서 종료 15로 끝날 수 있습니다. 바퀴 방향만 보면 됩니다.)
  3. 맞을 때만 바닥에 내려 둘레를 비우고 같은 두 명령으로 한 번 더 봅니다: 앞으로 10 cm 곧게, 왼쪽(위에서 봐서 반시계)으로 30°.
  - 틀리면 바로 Ctrl+C 하고 캔 담당에게 묻습니다. `opencr.cpp`의 부호 줄은 고치지 않습니다.
- diff에 들어 있는 yaml(`enforce_command_limits` 등)과 관절 한계 설정은 **로봇 23 기준**입니다.


**2-1. 사본 복사·빌드·설치 (스크립트 하나, PC에서)** — 2-0 뒤, launch가 꺼진 상태에서.
```bash
P3_PI=$P3_PI ROBOT_DOMAIN=$ROBOT_DOMAIN R=$R bash $R/lessons/13-react/team_pi_setup/team_pi_setup.sh
```
하는 일(하나라도 실패하면 "멈춤:"과 이유를 보이고 멈춥니다. 고친 뒤 다시 돌리면 이미 된 단계는 건너뜁니다):
1. Pi 확인: 로봇 23 Pi(홈 `/home/pa23`)면 거부, launch 실행 중이면 거부, `~/arm_poses.json`(내 영점)이 있어야 함(내용을 화면에 보여 줌). **영점이 로봇 23 값과 똑같으면 멈춤** — 직접 재서 같게 나온 경우에만 `~/zero_check.json`(`{"robot": "r<번호>", "measured_on_this_robot": true, "date": "YYYY-MM-DD"}`)을 Pi 홈에 두고 다시. 2-0 colcon build가 되어 있어야 함.
2. 복사: `~/p3_r6_frames_v3_20261203`(R6 관절 한계 overlay 원본), `~/p3_capture_overlay_v2t/src`(새 드라이버 원본), `~/p3_capture_runtime_v13l`, `~/p3_demo_search`(launch 4개 빼고), **`~/p3_capture_release_v13m`(펴기 smooth_arm_move가 쓰는 모듈·SDK 검토 기록)**, R6 메시 16개(13개는 Pi 수업 저장소에서, `project3_*` 3개는 이 저장소 `team_pi_setup/meshes`에서, SHA 대조).
3. 로봇 23 경로 맞춤(`pi_home_fix.py`, 원본은 `*_r23.*`로 남김):
   - 펴기 SDK 검토 기록의 경로 `/home/pa23` → 내 Pi 홈. SHA는 그대로라 내 Pi의 dynamixel_sdk 4파일이 수업 저장소 원본과 같아야 합니다.
   - `capture_env.bash`가 로봇 23에만 있는 옛 overlay v2를 불러 펴기가 바로 멈추던 것 → v2t로.
   - R6 빌드 기록: 로봇 23 `build_result.json`을 치우고, 보호 파일 목록을 내 Pi 기준으로(waffle 소스 5개는 로봇 23과 같아야 함 = 2-0 확인).
4. R6 overlay 빌드(`build_r6_overlay_inactive.py --execute`) → 5. v2t 드라이버 빌드(`p0p4_overlay_build_v2t.sh`, 로그에 STOP·FAILED·not found 0).
6. 사본(12-10 19:30) 뒤 바뀐 파일 덮어쓰기(`unfold_only.sh`·`pi_exec_cont.py`·`smooth_arm_move.py`) + 설치 스크립트(search_spin·auto_teach 등 복사, import·표 SHA 확인, launch를 내 Pi 경로로 다시 만듦). 끝에 `Pi SHA:` 목록의 `search_spin.py`가 PC `$R/lessons/13-react/demo_nav_pick_test_20261207/pi/search_spin.py`와 같아야 합니다.
7. ROS 도메인을 `ROBOT_DOMAIN`으로(`capture_env.bash`·`capture_env_v2t.bash`).
8. 확인: 펴기 도구 import·SDK 검토·Drive Mode 근거(포트는 안 엶) → `펴기 import·SDK·Drive Mode 근거: 됨`.
9. 끝 안내: 바퀴 방향 먼저 확인(2-0, 바퀴 띄우고), 그리퍼 A표는 로봇 23 실측, 첫 펴기는 받친 채.
- 다시 만든 보호 기록은 `~/p3_r6_frames_v3_20261203/protected_meta.json`(로봇 23 판 SHA·만든 시각·호스트)에 남습니다.

- PC에서 가짜 팀원 Pi 홈으로 1~8을 흉내 내 R6·v2t 빌드, launch 생성, search_spin·auto_teach import, 펴기 SDK 검토까지 통과했습니다. **실제 팀원 Pi에서 처음부터 돌려 본 적은 없습니다.** 멈추면 그 줄을 캔 담당에게 보내 주세요.
- 이 스크립트는 로봇을 움직이지 않습니다(포트·노드 안 씀). 펴기·launch는 §3에서 사람이 합니다.

- **로봇마다 꼭 바꿀 것(Pi):**
  - ROS 도메인: 2-1 스크립트 7단계가 바꿉니다. 스크립트를 다시 돌리면 다시 맞춥니다.
  - **팔 영점 = Pi의 `~/arm_poses.json`** (`_j1_front` + `_offsets`). launch·search_spin·펴기(smooth)·그리퍼 표가 모두 **이 파일**을 읽습니다. 수업 때 자기 로봇에서 잰 값이 들어 있어야 합니다.
    - **⚠ 저장소의 `ros2_ws/src/arm_poses.json`, `ros2_ws/src/lessons/13-react/arm_poses.json`, 스냅숏 안 `capture_profile.json`의 영점(`.7563 / .0245, .6243, .0276`)은 로봇 23 값입니다. 내 Pi에 절대 복사하지 않습니다**(같은 폴더 `README_ARM_POSES.md`). 아래 §2 복사 명령은 이 파일을 Pi로 보내지 않습니다. 로봇마다 모터 영점이 다르면 팔 자세가 틀어집니다(펴기·집기 각도가 어긋나 충돌 위험).
    - 먼저 확인합니다: `ssh $P3_PI cat ~/arm_poses.json` — 파일이 없거나 값이 로봇 23과 똑같으면(직접 재서 같게 나온 게 아니라면) 실행하지 말고 캔 담당에게 묻습니다.
    - 첫 펴기는 팔 아래를 손으로 받친 채 합니다.
  - **그리퍼 표(A표 `gripper_tip_table_v1.json` 8a361a05)는 로봇 23 실측입니다. 내 그리퍼는 대응이 다를 수 있어 잡음·빈손 판정이 틀릴 수 있습니다 → MEAS-GRIP 재측정 권장(캔 담당에게).**
  - 그리퍼 표, 카메라 처짐 보정(4.35°, search_spin 안), 펴기 Drive Mode 근거(`drive_mode_evidence.json`)도 로봇 23에서 잰 값입니다. `capture_profile.json`(launch가 요구하는 파일)의 영점은 원주 촬영에만 쓰여 집기·자동 교사에는 쓰이지 않습니다. 다른 로봇에서는 잡음 판정·바닥 거리 계산이 틀릴 수 있습니다.
- **바퀴 규칙:** PC에서 `/cmd_vel`을 직접 내지 않습니다. 바퀴는 Pi의 `pi_exec_cont`(search_spin·auto_teach가 `/robot_task`로 맡김)로만 움직입니다. 키보드 조종(teleop) 같은 PC 도구를 같이 켜지 않습니다.

## 3. 매번: 실행 순서 (터미널 5개)
### 3-0. 다른 로봇과 섞이지 않는지 (PC, 매번 처음)
```bash
source $R/tools/lyrical_env.bash 2>/dev/null; ROS_DOMAIN_ID=$ROBOT_DOMAIN ros2 node list
```
- 내 로봇 노드만 보여야 합니다(launch 전이면 비어 있어도 됨). **다른 로봇의 노드가 보이면 멈추고** 도메인 번호를 다시 정합니다.

### 3-1. 펴기 (Pi 터미널 1, launch 꺼진 상태, 팔 접힘)
```bash
df -m / | tail -1
bash ~/p3_capture_runtime_v13l/unfold_only.sh
```
- 넷째 칸(남은 MB)이 1000 이상이어야 합니다. stopped·hold가 나면 팔을 받치고 캔 담당에게 보고합니다.

### 3-2. 집기 launch (Pi 터미널 1, 켜 둠, D435 640×360)
```bash
bash ~/p3_demo_search/start_pick_demo_360.sh
```
- `[카메라] 640x360 fx 454.4 배율 0.750`이 보여야 합니다(fx는 카메라마다 조금 다를 수 있음). 480 launch(`start_pick_demo.sh`)는 쓰지 않습니다.

### 3-3. 팔 감시 (PC 터미널 3)
```bash
cd $R/lessons/13-react && source ../../tools/lyrical_env.bash 2>/dev/null; ROS_DOMAIN_ID=$ROBOT_DOMAIN RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$R/tools/cyclonedds_rx.xml python3 arm_watch.py
```

### 3-4. 회차 자료 받기 (PC 터미널 4, 켜 둠 — 없으면 로봇이 회차마다 멈춰 기다림)
```bash
python3 $R/lessons/13-react/demo_nav_pick_test_20261207/pi/auto_teach_pull.py
```
- `P3_PI`를 씁니다. 받는 곳은 `$R/artifacts/auto_teach_data/<세션>/ep_NNN/`입니다. 받아서 sha256이 맞으면 Pi RAM(`/dev/shm`)에서 지웁니다.

### 3-5. YOLO 물품 확인 노드 (PC 터미널 5, 켜 둠 — 항상 씀)
```bash
YOLO_DOMAIN=$ROBOT_DOMAIN CYCLONEDDS_URI=file://$R/tools/cyclonedds_rx.xml bash $R/lessons/13-react/yolo_item/run_node.sh
```
- `yolo_item_node 준비: best 826d588a τ 0.62 … ROS_DOMAIN_ID=<내 번호>`가 나오면 됩니다.
- **`YOLO_DOMAIN`을 꼭 줍니다.** 안 주면 23으로 떠서 로봇 23과 섞입니다.

### 3-6. 자동 교사 (Pi 터미널 2)
준비: 로봇 둘레 .6 m 안에 벽·물건이 없게 합니다(뒤 포함). 물품 **1개**를 정면 .45~.70 m에 세워 둡니다. 다른 물품은 바닥에 두지 않습니다. **어댑터 선이 차체를 당기지 않게** 사람이 관리합니다(당기면 바퀴가 미끄러져 누운 집기가 실패함).
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && ROS_LOG_DIR=/dev/shm/ros_log python3 auto_teach.py --episodes 30 --item <물품> --yolo; echo "종료 코드 $?"
```
| 담당 | `--item` | 세운 것 | 누운 것(세운 걸 못 찾으면 자동) |
|---|---|---|---|
| 캔 | `coke250` | 됨 | 됨(바퀴 미끄러지면 14) |
| 페트 | `pokeball_soda220_label`(라벨 있는 것) | 됨 | 사실상 안 됨 → **눕혀 두지 않음** |
| 종이팩 | `chocoemong190_choco` 또는 `chocoemong190_matcha` | 코드상 됨, 실물 근거 적음 → **얇은 면이 로봇 쪽** | 옆으로 선 채 누운 것(높이 5 cm) 됨. 넓은 면을 깔고 누운 것은 코드상 됨(명목, 실물 근거 없음) |
- 누운 페트(포켓볼)는 이 표대로 눕혀 두지 않습니다. 누운 포켓볼 잡기 실물 시험은 페트 담당이 따로 합니다: 이슈 visualkhh/Lv3_M-O_Assignment#4(후보 설정은 그 이슈 안내대로 자기 PC 사본에서만).
- 투명 페트(`pokeball_soda220_nolabel`)는 거리를 멀게 재는 문제가 있어 쓰지 않습니다.
- 회차마다: 찾기(제자리 한 바퀴, 방향 무작위) → 다가가 집기 → 들어 사진 → 내려놓기 → 뒤로 .25~.50 m → 제자리 ±30~180° 회전.
- 멈추는 경우: 잡기 실패 연속 2번, 근접 물체가 2분 안에 안 비킴, 막힘(5)·센서(4), 선 걸림·바퀴 미끄러짐(15 — 팔을 받치고 선·바퀴 확인 뒤 다시 시작) 등. 자세한 표는 원본 명령서 "멈추는 경우".
- 중간에 멈추려면 Ctrl+C 또는 `touch ~/p3_demo_search/auto_teach/STOP`(다음엔 `rm`).

### 3-7. 끝내기
1. 팔 아래를 손으로 받칩니다.
2. 터미널 1 launch를 Ctrl+C로 끕니다(팔 토크가 꺼짐).
3. 받친 채 팔을 접힘 자리로 내립니다.
4. 전원을 끕니다. 자동 접기는 없습니다.

## 4. 끝난 뒤: 기록 가져오기 (PC)
```bash
mkdir -p $R/artifacts/auto_teach && rsync -a $P3_PI:p3_demo_search/auto_teach/ $R/artifacts/auto_teach/sessions/ && rsync -a $P3_PI:p3_demo_search/reports/ $R/artifacts/auto_teach/reports/ && bash $R/lessons/13-react/demo_nav_pick_test_20261207/pi/pull_photos.sh
```

## 5. 무엇이 어디에 생기나
**학습 자료 본체는 위 §4가 아니라 실행 중에 3-4(`auto_teach_pull.py`)가 받습니다.** §4는 실행 기록과 남은 사진입니다.

| 위치(PC) | 만드는 것 | 내용 |
|---|---|---|
| `$R/artifacts/auto_teach_data/<세션>/ep_NNN/approach/` | 3-4 | **VLA 학습 자료.** 물품 찾기 회전부터 들기까지 2 Hz. `frames/NNNNNN.jpg`(컬러 640×360), `NNNNNN_depth.png`(깊이, 16비트 mm — 그냥 보면 검게 보임), `frames.jsonl`(한 줄에 한 장: 단계 search/approach/precise, 바퀴 명령 vx·wz, odom 위치, 관절 전부(팔 4·그리퍼·바퀴), 팔 목표, 라이다 72칸, 교사 값(목표 거리·방위), 센서 나이), `episode.json`(성공 여부·종료 코드·단계 표·최대 끊김 간격) |
| `…/ep_NNN/approach_lying/` | 3-4 | 누운 물품 회차의 같은 자료(지금 VLA 학습은 안 씀) |
| `…/ep_NNN/photos/` | 3-4 | 단계마다 사진(시작·의심·찾음·잡기·들기·끝 등): `.jpg`, `_depth.png`, `.json`(그때 관절·odom·카메라 K·후보 정보) |
| `…/ep_NNN/reports/` | 3-4 | 그 회차 search_spin 실행 기록 `pick_<run>.json`(단계별 결과·팔 전류·막힘 정보), 화면 글 `console_<run>.log` |
| `…/ep_NNN/row.json`·`manifest.json`·`PULLED.json` | 3-4 | 회차 결과 한 줄·파일 목록(sha256)·받은 기록 |
| `$R/artifacts/auto_teach/sessions/<세션>/` | §4 첫 rsync | `session.json`(인자·seed), `auto_teach.log`(자동 교사 화면 글), `episodes.jsonl`(회차별 결과·찾기 방향·뒤로/회전 값·종료 코드), `guard_map.json`(배운 주변 지형 칸), `summary.json`(끝 사유·잡음/실패 수) |
| `$R/artifacts/auto_teach/reports/` | §4 둘째 rsync | Pi `reports/`에 남은 모든 실행 기록: 펴기(`smooth_front_*.json`), 자동 교사 밖에서 돌린 search_spin 등. 자동 교사 회차 기록은 이미 회차 폴더로 옮겨져 여기엔 없음 |
| `$R/artifacts/demo_photos/launch_<시각>/` | `pull_photos.sh` | launch마다 생기는 사진 폴더(자동 교사 밖 실행의 사진). 자동 교사 사진은 회차 폴더로 가서 여기는 거의 비어 있음. PC에서 깊이를 보기 좋게 칠한 `_depth_color.jpg`도 만듦. 같은지 확인된 폴더는 Pi에서 지움 |

- 캔 담당에게 넘길 것(넘기는 방법은 팀이 정합니다):
  - `$R/artifacts/auto_teach_data/<세션>/` 전체와 `$R/artifacts/auto_teach/sessions/<세션>/`
  - **내 로봇 팔 영점 파일 `arm_poses.json`**: `scp $P3_PI:arm_poses.json .` 학습이 관절값을 이 영점으로 바꾸므로, 없으면 그 로봇 자료는 학습에 안 들어갑니다. (스냅숏의 `capture_profile.json`은 로봇 23 값이라 보내지 않아도 됩니다. 보낸다면 `arm_poses.json`과 영점이 같아야 하고, 다르면 그 로봇 자료는 빠집니다.)
  - **영점을 내 로봇에서 직접 쟀다는 확인** `zero_check.json`. 영점이 로봇 23 값과 똑같은 `arm_poses.json`은 이 파일이 없으면 학습에서 빠집니다. 직접 재서 맞춘 뒤 만듭니다.
    ```bash
    printf '{"robot": "r%s", "measured_on_this_robot": true, "date": "%s"}\n' "$ROBOT_DOMAIN" "$(date +%F)" > zero_check.json
    ```
  - 내 로봇 번호(`$ROBOT_DOMAIN`). 학습 쪽은 `artifacts/auto_teach_data_team/r<번호>/`에 둡니다.

## 6. 막히면
- `PC yolo_item_node 응답 없음 … 시작 안 함`(종료 2): 3-5가 안 떴거나 `YOLO_DOMAIN`과 Pi 도메인이 다릅니다.
- `중단: p3_capture_hardware 가 새 드라이버(v2t)가 아님`: 2절 overlay 빌드가 안 됐습니다.
- `표 SHA 불일치`: 그리퍼 표와 search_spin 판이 다릅니다. `git pull` 뒤 설치 스크립트를 다시 돌립니다.
- 회차가 안 넘어감(`PC로 옮기기 기다림`): 3-4를 켭니다.
