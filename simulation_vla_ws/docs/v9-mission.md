# v9 미션 주행 (순찰)

브랜치 `feature/simulation-vla-v9-mission`. 실물 성공률이 가장 높았던 학생 v9로 순찰 미션을 다시 돌리기 위한 정리다.

## 왜 v9인가

| 버전 | 시뮬 | 실물(회고 7.5절 집계) | 눕힌 캔 |
|---|---|---|---|
| v8 | 40/60 | 10/22 (45 %) | 1/2 |
| **v9** | **57/60** | **11/23 (48 %)** | **5/7** |
| v11 | 평가 없음 | 12(+5?)/38 (32 %) | 0/7 |
| v12 | 43/53 | 7/26 (27 %) | 1/7 |

- v9는 손목 RGB만 쓴다. 깊이와 Pi 카메라를 더한 v11·v12가 실물에서 더 나빴다.
- 95 % 구간은 v6~v12가 모두 겹친다. "확실히 낫다"가 아니라 "가장 좋았던 경향"이다.

## v10 이후 실물에서 얻은 것 중 v9 실행에 들어간 것

`ros_student.py`와 `mission.py`의 기본값이라 `--student v9`에도 그대로 걸린다. 따로 켤 것은 없다.

| 수정 | 실물 근거 | 위치 |
|---|---|---|
| `--segment 0.05` | 0.2 s에서 하강 중 joint2가 0.11-0.12 rad 처짐 → 0.03 rad (12-10) | `ros_student.py` |
| `--hold-arm-driving` | 주행 중 joint2 0.15 rad 처짐 (12-10 140738) | `ros_student.py` |
| `--min-turn` | 실물 차체는 0.02 rad/s 아래로 돌지 않음 (12-10) | `ros_student.py` |
| `--end-empty`, `--end-after-grip` | 허공 닫기 뒤 40 s 동작, 잡은 뒤 40 s 흔들림 (12-10) | `ros_student.py` |
| 모드 고정 | v11부터 적용(12-10 `74bb54b`). v9 정책 코드에는 없음. v9는 모드를 스스로 고르지만 지시문을 따른다([v09](versions/v09.md)의 지시문 바꿔 넣기) | `train_v11.py` |
| 깊이·Pi 입력 처리 | v9는 쓰지 않으므로 영향 없음 | `ros_student.py` |
| YOLO-seg 검출(`--detector`) | 크기·색 규칙이 눕힌 종이팩을 PET로 봄 (12-10 15:05). v9 지시문의 물품·자세를 YOLO가 정함 | `mission.py`, `precise_dock.py` |
| `unmapped_cloud` 원판 (12-13부터 6 cm) | 세운 PET 앞 Nav2 100 s 정지, 집은 뒤 회전 때 갇힘 (12-10, 12-11). 13 cm였을 때는 AMCL이 7 cm 넘게 틀어지면 벽도 함께 부풀었다 줄었다 해서(patrol-1213-212456) 사용자 결정으로 6 cm로 줄임. 6 cm는 12-11에 세운 PET 옆 회전에서 2분 갇힌 적이 있음 | Nav2 런치가 자동으로 띄움. Nav2를 다시 띄워야 적용 |
| 후진 검사, 회전 막힘 정지점 이동 | 수거함 후진 `Blocked`, 둘러보기 290°에서 끊김 (12-10) | `mission.py`, `patrol.py` |
| 잡은 물품 들고 주행 | 12-11 `56bd929` | `mission.py` |
| `START_WAIT` 30 s | 브링업 직후 와이파이 핑 1-1.7 s, 순찰 3회가 시작 대기에서 멈춤 (12-11) | `mission.py` |
| 집을 물품은 라이다 보호 제외 | 세운 PET 17.3 cm가 라이다 평면 13.2 cm보다 높음 (12-10) | `drive_guard.py` |

## v9에 그대로 두는 것

- 인계 거리 20 cm(`V9_SHORT`). v9는 도킹 자세 10-25 cm 앞에서 배웠다. v12에서 "학습한 거리보다 멀면 팔을 안 내린다"가 확인됐으므로 바꾸지 않는다.
- 울타리: 전진 = 인계 + 10 cm, 회전 ±20°, 한도에서 10 s 안 내리면 중단. v12 눕힘의 8°는 v12가 5 cm 앞에서 인계받을 때 값이라 v9에는 쓰지 않는다.
- 이번 브랜치에서 바꾼 코드
  - `mission.py patrol --student` 기본값 v11 → v9.
  - `precise_dock.py --rough-side` (기본 5 cm): 재관찰에서 몇 cm 옆으로 틀어졌을 때 제자리에서 옆으로 돌아(최대 약 90°) 몇 cm 가고 다시 도는 보정을 하지 않는다. 도킹 방향으로 돌아 곧게 가고, 옆 오차는 그대로 둔다. 남긴 오차는 로그에 `옆 +NN mm는 그대로 두고`로 찍힌다. 5 cm보다 크면 예전처럼 맞춘다. `--rough-side 0`이면 예전 동작이다. v9가 받는 옆 오차는 회전 한도 ±20° 안에서 학생이 맞춘다.
  - 수거함 AprilTag는 두 번 읽는다(사용자 12-13).
    1. 출발할 때: 순찰도 `--survey`가 기본이 됐다(`--no-survey`로 끔). 아무것도 안 든 채로 조사 위치에서 세 태그(30 캔, 31 PET, 32 종이팩, 안쪽 뒷벽)를 읽는다. 팔을 멈추고 1초 기다린 뒤 최대 3장을 찍는다.
    2. 넣은 뒤: 완료 확인 사진에서 읽은 태그로 그 수거함 위치를 갱신한다(`bin-update`, source `tag-after`). 다음 같은 종류 물품은 그 위치로 간다.
    - 넣기 전 태그 보기(`look_bin_tag`)는 위치가 태그에서 오지 않은 수거함(조사에서 못 본 것)에만 한다. 들고 있는 물품이 화면 오른쪽을 가리므로 태그를 왼쪽(폭의 27 %)에 두는 팔 각도를 고르고, 좌우 7°씩 더 본다. patrol-1213-204721에서 화면 가운데를 겨냥했다가 태그가 들고 있는 캔 바로 옆에 와서 읽지 못했다.
  - 수거함 접근 실패 처리(patrol-1213-204721: Nav2가 "성공"이라면서 종이팩 수거함 앞 20.5 cm 전에 두 번 멈췄고, 순찰이 종이팩을 든 채 다시 찾기로 넘어감).
    - Nav2가 성공으로 끝났는데 35 cm·30° 안이면 남은 거리는 코드 주행(라이다 보호)으로 간다. NavFn은 목표 자리가 막히면 가장 가까운 칸까지 계획하고 성공을 낸다.
    - 투입 위치까지 못 가면(라이다 막힘, 시간 초과) 넣지 않고 물러난다.
    - 끝내 못 넣으면 묻는다(Enter=다시 한 번, q=끝). `--auto`이거나 두 번째도 실패하면 미션을 멈추고 결과에 "집었지만 수거함에 못 넣음 (들고 있음)"으로 남긴다. 든 채로 다른 물품을 찾지 않는다.
  - 회전 속도 낮춤(사용자 12-13 요청): Nav2 회전 0.5 → 0.3 rad/s(MPPI `wz_max`, 회전 shim, velocity smoother; `MISSION_WZ`), 복구 회전 0.4-1.0 → 0.1-0.3 rad/s(`SPIN_WZ`), 코드 주행의 제자리 회전 0.35 → 0.25 rad/s(`precise_dock.TURN_W`: 정밀 접근, 둘러보기, 수거함 투입). 전진은 그대로(Nav2 0.20 m/s, 코드 0.05 m/s). VLA 자신의 한도(0.08 m/s, 0.5 rad/s)는 v9가 배운 동작이라 두었다.
  - `tools/real_combo.sh --student v9`: 경기장·Nav2 없이 YOLO 정밀 접근(20 cm 인계) + v9 집기. 물품은 로봇 정면 약 45 cm.
  - `tools/real_v9.sh` 손 배치 시험에 미션과 같은 울타리(전진 35 cm, 회전 ±20°, 무하강 10 s 정지). `STUDENT_ARGS=`로 끈다.

## 실행 순서

0. 확인
   - 로봇 배터리, 그리퍼 열림, 바닥 물품 배치.
   - PC에서 GPU를 쓰는 다른 작업이 없는지(`nvidia-smi`). 8 GB에 Isaac과 학생이 같이 올라가지 않는다.
1. Pi 브링업(Pi 터미널)

   ```bash
   ROS_DOMAIN_ID=51 FASTDDS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_peer.xml ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware project3_cameras:=true opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 gripper_current:=50
   ```

   - Pi 카메라 노드는 브링업이 띄운다. 따로 또 띄우면 `Device or resource busy`가 난다.
2. 와이파이 확인: `ping sikpi.local`(이름이 안 되면 Pi IP) 평균이 50 ms 아래인지 본다. 브링업 직후 1-2분은 튀므로 기다린다.
3. 로봇을 출발 테이프(550, 550) mm, +X 방향에 정확히 놓는다. AMCL 초기 위치가 7.5° 어긋나면 costmap 벽이 부푼다.
4. PC 터미널 A: `tools/real_mission.sh nav2` (터미널에 `Aborting bringup`이 없어야 한다)
5. PC 터미널 B
   - 처음: `tools/real_mission.sh patrol --detector --look-only` 로 둘러보기와 검출만 본다.
   - 본 시험: `tools/real_mission.sh patrol --detector` (`--student v9`가 기본). 새 물품이 보이면 Enter=지금 집기, s=건너뛰기, q=끝.
6. 결과: `~/waffle_mpx/learning_runs/patrol-<시각>/` (`summary.json`, `mission.jsonl`, 물품별 `dock-*`, `trace`).

## 지난 v9 순찰에서 본 것 (12-11 patrol-1211-153626)

- 눕힌 캔 1개를 집어 수거함에 넣었다(정밀 접근 20 cm 인계 → v9 집기 → 투입 완료).
- 상자 옆 눕힌 캔·PET 2개는 정밀 접근이 두 번씩 실패(code 1)해 VLA까지 가지 못했다. VLA 실패가 아니다. 상자·벽 가까이 놓으면 접근 단계에서 막힐 수 있다.
- 세운 종이팩은 두 번째 정밀 접근에서 인계까지 갔고, 그 뒤 순찰을 끝냈다.

## OpenCR 부저 (12-13)

- 소리는 하나만 쓴다. 6번 "비릭~"이고, C5 50 ms 다음에 G5 100 ms로 짧고 낮게 울린다.
- 울리는 때:
  - VLA가 팔을 넘겨받을 때 (`ros_student.py`, `--execute`일 때만)
  - 수거함 태그를 읽어 위치로 쓸 때 (시작 조사, 넣기 전), 넣고 완료 판정이 됐을 때 (`mission.py`)
  - 정밀 접근에서 물체 판별이 확실할 때 (`precise_dock.py`)
- 기본 펌웨어 소리 중 2번(1000 Hz 삑×4)은 배터리 부족 경고와 같아서 문제가 생긴 것처럼 들렸다. 그래서 쓰지 않는다.
- 통로: `/opencr/sound` (`std_msgs/UInt8`, 펌웨어 멜로디 번호). 기본 펌웨어는 0-3번만 울리고 나머지 번호는 무시한다.
- 하드웨어 플러그인(`turtlebot3_manipulation_hardware`)
  - `tools/opencr_sound.patch`로 이 토픽 구독을 붙였다. 받은 번호는 다음 `write()` 주기에 OpenCR 주소 50에 쓴다.
  - Pi에 적용하는 방법:

    ```bash
    scp tools/opencr_sound.patch tools/apply_opencr_sound.sh sikpi:/tmp/
    ssh sikpi bash /tmp/apply_opencr_sound.sh
    ```

- OpenCR 펌웨어 (`tools/opencr_firmware/`)
  - 11-26에 구운 스케치(`TurtleBot3_ROS2`, `Waffle_OpenManipulator`, OpenCR 코어 1.5.3)에 6번 멜로디만 더했다 (`turtlebot3_sensor_ok.patch`).
  - 빌드: `ARDUINO_CLI=<arduino-cli> tools/opencr_firmware/build.sh <out>`
  - Pi에서 `.opencr` 만들기: `~/opencr_update/opencr_ld_shell_arm make <out>/opencr_firmware.ino.bin opencr_ok V<날짜>`
  - 굽기: 브링업을 끄고 `bash flash_on_pi.sh opencr_ok.opencr`. 원래대로 되돌릴 때는 `~/opencr_update/turtlebot3_manipulation.opencr`를 굽는다.
  - 12-13에 구웠다 (V261213, CRC 일치).
  - 주의: 굽는 동안 OpenCR이 재부팅되면서 다이나믹셀 토크가 풀리고, 팔이 뒤로 처진다. 12-13에는 joint2가 -2.07 rad까지 처져서 다음 브링업에서 `arm_controller`가 범위 밖 오류로 꺼졌다. 굽기 전에 팔을 받쳐 두고, 구운 뒤에는 팔을 접힌 자세로 올린 다음 브링업을 켠다.

## 12-13 밤 실기에서 고친 것

![수거함 태그 조사 자리](survey_stops.png)

- 수거함 태그 조사: 수거함마다 정면 0.8-1.1 m에서 한 번씩 보고(그림의 실선), 못 보면 10 cm 이상 옮긴 자리(점선)에서 두 번 더 봄. 조사 자리는 벽에서 15 cm 띄우고, 캔 수거함은 I1 칸막이 끝을 시선에서 10 cm 비켜 대각선으로 봄. Nav2 전역 비용지도에서 90 이상인 자리는 다음 후보로 바꿈(수거2 물품 옆에서 맴돈 일, patrol-1213-231046). 자리를 옮길 때는 팔을 접음.
- 수거함 넣기: 넣기 직전에 항상 수거함 앞에서 태그를 다시 읽음. 조사 때 읽은 위치에는 그때의 AMCL 오차가 들어 있어 PET를 옆벽 밖에 떨어뜨림(patrol-1213-230308). 투입 위치까지 못 가면 선 자리에서 팔을 최대 36 cm까지 IK로 뻗어 넣음. 태그로 찾은 수거함 위치를 라이다 보호 지도에 더함(종이팩 수거함이 도면보다 15 cm 옆이라 옆벽에 막힘, patrol-1213-231046). 완료 판정은 수거함 바닥에서 3.5 cm 위 점으로 셈(1.5 cm는 빈 수거함 바닥판을 물품으로 봄).
- 물품 찾기: 멀리 탐지한 물품은 55 cm까지 다가가서 다시 봄(70 cm일 때는 10-12 cm씩만 다가감). 탐지기가 이름 붙인 물품은 벽에 붙어 있어도 후보로 둠(`patrol.WALL_GAP_DET`). 벽을 따라 누운 물품은 벽을 보고 서서 닫은 그리퍼로 윗면을 누른 채 15 cm 후진해 끌어낸 뒤 집음(`patrol.scrape_plan`, 실기 미검증).
- 정밀 접근: 도킹 이동 허용 0.75 m(이전 0.45). 판별이 불확실해도 그 종류 물품이 하나뿐이면 진행. 확인·보정 주행이 라이다 보호에 막히면 선 자리에서 다시 보고, 인계 주행이 10 cm 안쪽에서 막히면 거기서 VLA에 넘김. `--strict`로 이전 동작.
- 엔터를 기다리는 질문마다 PC에서 두 음 알림(`learning/pc_chime.py`, `PROJECT3_CHIME=0`으로 끔).
- 같은 코드의 스냅샷: main `submission_20261213_v9_mission/`.
