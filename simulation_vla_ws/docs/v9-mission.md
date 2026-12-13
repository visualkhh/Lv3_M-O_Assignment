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
| 모드 고정 | 지시문의 물품·자세 모드만 고름 (12-10 `74bb54b`) | `ros_student.py` |
| 깊이·Pi 입력 처리 | v9는 쓰지 않으므로 영향 없음 | `ros_student.py` |
| YOLO-seg 검출(`--detector`) | 크기·색 규칙이 눕힌 종이팩을 PET로 봄 (12-10 15:05). v9 지시문의 물품·자세를 YOLO가 정함 | `mission.py`, `precise_dock.py` |
| `unmapped_cloud` 13 cm 원판 | 세운 PET 앞 Nav2 100 s 정지, 집은 뒤 회전 때 갇힘 (12-10, 12-11) | Nav2 런치가 자동으로 띄움 |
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
  - 수거함 AprilTag 보정(`mission.py look_bin_tag`, `run`·`patrol` 기본 켬, `--no-bin-tag`로 끔): 물품을 들고 수거함 앞(pre)에 서면 손목 카메라를 그 수거함 태그(tag36h11 30 캔, 31 PET, 32 종이팩, 안쪽 뒷벽) 쪽으로 돌려 읽는다. 자기 태그가 보이면 그 위치로, 옆 수거함 태그만 보이면 그 수거함이 도면에서 벗어난 만큼 옮겨서 투입 자세를 다시 계산한다. 새 pre가 8 cm·10° 넘게 다르면 Nav2로 다시 간다. 80 cm 넘게 다르면 안 쓴다. 그전에는 태그를 출발 조사(`patrol`은 기본 꺼짐)와 넣은 뒤 확인에만 썼고, 12-10에 실물 수거함이 도면과 54-60 cm 달랐다. 기록: `mission.jsonl`의 `bin-tag` 행, 물품 폴더의 `bin-tag-*.jpg`.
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
