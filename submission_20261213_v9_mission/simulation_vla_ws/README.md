## 공통 장비와 회차 준비
물품은 표시 구역 안의 무작위 위치에 받침 없이 바닥에 놓습니다. 세운 자세와 누운 자세를 모두 사용합니다. 회차 생성기가 세 물품을 서로 다른 표시 구역에 배정하고, 구역 안 위치·세움 또는 눕힘·수평 방향을 무작위로 뽑습니다. 물품 전체가 205 × 205 mm 테이프 구역의 안쪽 경계 안에 들어오고 바닥에 닿도록 높이를 계산합니다. 로봇의 미션 입력에는 센서 관측을 사용하세요. 회차 JSON은 환경 설정과 사후 검증용입니다. 손목 D435와 R6 장착부·전용 URDF를 사용합니다. 기본 Pi 카메라는 선택이며 그 밖의 로봇 하드웨어 변경은 허용하지 않습니다. print/에 A1용 6개를 배치한 3MF 파일이 있습니다.

# 프로젝트 3 · 바닥 수거와 손목 D435
6개 팀과 튜터가 도면을 하나씩 제출하고, 7개 중 하나를 추첨합니다. 선정 도면으로 독립된 미로를 최소 2개 설치합니다. 미로마다 출발점·바닥 수거 구역·수거함을 갖춥니다. 배포 장면은 후보 도면 예시입니다. 2개 운영 시 A는 1·2·3팀, B는 4·5·6팀이 교대합니다. 추가 기둥 12개와 체결물을 확보해 3개를 독립 설치할 경우 A는 1·2팀, B는 3·4팀, C는 5·6팀이 교대합니다. 각 미로에서 한 팀씩 동시에 실험합니다.

| 한 경기장 | 긴 벽판 720 mm | 짧은 벽판 380 mm | 3030 기둥 |
|---|---:|---:|---:|
| 한 곳 | 10 | 4 | 14 |
| 2개 합계 | 20 | 8 | 28 |
| 3개 독립 설치 | 30 | 12 | 42 |

2400 × 2000 mm 설치 구역 안에 외벽 네 면을 닫고 내부 칸막이 두 개를 설치합니다. 남·북쪽은 각각 긴 판 3장, 동·서쪽은 각각 긴 판 1장 + 짧은 판 1장 + 긴 판 1장입니다. 내부 칸막이는 짧은 판 한 장씩을 외벽 기둥에서 안쪽으로 연결합니다. 모서리와 분기점에서 기둥을 공유합니다. 두 미로의 설치 면적은 9.60 m²이고 운영 통로는 별도입니다. R5 체결물 수량과 분기점 3방향 조립 가능 여부를 실물로 확인하세요.

## 설치와 실행
지정 저장소 SpartaPA/waffle-mpx-lyrical에 robot-overlay 안의 파일을 같은 상대 경로로 적용합니다. 작업 중인 변경이 있다면 먼저 diff로 확인하세요. 아래는 압축을 푼 project3_isaac_assets 디렉터리에서 시작하는 예입니다.

```bash
ASSETS="$PWD"
cd ~/waffle_mpx
source src/tools/lyrical_env.bash
colcon build --symlink-install --packages-select turtlebot3_manipulation_description turtlebot3_manipulation_bringup turtlebot3_manipulation_moveit_config
source install/setup.bash
mkdir -p simulation/project3
python3 src/tools/export_urdf.py simulation/project3/waffle.urdf --project3-cameras
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_scene.py" simulation/project3/waffle.urdf --output simulation/project3 --world "$ASSETS/usd/rounds/round_007.usda"
```

### 새 회차 생성과 재현

압축을 푼 project3_isaac_assets 디렉터리에서 usd-core가 설치된 Python으로 실행합니다.

```bash
python3 tools/draw_round.py
```

배치만 확인할 때는 터미널에 출력된 번호의 usd/rounds/round_번호.usda를 Isaac Sim에서 엽니다. 로봇과 함께 실행할 때는 위 실행 예의 --world 인자에 같은 파일을 지정합니다. JSON과 USDA는 함께 생성됩니다. JSON에는 시드, 구역, 물품 이름, 자세(pose), 물품 밑면 중심의 월드 좌표(x_m, y_m, z_m), 회전각(yaw_deg, pitch_deg)이 들어 있습니다. 눕힌 물품의 밑면 중심은 원래 세웠을 때 바닥에 닿던 면의 중심입니다.

번호를 다시 지정하면 같은 배치를 재현합니다. 기본 자료로 세운 회차(4), 누운 회차(7), 두 자세가 섞인 회차(1)를 넣었습니다. 무작위 회차에 두 자세가 반드시 함께 나오는 것은 아닙니다.

```bash
python3 tools/draw_round.py --seed 4
python3 tools/draw_round.py --seed 7
```

장애물은 로봇을 실행하는 sim/project3_scene.py 명령에서 설정합니다. 위 실행 예의 --world 인자 뒤에 우회 시험은 --obstacle bypass, 접근로 차단 시험은 --obstacle blocking을 붙이세요. 전체 공정 평가는 장애물 옵션을 생략합니다.


## 카메라와 파지
- 차체 전방은 터틀봇 기본 Pi 카메라(선택), 손목은 D435(필수)입니다. 실물 robot.launch.py와 MoveIt move_group.launch.py 양쪽에서 project3_cameras:=true를 지정합니다. Pi 카메라를 장착하면 해당 보드의 카메라 드라이버를 별도로 실행해 아래 토픽과 프레임에 맞춥니다.
- Pi RGB는 /pi_camera/image_raw, 손목 RGB는 /camera/color/image_raw, 손목 정렬 깊이는 /camera/aligned_depth_to_color/image_raw입니다. ROS에서 각 토픽의 header.frame_id와 camera_info를 확인하고 팔을 움직여 영상과 TF의 관계를 확인하세요.
- 영상과 지시로 VLA가 미션 행동을 결정하고 그 출력으로 실물 로봇을 제어하면 단일 VLA, VLM과 VLA의 조합, 기존 제어기와의 조합을 모두 인정합니다. 손목 관측으로 파지 자세나 닫기 시점을 정하는 방식은 한 가지 예입니다. 같은 물품을 서로 다른 위치에 한 번은 세우고 한 번은 눕혀 두 회차의 영상·지시, 모델 원출력, 실제 명령, 집은 결과를 비교합니다. 완료는 수거함에 놓인 물품과 그리퍼 분리를 새 관측에서 확인해 판정합니다.
- robot/project3.urdf는 패키지 URI를 사용하는 확장본입니다. 조립 설명은 robot-overlay/design/project3/README.md, 출력용 파일은 해당 폴더의 D435_wrist_print_mm.stl입니다.

벽판 실물 규격은 긴 판 720 × 380 × 3 mm, 짧은 판 380 × 380 × 3 mm입니다. 3030 기둥은 30 × 30 × 380 mm입니다. 도면에서 기둥 중심 간격은 각각 750 mm와 410 mm로 잡았습니다. R5 체결 시 실제 간격을 확인하세요.

## 실측 물품으로 교체 (2026-12-02)
`tools/build_usd.py`의 물품 세 개를 확정된 실물 치수로 바꿨습니다. 질량은 빈 용기 추정값이므로 실측 후 `ITEM_MASS`를 고치고 `build_usd.py`를 다시 실행하세요.

| 소품 | 형상 | 치수 |
|---|---|---|
| `pet_bottle` 포켓몬 소다 220 mL | 오각기둥 몸통 + 목 + 빨간 캡 + 투명 노즐 | 폭 52.8 mm(꼭짓점–맞은편 면), 전체 높이 170 mm, 노즐 Ø23 mm, 캡 Ø35 mm(사진 추정) |
| `can_slim` 코카콜라 250 mL | 원통(아래·위 테이퍼) | Ø52.5 × 133 mm |
| `paper_pack` 초코에몽 190 mL | 직육면체 | 50 × 37 × 118 mm |

`tools/draw_round.py`는 새 치수로 누운 자세의 높이와 구역 경계를 계산합니다. 페트는 오각형의 한 면으로, 종이팩은 50 mm 면 또는 37 mm 면으로 눕습니다(JSON의 `roll_deg`). 같은 시드는 배포 생성기와 같은 구역·자세·방향을 뽑고 위치만 새 치수에 맞춥니다. 회차 1·4·7은 Isaac Sim 6.1에서 2초 동안 물리를 돌려 모두 구역 안에 정착하는 것을 확인했습니다.

```bash
~/isaacsim6_venv/bin/python tools/build_usd.py
~/isaacsim6_venv/bin/python tools/draw_round.py --seed 7
```

## 차체 앞 Pi 카메라 끄기 (Isaac)
교사 저장소 main(`b2d407c`)에는 robot-overlay가 이미 들어 있고, R6 URDF는 Pi 카메라 링크를 항상 포함합니다. 그래서 URDF와 launch는 그대로 두고, Isaac 장면에서만 앞 카메라를 렌더링·발행하지 않도록 `--no-pi-camera`를 추가했습니다. 실물에서는 Pi 카메라 드라이버를 실행하지 않으면 됩니다.

```bash
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_scene.py" \
  simulation/project3/waffle.urdf --output simulation/project3 --world "$ASSETS/usd/rounds/round_007.usda" --no-pi-camera
```

시작할 때 `Cameras: color, depth (D435 on the wrist)`처럼 사용 중인 카메라를 출력합니다. D435를 손목에 달지는 URDF의 `wrist_bracket` 링크 유무로 판단합니다.

## 다이나믹 벽 (2026-12-02)
`props/obstacle_box.usda`를 실측한 필라멘트 상자로 바꿨습니다. 크기는 205 (X) × 70 (Y) × 205 (Z) mm이고, 세워서 놓습니다. 넓은 면이 로컬 X 방향이라 `--obstacle blocking`(yaw 90°)에서는 205 mm 면이 통로를 막습니다. 질량은 0.3 kg 추정값입니다. 실제로 쓰는 상태(빈 상자 또는 스풀 포함)로 무게를 잰 뒤 `tools/build_usd.py`의 `WALL_BOX_MASS`를 고치세요.

## 바닥 파지 교사 시연기
`sim/floor_grasp.py`는 R6 관절 범위에서 물품별 파지 계획을 세웁니다. 교사 저장소 `design/project3/round_trial.py`의 도킹 방식과 IK를 그대로 따릅니다. 직접 실행하면 각 단계의 관절각과 한계 여부를 출력합니다. 바닥 높이를 잡을 수 있는 범위는 팔 회전축에서 0.26–0.30 m, 손목 각도 0.45–0.72 rad로 좁습니다.

`sim/project3_teacher.py`는 회차 시드마다 각 물품 옆에 차체를 도킹시킨 뒤 접근·닫기·들기·운반을 시연합니다. 손목 D435 RGB(와 정렬 깊이), 관절 상태, 행동을 waffle-mpx-lyrical 시연 형식(`episode.json`, `frames.jsonl`)으로 저장합니다. 성공한 시연은 `demos/`, 실패한 시연은 `failed/`에 들어갑니다. 회차 JSON의 정답 자세는 교사와 채점에만 쓰고 정책 입력에는 넣지 않습니다.

교사 시연은 차체를 바닥에 고정한 장면(`--fix-base`)에서 만듭니다. 자유 차체는 팔 무게로 앞으로 2~9° 숙인 채 서 있다가, 리셋할 때 1~4 cm, 최대 12°까지 미끄러졌습니다. 바닥 파지 범위가 ±2 cm로 좁아서 이 정도 밀림으로도 시연이 실패했습니다. 시연기는 시행마다 고정 관절의 기준점을 도킹 위치로 옮깁니다. 차체 행동은 0으로 기록됩니다.

```bash
cd ~/waffle_mpx && source src/tools/lyrical_env.bash
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_scene.py" \
  simulation/project3/waffle.urdf --output simulation/project3_fixed --world "$ASSETS/usd/rounds/round_004.usda" \
  --headless --steps 5 --no-pi-camera --fix-base
~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_teacher.py" simulation/project3_fixed/scene.usda \
  learning_runs/p3-teacher-$(date +%Y%m%d-%H%M%S) --seeds 1 4 7 --seed-range 10 40
```

물품별 파지(팔 회전축 거리 r, 손끝 높이 z, 손목 각도)는 다음과 같습니다. 그리퍼 간격은 약 33.5 mm + 2 × `gripper_left_joint`이고 최대 71.5 mm입니다.

| 물품·자세 | r (m) | z (mm) | 손목 (rad) | 비고 |
|---|---:|---:|---:|---|
| 세운 캔·페트 | 0.300 | 65 | 0.45 | 몸통 옆에서 잡기 |
| 세운 종이팩 | 0.300 | 75 | 0.45 | 37 mm 면을 잡도록 방향 선택 |
| 누운 캔 | 0.272 | 16 | 0.90 | 축 방향 접근, 축보다 10 mm 아래 |
| 누운 페트 | 0.272 | 30 | 0.90 | 오각형 옆 모서리(33 mm 높이)를 패드로 잡기 |
| 누운 종이팩 | 0.272 | 30 / 14 | 0.90 | 50 mm 면 / 37 mm 면이 세워진 경우 |

손목 화면에 보이던 `end_effector_link`의 1 cm 빨간 표시 상자는 실물에 없으므로 두 스크립트 모두 렌더링에서 숨깁니다.

## 찌그러진 캔과 종이팩 (공지 6: 파손·변형은 무작위)
`tools/build_usd.py`는 `can_slim.usda`와 `paper_pack.usda`에 멀쩡한 형상과 함께 손상 형상 네 가지(`dented_1`, `dented_2`, `crushed_1`, `crushed_2`)를 넣습니다. 형상마다 `project3:condition` 속성이 붙어 있습니다.
- **dented**: 지름 2~4 cm, 깊이 3~7 mm의 국소 찌그러짐 2~3개
- **crushed**: 위아래로 눌려 높이가 45~58%가 된 형상입니다(캔 62~64 mm, 종이팩 59~65 mm, 부피 35~42%로 40% 이상 감소). 아코디언 주름, 약간의 옆 눌림, 찌그러짐이 함께 들어갑니다. 높이는 `project3:height`에 기록됩니다.

모든 변형은 표면을 안쪽으로만 밀기 때문에 원래 크기 안에 들어가고, 바닥 둘레는 유지돼 세워 놓을 수 있습니다. 기본 상태에서는 멀쩡한 형상만 보이고 충돌합니다. 손상 형상은 `convexDecomposition` 충돌체를 씁니다.

`sim/project3_teacher.py --damage P`는 시행마다 확률 P로 캔과 종이팩의 손상 형상을 하나씩 고릅니다. 고른 형상은 `episode.json`의 `domain.condition`에 기록됩니다. 교사는 차체를 출발 구역에 세워 둔 채 물품을 먼저 안착시키고, **안착한 실제 위치·자세**로 계획을 세웁니다. 눌린 캔은 길이가 지름과 비슷해서 눕혀 놓아도 굴러 일어서는 경우가 있고, 그때는 세운 물품으로 집고 지시문도 그에 맞춥니다(`settled_pose`). 눌린 세운 물품은 높이의 55% 지점을 손목 0.72 rad로 잡고, 누운 물품은 줄어든 길이의 가운데를 잡습니다. 손상 물품 14회 중 12회 성공했습니다.

## 학생(VLA) 학습과 단독 시험
교사 시연으로 학생을 학습합니다. 학생은 손목 D435 RGB, 지시문, 관절 상태만 보고 팔과 그리퍼를 움직입니다. 학습에는 torch와 transformers가 있는 Python(예: `~/IsaacLab-course/.venv`)과 `~/waffle_mpx/.learning-deps`를 씁니다. SmolVLM2-500M(레포 지정 리비전)은 고정하고, 프레임별 특징은 `learning_runs/p3-feature-cache`에 캐시합니다. 6만 프레임을 처음 인코딩하는 데 약 40분 걸립니다.

```bash
R=~/waffle_mpx/learning_runs
export PYTHONPATH=~/waffle_mpx/.learning-deps HF_HUB_OFFLINE=1
~/IsaacLab-course/.venv/bin/python learning/train_chunk.py $R/p3-dr $R/p3-student-v3.pt --eval-seeds 280 299
~/isaacsim6_venv/bin/python sim/project3_teacher.py ~/waffle_mpx/simulation/project3_fixed/scene.usda \
  $R/p3-student-v3-eval --seed-range 280 299 --seeds --randomize --student $R/p3-student-v3.pt
```

`--student`는 도킹까지만 교사와 같게 하고, 그 뒤 팔과 그리퍼는 0.1초마다 학생 출력으로 움직입니다. 회차 JSON의 정답 자세는 도킹과 채점에만 씁니다. `--eval-seeds`의 회차는 학습에 쓰지 않습니다.

| 학생 | 구조 | 시드 280·281 (6회) |
|---|---|---:|
| v1 `train_student.py` (레포 `policy.py` 형식) | 한 순간 → 0.3초 뒤 명령 하나 | 2/6 |
| v2 같은 형식, 팔 0.5초 뒤·상태 잡음 | | 1/6 |
| v3 `train_chunk.py` | 1초 행동 묶음(10스텝, 현재 관절 기준 변화량) + 경과 시간 입력 + 시간 앙상블 | **6/6** |

v1·v2는 손을 닫은 뒤 현재 관절값을 그대로 복사해 멈췄고, 누운 물품에 세운 물품용 손목 각도를 쓰기도 했습니다. 교사 궤적은 단계마다 천천히 시작해서, 가까운 미래의 목표가 현재 상태와 거의 같기 때문입니다. v3 체크포인트는 레포 `ros_policy.py`와 형식이 다르므로, 실물에서는 `learning/student_worker.py`와 같은 방식으로 불러야 합니다.

## 실물 실행기 (`learning/ros_student.py`)

**코드와 VLA의 경계 (v8, `tools/real_v8.sh`)**

| 구간 | 담당 | 하는 일 |
|---|---|---|
| 점검 | 코드 | 토픽, 그리퍼, PC-Pi 시계 |
| 정밀 도킹 `precise_dock.py` | 코드 | 손목 카메라의 깊이·색으로 여러 후보 중 지시한 대상을 골라 차체 주행 |
| 준비 자세 | 코드 | 정해진 자세로 팔 이동 |
| 집기 12.5초 (시작 "또로롱", 끝 반대 음) | **VLA** | 0.1초마다 손목 영상 + 지시문 + 관절값으로 팔 4관절·그리퍼 목표 결정 |
| 위 구간의 안전장치 | 코드 | 속도 제한, 관절 한계, 바닥 보호, 처짐 보정, 그리퍼 전류 감시, 도착 대기 |
| 정리 | 코드 | 준비 자세로 옮긴 뒤 접기 |

PC에서 `tools/real_v8.sh`를 실행하고 `누운 캔을 집어`, `세워진 페트병을 집어`, `종이팩을 집어`처럼 입력합니다.
같은 화면에 여러 종류가 있어도 관찰 결과에서 종류와 자세가 맞는 대상을 고릅니다. `빨간 캔`, `파란 라벨 페트병`,
`노란 종이팩`, `흰 종이팩`, `초록 종이팩`처럼 보이는 색을 추가할 수 있습니다. `INSTRUCTION='누운 캔을 집어' tools/real_v8.sh`로
미리 지정하거나 `ITEM=paper_pack tools/real_v8.sh`로 종류만 지정할 수도 있습니다. 프롬프트에 빈 줄을 입력하면 정면의 물품을 자동으로 고릅니다.
대상 지정 모드에서는 후보가 여러 개이거나 확실히 판별되지 않을 때, 재관찰에서 대상을 잃었을 때, 시야에 들어온 다른 물체가
집는 자리나 차체의 접근 경로를 막을 때 멈춥니다. 도킹을 완료하면 그 실행에서 확인한 종류와 자세를 VLA의 학습 지시문 형태로 전달합니다.

도착 대기(`--arrival-tol`, 기본 10 mm): VLA가 그리퍼를 닫기 시작하면, 그때 VLA가 요청한 손끝을 같은 높이·손목 각도로 `--arrival-reach`(기본 6 mm)만큼 앞으로 옮겨 목표로 고정하고, 측정 손끝이 그 10 mm 안에 들어올 때까지 그리퍼를 열어 두고 팔 명령에 관절별 보정(최대 joint2 0.12, joint3·4 0.20 rad)을 쌓습니다. 6초가 지나면 그냥 닫습니다. 앞으로 옮기는 것은 내려간 뒤 잡는 높이에서 수평으로 밀어 넣는 동작이라, 도킹을 앞당길 때처럼 하강 경로 전체가 물품 쪽으로 오지 않습니다. 세운 물품이 집게 중심에 있을 때 손가락 뿌리 사이의 그리퍼 몸통과 물품 앞면은 11~12 mm 떨어져 있어(실물 3회), 10 mm 넘게 밀면 몸통이 물품을 밉니다. 정지 감지 닫기(`--stall-close`, 기본 1.5 s): 손가락 최저점이 바닥에서 25 mm 아래이고 손끝이 1.5 s 동안 6 mm도 안 움직였는데 그리퍼가 열려 있고 VLA가 닫으려 하지 않으면, 코드가 팔을 그 자리에 둔 채 그리퍼를 닫습니다. 2026-12-06 누운 종이팩·페트병은 VLA가 잡기 자세를 요청했지만 joint2가 뻗은 팔을 버티지 못해 손가락이 바닥에 닿은 채(요청보다 18 mm 짧고 30 mm 낮게) 멈췄고, VLA는 관절값이 잡기 자세처럼 보이지 않아 끝까지 닫지 않았습니다. 지난 실물 기록에 그대로 돌려 보면 누운 두 번에서만 켜지고(6.9 s, 8.6 s) 세운 물품 14번에서는 한 번도 켜지지 않습니다. 또 도착 대기 중이거나 그리퍼가 닫히는 중(접촉 전)에는 VLA 구간을 최대 10 s(`--close-grace`) 늘립니다. 15:00 세운 페트병은 도착 대기 6 s 때문에 12.5 s 끝에 아직 닫히는 중이었고, 그 뒤로는 그리퍼 전류 감시가 꺼진 채 목표가 페트병 너머로 남아 그리퍼 모터가 과부하로 꺼졌습니다.

2026-12-06 세운 캔은 집게 중심이 캔 중심보다 약 11 mm 앞(로봇 쪽)에서 닫혀 미끄러졌습니다(도킹 추정이 옆면 원 맞춤보다 5 mm 짧고, 팔이 요청보다 6 mm 덜 감). 2026-12-06 첫 실물 v8은 세운 종이팩의 잡기 위치를 교사와 4 mm 차이로 요청했지만, 팔이 관절마다 4~10° 더 처져 손끝이 46 mm 낮고 28 mm 짧은 곳에서 닫았습니다. v8은 시간을 입력으로 받지 않아, 관절값이 잡기 자세처럼 보이면 닫습니다.
학생 v3/v4(`train_chunk.py` 체크포인트)를 실물 ROS 토픽에서 돌립니다. 레포 `ros_policy.py`와 같은 토픽을 씁니다.

| 입력 | 출력 |
|---|---|
| `/camera/color/image_raw` (손목 D435, rgb8/bgr8), `/joint_states`, `/odom` (근사 시간 동기화, 0.1 s) | `/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory` (점 하나, 0.2 s), 예측 `/learning/predicted_action` |

동작 순서는 다음과 같습니다. 차체를 물품 옆에 세운 뒤 실행해야 합니다(주행·도킹은 학생이 하지 않습니다).
1. `--execute`면 시연이 시작한 준비 자세로 팔을 3초에 걸쳐 옮깁니다.
2. 결정마다 학생이 1초짜리 명령 묶음을 내고, 겹치는 묶음을 시간 기준으로 평균합니다.
3. 직전 명령 기준으로 속도를 제한합니다(관절 0.6 rad/s, 그리퍼 0.04 m/s). R6 관절 한계로 자르고, 실제 관절이 0.25 rad 넘게 뒤처지면 실제값으로 다시 맞춥니다.
4. 추론이 0.3초를 넘거나 영상이 0.45초보다 오래되면 그 결정은 보내지 않습니다.
5. `--duration`(기본 12.5초)이 지나면 마지막 명령을 유지하고 끝냅니다. Ctrl+C를 누르면 현재 자세를 유지합니다.

`--execute` 없이 실행하면 예측만 발행합니다(건식 시험). 실행 후 터미널에 집기 지시문을 입력합니다. 자동 실행에서는 `--instruction '누워 있는 캔을 집어 들어 올려'`처럼 지시문을 전달합니다. `--trace DIR`은 결정마다 RGB, 학생 원출력(묶음), 평균한 명령, 실제로 보낸 명령을 남깁니다. 세운 회차와 누운 회차의 영상·지시, 원출력, 실제 명령, 결과를 비교하라는 과제 요구에 이 기록을 그대로 쓰면 됩니다.

```bash
# 실물 (Pi에서 robot.launch.py project3_cameras:=true 실행 후, GPU PC에서)
source ~/waffle_mpx/src/tools/lyrical_env.bash
export PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages:$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1
~/IsaacLab-course/.venv/bin/python learning/ros_student.py --policy ~/waffle_mpx/learning_runs/p3-student-v4.pt \
  --trace ~/waffle_mpx/learning_runs/real-$(date +%m%d-%H%M%S)
# 예측이 그럴듯하면 같은 명령에 --execute를 붙여 실행
```

**와이파이 연결에서는 `--compressed`를 붙입니다.** 원본 640×480 rgb8(장당 900 KB, 30 fps에 약 220 Mbit/s)은 와이파이를 통과하지 못했습니다. 압축 영상도 기본 JPEG 품질에서는 장당 140 KB라 UDP 한 덩어리(64 KB)를 넘어, PC에서 1 Hz 안팎으로만 받았습니다. 카메라 노드의 `camera.color.image_raw.compressed.jpeg_quality`를 60으로 낮추자 PC에서 30 Hz로 받았습니다. 이 값은 launch를 다시 띄우면 원래대로 돌아갑니다. 실행기는 PC 시각에서 영상 시각을 뺀 값이 −0.1~0.45 s를 벗어나면 그 결정을 보내지 않습니다. 그래서 Pi와 PC 시계가 0.1 s 안으로 맞아야 합니다.

**Isaac에서 같은 경로 시험**: `tools/ros_student_sim.sh SEED ITEM CHECKPOINT OUT`이 회차를 만들고, 교사의 도킹 자세(`tools/dock_pose.py`)에 차체를 고정한 장면, `robot.launch.py mode:=isaac`, 학생 실행기를 차례로 띄웁니다. 이 장면에는 `--teacher-drives`를 씁니다. 교사와 같은 240 Hz 물리, 팔 3 N·m·그리퍼 6 N 서보, 양쪽 손가락 구동이 들어갑니다. 기본값(60 Hz, URDF의 1 N·m)에서는 캔이 미끄러지고 물품을 든 팔이 올라오지 않았습니다.

**실물 첫 실행 점검**
- 실물 D435 `camera_info`와 시뮬레이션 내부 파라미터의 차이를 먼저 확인합니다(아직 맞추지 않았습니다).
- 건식 시험으로 예측 관절값이 준비 자세 근처에서 시작하는지, 물품 쪽으로 내려가는지 봅니다.
- 처음에는 `--joint-speed 0.3`처럼 속도를 낮추고, 비상정지를 손에 둔 채 실행합니다.
- `/arm_controller/joint_trajectory`를 다른 노드(MoveIt, 텔레옵)가 동시에 보내지 않는지 확인합니다.

## 실물 카메라에 맞춘 장면 (v6, 2026-12-03)
실물 손목 D435의 640×480 컬러 camera_info는 fx 607.94, fy 607.75, cx 327.5, cy 241.7, 왜곡 0입니다. 교사 저장소 장면은 fx 457.6(수평 약 70°)이라, 실물에서는 같은 물품이 약 1.33배 크게 보이고 주변이 덜 보였습니다. `sim/project3_scene.py --color-fx 607.94 --color-fy 607.75`가 손목 컬러 카메라의 초점거리와 세로 센서 크기를 실측값으로 바꿉니다. 정렬 깊이 영상도 같은 렌더에서 나오므로 함께 바뀝니다. 주점 오프셋(수 px)은 넣지 않았습니다. 교사는 장면 파일의 카메라를 그대로 쓰므로, 새 고정 차체 장면을 만들어 시연을 생성합니다.

```bash
cd ~/waffle_mpx
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_scene.py" \
  simulation/project3/waffle.urdf --output simulation/project3_fixed_v6 --world "$ASSETS/usd/rounds/round_004.usda" \
  --headless --steps 5 --no-pi-camera --fix-base --color-fx 607.94 --color-fy 607.75
```

실물 시험은 `learning/ros_student.py --compressed --execute --trace DIR`로 하고, 끝나면 터미널에서 결과(s/d/m/f)와 메모를 입력합니다. 결과는 trace의 `run.json`과 `learning_runs/real-results.csv`에 쌓입니다. 물품 배치는 팔을 준비 자세에 둔 채 `tools/placement_view.py --item ITEM --pose POSE`로 맞춥니다.

### 손가락 충돌체 (v6)
URDF importer는 손가락 메시를 손가락마다 볼록 껍질 하나로 감쌉니다. 이 껍질은 가는 손끝과 뒤쪽 슬라이더 레일을 비스듬한 면으로 이어서, 손가락 안쪽 깊이 들어온 물품에 패드보다 4~9 mm 먼저 닿습니다. `tools/finger_contact_test.py`로 고정 블록을 손가락 사이 여러 깊이에 두고 그리퍼를 닫아 보면, 볼록 껍질에서는 같은 37 mm 블록이 깊이에 따라 −1.1~+6.7 mm에서 멈춥니다. `--finger-collision decomposition`(촘촘한 볼록 분해)에서는 패드 구간(손가락 원점에서 32~58 mm) 어디서나 −2.5 mm로 같습니다. 이때 집게 간격은 42.0 mm + 2 × `gripper_left_joint`입니다.

v6 장면(실측 카메라와 분해 충돌체)에서 시드 100~109 교사 시연은 30/30 성공했습니다. 같은 조건의 기존 장면은 27/30이었습니다. 들어 올릴 때 그리퍼 값은 캔이 세움과 누움 모두 약 4.8 mm로 같아졌습니다. 기존에는 세움 9.4 mm, 누움 11.5 mm였습니다.

```bash
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_scene.py" \
  simulation/project3/waffle.urdf --output simulation/project3_fixed_v6 --world "$ASSETS/usd/rounds/round_004.usda" \
  --headless --steps 5 --no-pi-camera --fix-base --color-fx 607.94 --color-fy 607.75 --finger-collision decomposition
```

### 손상 물품 충돌체 (v6)
찌그러진 캔과 종이팩의 충돌체는 `convexDecomposition`입니다. PhysX 기본 설정에서는 접힌 주름과 눌린 곳이 메워집니다. `project3_scene.py --item-collision fine`은 볼록 조각 수를 늘리고 복셀을 촘촘히 하며 shrink-wrap을 켭니다. 손상 확률 1.0으로 시드 300~309의 캔과 종이팩(20회)을 돌린 결과, 두 설정 모두 20/20 성공했습니다. 들어 올릴 때 그리퍼 값은 아래와 같습니다. 기본 설정에서는 찌그러진 세운 캔이 멀쩡한 캔(4.8 mm)보다 넓게 잡혔고, fine에서는 좁게 잡혀 눌린 모양을 따라갔습니다. v6 시연은 fine으로 만듭니다.

| 물품·상태·자세 | 기본 (mm) | fine (mm) |
|---|---:|---:|
| 캔 찌그러짐 세움 | 5.9 | 4.3 |
| 캔 찍힘 누움 | 4.9 | 4.6 |
| 종이팩 찌그러짐 누움 | 0.5 | −1.6 |
| 종이팩 찍힘 세움 | 2.7 | 1.7 |

## 실물 모델로 만든 장면 (v11, 2026-12-09)
`simulation/project3_v11`은 `robot/project3_full.urdf`로 만듭니다. 이 URDF에는 실물에 맞춘 손목 D435 위치, 전방 Pi 카메라, 리얼센스 드라이버의 컬러 오프셋이 들어 있습니다. 손목 컬러 카메라의 기본값은 실측 640×360 camera_info입니다. 손목 카메라 위치는 실물 사진에 맞춘 값입니다(`tools/fit_wrist_camera.py`, 손가락은 실측 간격). 이 장면의 손목 카메라는 맞춘 자세와 차이가 없습니다(0 mm, 0°).

```bash
cd ~/waffle_mpx
mkdir -p simulation/project3_v11
sed "s|package://turtlebot3_manipulation_description/|$(readlink -f src/turtlebot3_manipulation_description)/|g" \
  "$ASSETS/robot/project3_full.urdf" > simulation/project3_v11/waffle.urdf
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_scene.py" \
  simulation/project3_v11/waffle.urdf --output simulation/project3_v11 --world "$ASSETS/usd/rounds/round_004.usda" \
  --headless --steps 5 --fix-base --finger-collision decomposition --item-collision fine
```

`scene.usda`를 쓴 뒤에도 프로세스가 끝나지 않으면 Ctrl+C로 끕니다. 교사 점검(종이팩·캔, 시드 1~12)은 v6 장면과 같게 23/24였습니다. 실패 1회는 도킹 자세를 찾지 못한 경우입니다.

그리퍼 값은 장면 밖에서는 모두 실물 명령값입니다(`floor_grasp.sim_finger`/`real_gripper`). 실측 손가락 사이는 38.9 mm + 1.636 × 값(mm)입니다. Isaac 손가락 관절은 42.0 mm + 2 × 관절값입니다.

## v6 학습 준비 (2026-12-03)
- 바닥 질감: `tools/make_floor_textures.py`가 카펫 3종, 콘크리트, 비닐, 나무, 타일 질감을 만듭니다. `--randomize`일 때 교사가 시행마다 바닥 위에 시각 전용 판(0.3 mm)을 깔고 질감을 바꿉니다. 비율은 카펫 60 %, 그 밖의 바닥 25 %, 기존 회색 15 %입니다. 실제 경기장 바닥은 카펫 같은 재질입니다.
- JPEG: `train_chunk.py --jpeg-quality 60`이 학습 프레임을 실물 압축 영상과 같은 품질로 다시 압축합니다. 체크포인트에 기록되므로 `student_worker.py`(시뮬레이션 학생 시험)와 `ros_student.py`(Isaac 원본 영상)도 같은 처리를 합니다.
- 실물 팔 지연: `ros_student.py`는 팔이 명령보다 0.08 rad 넘게 뒤처지면 학생에게 주는 경과 시간을 늦춥니다. 0.25 rad 이상 뒤처지면 0.2배로 흐릅니다. `--no-time-gating`을 주면 이전처럼 벽시계 시간을 씁니다.
- 전체 실행: `tools/run_v6_pipeline.sh`가 v6 장면(`project3_fixed_v6_fine`)에서 시연 1,050회를 만듭니다(시드 100~299, 손상 300~449). 이어서 학생 v6를 학습하고(평가 시드 280~299, 440~449 제외), 시뮬레이션 학생 시험까지 합니다. 결과는 `learning_runs/p3-v6/SUMMARY.txt`에 남습니다.

## 접힌 자세 (stow)
준비 자세는 손끝이 차체 앞면보다 약 16 cm 앞으로 나옵니다. 그래서 대기와 주행 때는 팔을 차체 위로 접습니다. 접힌 자세는 joint1~4가 (0, −0.90, 0.20, 0.30)입니다. 윗팔이 라이다 위로 젖혀지고, 손끝은 높이 약 0.40 m에서 차체 앞면과 나란해지며, 손목 D435는 앞쪽을 약 7° 아래로 봅니다. R6 관절 범위로는 joint3 ≤ 0.25, joint4 ≤ 0.35라 접힌 자세에서 카메라가 집을 위치의 물품을 볼 수 없습니다. 그래서 집기는 학습한 준비 자세에서 시작합니다.

- `python3 tools/arm_pose.py stow|ready [--seconds 4] [--gripper open|close|keep]`: 자세로 옮기고 도착할 때까지 기다립니다. mock에서 도달 오차 0을 확인했습니다.
- `learning/ros_student.py`는 준비 자세까지 4초에 걸쳐 갑니다(`--ready-time`). 끝나면 물품을 쥔 채 준비 자세(3초)를 거쳐 접힌 자세(3초)로 돌아옵니다. 접지 않으려면 `--stow-after 0`을 줍니다.

## 전체 미션 실행기 (`learning/mission.py`, 2026-12-07)
출발 → 수거함 태그 확인 → (구역 주행 → 정밀 접근 → VLA 집기 → 수거함 투입 → 완료 확인) × 3을 한 번에 돌립니다. 실행 순서와 명령은 `tools/real_mission.sh` 맨 위에 있습니다(Nav2 `profile:=mission` → `run`, `calibrate`는 선택).

| 구간 | 담당 | 내용 |
|---|---|---|
| 주행 | Nav2 (AMCL) | 목표는 `tools/arena_p3.yaml`(도면, mm)에서 계산. 도면 → 지도 변환은 `calibrate`가 지도 벽과 도면 벽을 맞춰 구함(경기장이 180° 대칭이라 출발점의 AMCL 위치로 방향을 고름). 수거함은 위치가 고정이라 SLAM을 다시 하지 않고 `mission.py add-bins`로 기존 지도에 그려 넣음(`~/waffle_mpx/maps/project3_arena_bins.yaml`: 옆벽 2개 + 뒷벽만, 25 mm 턱은 라이다 높이 아래라 뺌). 벽만 있는 지도는 180° 대칭이라 후보 0을 골라 변환(`arena-frame.json`)과 수거함 지도를 같은 변환으로 함께 저장함. `run`이 출발점 자세를 같은 변환으로 AMCL에 넣으므로 어느 후보든 일관됨. `calibrate`를 다시 돌리면 두 파일을 함께 새로 씀. 지도 칸은 2.5 cm임(2026-12-10 사용자 요청). 5 cm SLAM 지도를 칸마다 2×2로 늘린 것이라 벽 모양은 그대로이고, 수거함만 같은 변환으로 2.5 cm 칸에 다시 그림. 5 cm 지도는 `*_005.yaml`로 남겨 둠. 되돌리려면 두 파일을 원래 이름으로 덮어씀. 벽도 2.5 cm로 그리려면 `cartographer.launch.py resolution:=0.025`로 SLAM을 다시 하고 `calibrate`를 돌림. Nav2 costmap 두 개와 keepout 마스크는 `filtered_navigation.launch.py`가 Nav2에 넘기는 지도의 칸 크기를 따름. (사용자 요청으로 기본은 끔, `tools/real_mission.sh nav2 zones:=true`로 켬) 바닥 물품은 라이다(13 cm)보다 낮아 Nav2가 못 보므로, 아직 물품이 남은 구역을 마스크(`learning_runs/keepout.yaml`)로 만들어 costmap의 inflation 앞 static layer `zone_layer`로 넣음(벽처럼 부풀려짐. keepout 필터는 부풀려지지 않아 I1과 zone3 사이 좁은 틈에 갇혔음). Nav2 기동 때 3구역 전부, `run`이 구역마다 다시 써서 `keepout_filter_mask_server/load_map`으로 바꿈. 경기장이 좁아 inflation 0.20 m / scaling 10, 회복 동작 simulate_ahead_time 0.5 s. 도착 판정 10 cm / 15°(미션 확인 12 cm / 18°): Nav2는 근처까지만, 정밀은 precise_dock / go_odom. 경로 검사(`ValidatePath`)는 `tools/bt/navigate_to_pose_mission.xml`에서 반지름 0.12 m 팔각형으로 함(NavFn은 로봇을 점+0.125 m로 보는데 검사는 33×32 cm 직사각형이라 좁은 곳에서 1초마다 경로가 무효 → 재계획 → 왔다 갔다). 그래서 지도에 없는 작은 장애물은 계획과 검사 모두 로봇 옆 폭(16 cm)보다 가깝게 지나가도 통과시킴(12-10 21:40: 서 있는 PET 옆 12-15 cm로 지나는 경로를 그대로 두어 충돌 감시가 100초 동안 세움). 이제 `tools/unmapped_cloud.py`가 지도 벽·수거함에서 7 cm 넘게 떨어진 라이다 점(3개 이상 뭉친 것, 1.5 m 안)을 2 cm 간격으로 솎은 뒤 13 cm 원판으로 부풀려 `/unmapped_cloud`로 내고, 두 costmap이 두 번째 관측으로 찍음(`profile:=mission`). 계획은 그런 점에서 26.5 cm, 경로 검사는 25 cm를 띄움. 차체가 제자리에서 돌 때 뒤 모서리가 그리는 원(반지름 26 cm)보다 크게 잡은 것임. 6 cm(19.5 cm)일 때는 12-11 13:00 순찰에서 세운 PET 20-26 cm 옆에 멈춘 뒤 돌지도 물러나지도 못해(`Collision Ahead`) 수거함 접근 자리 18 cm 앞에서 2분 동안 갇혔음. costmap 전체 패딩은 구역 셋을 다 막았을 때 수거함 확인 자리로 가는 길(병목 16.8 cm)을 끊어서 쓰지 않음. StaticLayer 합치기는 costmap 단위 `use_maximum: true`(기본 덮어쓰기는 마스크의 빈 칸이 벽을 지웠음). `profile:=mission`은 AMCL 초기 위치를 출발점으로 넣고(없으면 60초 뒤 기동 중단), collision_monitor `base_shift_correction`을 끔(스캔 시각이 odom TF보다 몇 ms 앞서 1초마다 정지). 아직 남은 물품의 구역과 벽에서 5 cm 이상 떨어진 위치만 고름 |
| 수거함 확인 | 코드 | 물품을 들기 전에 한 자리에서 팔(joint1)을 돌려 태그 30·31·32를 보고 각 수거함 위치를 지도에 기록. 들고 있으면 물품이 태그를 가릴 수 있어서 |
| 접근 | 코드 `precise_dock.py` | 손목 깊이로 물품 종류·자세를 찾고 도킹 자세 20 cm 앞(`--stop-short .20`, 물품은 범퍼 앞 약 35 cm)까지 감. 누운 물품은 축 방향(집게가 축에 수직으로 닫힘) |
| 집기 | VLA v9 (`--student v8`이면 도킹 자세까지 간 뒤 v8) | 마지막 주행과 집기. 끝나면 물품을 쥔 채 팔을 접음. 그리퍼 전류로 쥐었는지 판단, 못 쥐었으면 정밀 접근 실패 때처럼 물러나(아래) 한 번 더 |
| 투입 | 코드 | 기록한 수거함 앞까지 Nav2, 립 5 cm 앞까지 직진, 손끝 r 0.30 m·높이 0.15 m에서 놓음 |
| 완료 확인 | 코드 | 10 cm 물러나 LOOK 자세에서 새로 본 깊이로 수거함 안 물체(바닥에서 15 mm 이상, 벽에서 2 cm 안쪽) + 그리퍼 열림을 확인, `bin-check.jpg`로 저장. 그다음 들어온 길로 제자리 회전할 여유가 날 때까지 물러남. 이 후진이 라이다 보호에 막히거나 시간 초과면 그 자리에서 멈추고 다음 Nav2 주행으로 넘어감(`bin-leave` 기록 `how: blocked`). 2026-12-10 21:17 실물에서 뒤에 세워 둔 페트병(라이다 높이에 닿음)에 막혀 물품은 이미 넣었는데 미션이 에러로 끝났음 |

수거함 안(테두리에서 5 cm 이내)이나 해당 구역에서 10 cm 넘게 벗어난 물체는 집지 않습니다. 오프라인 시험: `python3 -m pytest learning/test_mission.py`.

**실패했을 때 (2026-12-10)**

12-10 실물 미션에서 구역 2의 누운 페트병이 손가락 옆(28 cm 안쪽)이라 뎁스가 없었습니다. 다시 보기는 서 있던 자리로 Nav2 목표를 보내서 로봇이 제자리에서 돌기만 했고, 두 번 실패하자 미션이 끝났습니다. 그래서 다음처럼 바꿨습니다.

- 정밀 접근이 실패하거나 집기가 빈손이면 팔을 접고 20 cm 곧게 물러난 뒤 다시 봅니다. 차체가 지나갈 뒤쪽 바닥이 지도 벽·수거함에서 3 cm, 아직 안 주운 물품 중심(구역 미션은 남은 구역 네모 전체)에서 13 cm 안에 들어오면 15 cm, 10 cm로 줄입니다. 그것도 안 되면 물러나지 않고, 관찰 위치에서 10 cm 넘게 벗어났을 때만 Nav2로 돌아가 다시 봅니다.
- 곧게 뒤로 가는 곳은 모두 이 검사를 거칩니다: 위 두 경우, Pi가 찾은 물품이 너무 가까울 때, 들어온 길 기록 없이 수거함에서 물러날 때, 둘러보기에서 못 본 방향을 보려고 앞뒤로 옮길 때. 라이다 보호는 지도 벽·수거함에서 7 cm 안의 점을 지도 것으로 보고 넘기고(수거함에 3-5 cm까지 붙어야 해서), 바닥 물품은 라이다 높이(약 13 cm)보다 낮아 보지 못합니다. 그래서 2026-12-10까지 검사 없이 20 cm 뒤로 가던 빈손 집기 뒤 후진은 지도 벽이나 수거함에 그대로 닿을 수 있었습니다.
- 한 구역에서 두 번 다 못 집어도 끝내지 않습니다.
  1. 그 자리에서 순찰처럼 9방향으로 둘러보고(`--detector`면 YOLO도) 찾은 물품을 집어 수거함에 넣습니다.
  2. 새로 찾은 게 없으면 구역 중심에 가장 가까운, 아직 안 쓴 순찰 정지점으로 옮겨 한 번 더 둘러봅니다.
  3. 멀리 보인 확실한 탐지는 0.7 m 앞까지 가서 다시 봅니다. 그다음 구역으로 넘어갑니다.
  - 기록은 `zone*/search-1`, `search-2`와 `mission.jsonl`의 `zone-search`에 남습니다.
- 본 물품 중 아직 수거함에 안 넣은 것은 반경 12 cm 원으로 keepout 마스크에 넣어 Nav2 경로가 피해 갑니다(남은 구역과 함께). 라이다가 바닥 물품을 못 봐서 주행 중 물품을 치고 지나갔기 때문입니다. Nav2를 `zones:=true`로 띄워야 켜집니다.
- 오프라인 시험: `python3 -m pytest learning/test_mission_search.py`(가짜 로봇으로 물러나기와 그 검사, 구역 탐색, keepout).

## 물품 검출기 (YOLO-seg, 2026-12-09)
손목 영상에서 물품 종류·상태·자세를 한 번에 찾는 검출기입니다. 클래스는 10개입니다: `{can, can_crushed, pack, pack_crushed, pet} × {upright, lying}` (페트는 손상 형상이 없습니다). 마스크를 정렬 뎁스와 겹치면 물품 점만 뽑을 수 있어 `item_identity`의 크기 판정과 누운 물품의 축 방향을 그대로 쓸 수 있습니다.

1. **시뮬 기록**: 교사에 `--seg-labels`를 붙이면 손목 프레임마다 `<프레임>_seg.png`(0 배경, 1 캔, 2 페트, 3 종이팩) 인스턴스 마스크와 `frames.jsonl`의 `seg`(물품, 손상 상태, 지금 축 기준 자세, 쥐고 있는지)를 저장합니다. 마스크는 컬러와 같은 render product라 픽셀이 맞고, 그리퍼에 가린 부분은 빠집니다.
2. **데이터셋**: `learning/detect_dataset.py`가 YOLO-seg 폴더(`images/`, `labels/`, `data.yaml`)를 만듭니다. 시드 단위로 train/val을 나누고, 기본으로 10 Hz 기록 중 5장마다 1장, 물품을 쥔 프레임은 뺍니다. 가볍게 찌그러진 `dented`는 기본으로 멀쩡한 클래스로 둡니다(`--dented crushed|drop`). 실물 라벨 폴더는 `--real`로 합칩니다.
3. **학습**: `learning/train_detector.py`(Ultralytics, 기본 `yolo26s-seg.pt`) → `/data/detect/runs/<이름>/weights/best.pt`, `best.onnx`.

```bash
# ultralytics는 학습 venv의 torch를 그대로 쓰고 따로 둔 폴더에서 읽습니다 (설치: uv pip install --python ~/IsaacLab-course/.venv/bin/python --target ~/waffle_mpx/.detect-deps --no-deps ultralytics ultralytics-thop polars polars-runtime-32 onnxslim)
~/isaacsim6_venv/bin/python sim/project3_teacher.py ~/waffle_mpx/simulation/project3_v11/scene.usda /data/detect/sim/run-01 \
  --seed-range 1000 1099 --seeds --v11-sensors --seg-labels --damage .5 --randomize --real-look --camera-look --dark-gripper --fast-render
~/IsaacLab-course/.venv/bin/python learning/detect_dataset.py /data/detect/sim/run-* --out /data/detect/datasets/sim-v1
PYTHONPATH=~/waffle_mpx/.detect-deps ~/IsaacLab-course/.venv/bin/python learning/train_detector.py /data/detect/datasets/sim-v1/data.yaml --name sim-v1
```

시험(2026-12-09): 시드 3 한 회차 → 31장, 마스크 정렬 확인, 3 epoch 학습과 ONNX 내보내기(40 MB) 확인. 오프라인 시험: `python3 -m unittest learning/test_detect_dataset.py`.

### 실물 데이터 (박스 그리기 없이)
`tools/capture_detect.py`로 물품을 놓고 지정한 뒤(`--items can=crushed_lying pet=upright`, 종류마다 하나씩) 로봇을 조금씩 움직이면 화면이 바뀌고 팔이 멈춰 있을 때마다 손목 컬러·정렬 뎁스·카메라 자세(관절 FK)·odom·Pi 프레임을 저장합니다. `learning/label_real.py`가 뎁스 바닥 덩어리 → SAM(박스 프롬프트) 마스크 → 색으로 종류 배정 → 지정한 상태·자세로 라벨을 만들고, 의심스러운 프레임(개수 불일치, 조각, 가장자리의 큰 덩어리, 색·크기 불일치, 마스크 불량)은 `review/bad`로 뺍니다. `sheet_ok_*.jpg`를 보고 틀린 프레임은 `images/<이름>.jpg`를 지우세요.

- **Pi 카메라**: Pi에서 `tools/pi_camera_node.py`를 켜 두면 같은 순간의 Pi 프레임도 저장합니다. Pi에는 뎁스가 없어서, 손목 뎁스로 찾은 물품을 URDF의 Pi 장착값과 Pi 내부값으로 Pi 영상에 투영해 박스를 만들고 SAM으로 마스크를 땁니다(손목 프레임이 모든 물품을 찾은 경우만). Pi에서 물품끼리 가리거나(`pi-overlap`) 그리퍼가 앞을 가리면(`pi-arm`) 그 Pi 프레임은 뺍니다. 시험: 카메라 점검 기록(캔 30 cm)에서 투영 박스·마스크가 캔과 맞음. 시뮬 교사도 `--v11-sensors --seg-labels`면 Pi 프레임 마스크(`seg_pi`)를 저장하고, `detect_dataset.py`가 손목·Pi 프레임을 한 데이터셋에 넣습니다(`--no-pi`로 뺌).
- **배경 세션**: `--items none`이면 물품이 없는 장면을 찍습니다(상자·케이블·신발·손은 그대로). 손목·Pi 어디에도 물품이 없어야 하고, 물품 색 덩어리가 보이면 그 프레임은 빠집니다. 오탐을 줄이는 빈 라벨 이미지가 됩니다.
- **판정 기준(2026-12-09 실물 18세션)**: 크기는 바닥에서 15 mm 위 점으로 잽니다(0.5-0.7 m에서는 뎁스가 바닥으로 번져 누운 캔이 1.5배로 잡힘). 종류는 색으로 정하고, 갈색 비율 0.7 이상·빨강 없음은 골판지 상자로 빼고, 남은 덩어리가 물품 색(0.8 이상)이고 20 cm 이하이면 라벨이 빠진 물품이 있다고 보고 프레임을 뺍니다. 찌그러진 캔처럼 옆으로 퍼진 물품은 낮고(9 cm 이하) 짧고 물품 색이 확실하면 폭 15 cm까지 받습니다. Pi는 박스를 30 % 넓혀 SAM을 다시 돌려, 마스크가 박스 끝에 닿은 쪽으로 20 % 넘게 이어지면(`pi-clip`) 투영 박스가 물품을 자른 것으로 보고 뺍니다.
- **잘 찍는 법**: 물품끼리, 상자에서 10 cm 이상 띄우고 손목 화면 가운데에서 약간 위에 둡니다. 서 있는 페트병은 35-45 cm 앞에 두어야 뚜껑이 화면 위쪽에 잘리지 않습니다. 로봇을 손으로 밀어도 되지만(odom이 안 바뀌어 멈춤 검사는 팔 관절만 봄) 손을 떼고 1초 기다립니다.
- 같은 종류 두 개(멀쩡한 캔 + 찌그러진 캔)는 색으로 구분할 수 없으니 세션을 나눕니다.
- **Pi만으로 라벨(`learning/label_real_pi.py`)**: 손목 화면에서 못 찾는 물품(멀리, 상자 옆)도 Pi 프레임은 라벨을 붙입니다. 순서는 다음과 같습니다.
  1. 지금 탐지기가 물체 후보를 냅니다(점수 0.15 이상, 클래스는 안 씀).
  2. 후보 개수가 세션 물품 수와 같아야 합니다. 많으면 좌우 가장자리에 걸린 것부터 뺍니다(물품 아닌 금색 신발이 찌그러진 팩으로 잡혔습니다). 이런 프레임은 그 물체를 라벨 없이 둔 배경 예시가 됩니다.
  3. Pi 높이로 세움/누움을 보고 세션 물품을 배정합니다.
  4. SAM 마스크가 탐지기 마스크와 IoU 0.6 이상 맞아야 합니다.

  사람이 시트를 보고 뺀 프레임은 `<세션>/rejected.txt`에 적어 두면 다시 라벨링하지 않습니다. 시험(2026-12-10, 끝면 누운 팩 4세션 78장): `label_real.py`는 4장(물품이 손목 화면 위쪽 끝, 상자 옆), `label_real_pi.py`는 72장을 라벨링했습니다(손에 들린 캔 1장은 사람이 뺐습니다). 시트로 확인한 결과 라벨은 다 맞았습니다.
- 지정하지 않은 물건(줄자, 상자, 신발)은 화면 밖에 둡니다. 가장자리에 크게 걸리면 그 프레임은 빠집니다.
- 시험(기존 도킹 기록 85장): 37장 통과, 통과 라벨 눈으로 확인. 투명 페트는 뎁스 구멍 때문에 박스가 짧게 잡히는 경우가 있어 시트 확인이 필요합니다.

```bash
python3 tools/capture_detect.py --items can=crushed_lying pack=upright      # Pi, ROS 2 도메인 51 설정 후 PC에서
PYTHONPATH=~/waffle_mpx/.detect-deps ~/IsaacLab-course/.venv/bin/python learning/label_real.py /data/detect/real/raw/*
~/IsaacLab-course/.venv/bin/python learning/detect_dataset.py /data/detect/sim/run-v1-* --every 15 \
  --real /data/detect/real/labeled/*/ --real-val .2 --real-repeat 4 --out /data/detect/datasets/v1
```

실물 폴더마다 기록 순서의 마지막 20 %(손목·Pi를 같은 순간끼리)가 val로 가고 `val_real.txt`·`data_real.yaml`에도 적혀서, `train_detector.py`가 학습 뒤 실물 val 점수를 클래스별로 따로 냅니다. 실물 학습 프레임은 `--real-repeat`번 넣습니다.

v1 (2026-12-09): 실물 18세션에서 손목 332·Pi 225 라벨과 배경 48장. 시뮬은 `/data/detect/sim/run_v1.sh`(시드 1000-1149, `--approach .3 .8 --pairs .4 --damage .5 --real-look --camera-look`, 25시드씩)로 녹화하고, `/data/detect/run_v1_after.sh`가 데이터셋 → 학습(50 epoch) → 실물 val → ONNX를 이어서 돌립니다. 시험: 시뮬 14회 + 실물로 1 epoch만 돌려도 실물 val box mAP50 0.71.

v1 결과(2026-12-10)
- 데이터셋: 시뮬 414회차에서 train 7527장, val 1162장(실물 포함).
- 학습이 47/50 epoch에서 SIGINT로 멈췄습니다. `best.pt`는 37 epoch입니다(시뮬+실물 val box mAP50 0.95).
- 실물 val 96장: box mAP50 0.986, mAP50-95 0.932, mask mAP50 0.992. 클래스별 box mAP50은 `can_lying` 0.93, `pet_lying` 0.93이고 나머지는 1.00입니다. 다만 실물 val은 같은 세션의 마지막 20 %라서, 같은 물품과 같은 자리입니다. 실제보다 좋게 나온 값으로 봐야 합니다.
- ONNX는 `best.onnx`(42 MB)입니다.
- 마저 학습하려면 GPU가 빌 때 `train_detector.py .../v1/data.yaml --name v1 --resume`을 돌리면 됩니다.

12-07 순찰 기록(손목 116장)에서 확인한 것
- 물품 종류는 모두 맞았습니다.
- 멀리 있는 빨간 캔은 멀쩡해도 '찌그러짐'으로 보는 경우가 많았습니다. 같은 물체에 찌그러짐·멀쩡함 두 상자가 같이 나오는 일도 있어서, 마스크가 60 % 이상 겹치면 점수가 높은 하나만 남깁니다.
- 그래서 순찰에서는 찌그러짐 여부를 참고로만 쓰고, 수거함은 종류로 정합니다.

### 주행 중 탐지 (탐지 모드, 2026-12-10)
학습한 검출기를 실물 주행에 씁니다. `learning/item_detector.py`가 모델을 불러 마스크·클래스를 내고, 위치는 카메라에 따라 다르게 구합니다.

- **손목 D435**: 마스크 안의 정렬 뎁스 점 중 바닥에서 15 mm 위 점들의 중앙값을 씁니다.
- **Pi 카메라(뎁스 없음)**: 마스크 맨 아래 줄을 바닥과 닿는 선으로 보고, 바닥 평면에 투영한 뒤 물품 반 폭(3 cm, 끝에서 본 누운 물품은 6.5 cm)만큼 안쪽으로 옮깁니다.
  - Pi 위치를 같은 순간의 손목 뎁스 위치와 비교했습니다(캡처 18세션, 131쌍). URDF 장착값 그대로는 물품이 0.4 m에서 6 cm, 1 m에서 21 cm 멀게 나왔고, 옆으로는 어긋나지 않았습니다.
  - 그래서 바닥 투영에만 카메라를 1.25° 더 숙여서 씁니다(`PI_PITCH_FIX`). 보정 후 중앙 오차는 0.5 m 안에서 2.2 cm, 0.5-0.8 m에서 3.4 cm입니다. 반씩 나눈 교차 확인에서는 2.8-3.0 cm였습니다.
  - v1 `best.pt`로 다시 재면 0.5 m 안 2.8 cm(90 % 7.1 cm), 0.5-0.8 m 4.0 cm(90 % 7.8 cm)입니다.
  - Pi는 바닥에서 6.7 cm 높이라, 1 m에서는 영상 한 줄이 바닥 4.5 cm에 해당합니다. 그래서 0.85 m보다 먼 위치는 믿지 않습니다.
  - URDF(팀·시뮬 공용, 영상으로 맞춘 값)는 그대로 둡니다.

**`learning/detect_node.py`(탐지 모드)**

Pi 영상(`/pi_camera/image_raw/compressed`)에 검출기를 계속 돌립니다(기본 6 Hz). 처리 흐름은 이렇습니다.

1. 영상 시각의 TF `map <- base_footprint`로 각 탐지를 지도 좌표로 옮깁니다.
2. 12 cm 안의 같은 물품 종류(캔·페트병·종이팩) 탐지는 같은 트랙으로 묶습니다. 세움/누움이 다르면 5 cm 더 먼 것으로 칩니다. 0.6 m보다 먼 탐지는 묶는 거리를 거리에 비례해 늘립니다(0.8 m에서 16 cm). 먼 누운 페트병이 12 cm 넓이로 흩어져 두 트랙으로 갈라졌기 때문입니다. 한 프레임에서 한 트랙은 탐지 하나만 받습니다. 가까이서 본 것일수록 위치에 무게를 더 둡니다.
3. 3번 보이면 확인된 트랙이 됩니다.
4. 트랙 자리가 시야 안(믿을 수 있는 거리, 바닥 접촉선이 영상 안)인데 15프레임 연속(약 2.5 s) 안 보이면 트랙을 지웁니다.
5. 60 s 안에 지운 확인 트랙 자리에 같은 종류가 다시 나타나면 그 번호를 다시 씁니다(`+ ... 다시`). 발이나 선이 잠깐 가린 경우 번호가 바뀌지 않게 하려는 것입니다. 지운 트랙도 살아 있는 트랙과 같은 기준(거리 + 세움/누움)으로 탐지를 놓고 겨룹니다.
6. 콘솔에는 확인(`+`)과 확인됐던 트랙의 삭제(`-`)만 시각과 함께 바로 찍습니다. 확인 전 트랙(반쯤 가려져 1-2번 잡힌 것)은 조용히 생겼다 사라집니다.
7. 높이 확인: Pi 마스크 맨 윗줄을 바닥 접촉선의 수직면에 올려 높이를 잽니다. '세움'인데 9.5 cm보다 낮으면 누운 것으로 고칩니다(`item_detector.fix_pose`). 모델이 낸 다른 후보(점수 0.1 이상) 중 '누움'이 있으면 그 이름을 쓰고, 없으면 같은 종류의 '누움'으로 바꿉니다. 이런 탐지는 누운 것만 확실하고 종류는 추정이라, 근처 트랙에 종류와 상관없이 붙고 투표는 절반만 합니다. 콘솔에는 `(누운 건 확실, 종류는 추정)`이 붙습니다. 실측(conf > 0.8)으로 세운 캔·팩·페트병은 5백분위가 13.7·12.8·15.5 cm였고, 누운 캔은 6.4 cm, 누운 팩은 5-7.4 cm였습니다.

2026-12-10 첫 실물 시험(정지 상태, 캔·페트병·종이팩)에서 고친 점은 다음과 같습니다.
- 탐지 자체는 문제가 없었습니다. 캔은 거의 모든 프레임에서 conf 0.9 안팎으로 잡혔습니다.
- 12 cm 떨어진 페트병과 종이팩이 한 트랙으로 묶여 종이팩이 목록에 나오지 않았습니다. 그래서 2번처럼 종류별로 묶습니다.
- 치우거나 옮긴 물품의 트랙이 계속 남아 있었습니다. 그래서 4번을 넣었습니다.
- Nav2가 없을 때 없는 `map` 프레임을 프레임마다 2 x 60 ms씩 기다렸습니다. 그래서 6 Hz가 아니라 4.8 Hz로 돌았습니다.
- TF 리스너가 탐지 콜백과 같은 스레드에 있어서, 영상 시각 TF 조회가 91 % 실패하고 최신 위치를 썼습니다. 지금은 리스너가 자기 스레드에서 돕니다.
- 같은 날 두 번째 시험: 고친 노드는 6.0 Hz로 돌았고, 영상 시각 TF 조회는 2989프레임 중 2988번 성공했습니다. 그런데 발이 물품 앞을 가려 확인 트랙이 지워졌고, 다시 보였을 때 새 번호로 확인됐습니다. 또 선에 반쯤 가린 종이팩은 1-2프레임짜리 트랙이 계속 생겼다 지워지며 `-` 줄을 쏟아냈습니다. 그래서 5, 6번을 넣었습니다. 선을 치운 뒤에는 그 종이팩이 conf 0.93으로 매 프레임 잡혔습니다.
- 세 번째 시험: 발로 가렸다 치우니 세 물품이 모두 원래 번호로 돌아왔습니다. 다만 13 cm 떨어진 선 캔과 누운 캔은 번호가 서로 바뀌었습니다. 누운 캔이 먼저 보여 선 캔의 되살린 트랙에 붙었기 때문입니다. 그래서 묶는 거리를 15 cm에서 12 cm로 줄였고, 세움/누움이 다르면 5 cm를 더합니다. 지운 트랙도 같은 경쟁에 넣었습니다. 또 누운 캔에 붙은 찌그러진 종이팩이 40 %의 프레임에서만 잡혀 30 s에 네 번 지워졌습니다. 그래서 놓침 기준을 8프레임에서 15프레임으로 늘렸습니다.
- 네 번째: 누운 캔과 누운 종이팩만 둔 줄 알았는데 누운 캔, 세운 캔, 페트병 3개로 나왔습니다. 페트병은 실제로 영상 오른쪽 끝(0.9 m)에 있었습니다. '세운 캔'은 끝면이 카메라를 향한 누운 종이팩이었습니다(conf 0.56, 높이 5 cm). 학습 데이터에 Pi에서 끝면으로 본 누운 팩은 30장뿐입니다. 7번(높이 확인)을 넣은 뒤 같은 장면 15프레임은 누운 캔, 페트병, 누운 물품(종류 추정) 3개 트랙이 됐습니다. 종류는 팩과 캔 사이에서 반반 오갑니다. 제대로 고치려면 끝면으로 본 누운 팩 Pi 영상을 더 찍어 다시 학습해야 합니다.

내보내는 토픽은 다음과 같습니다.

| 토픽 | 내용 |
|---|---|
| `/item_detector/detections`(JSON) | 프레임마다의 탐지 |
| `/item_detector/tracks`(JSON) | 트랙 목록 |
| `/item_detector/image/compressed` | 마스크를 그린 영상 |
| `/item_detector/markers` | RViz 원기둥과 이름. 확인 전에는 흐리게 그립니다 |

Nav2 목표나 teleop로 몰고 다니며 단독으로 쓸 수도 있습니다.

**`mission.py patrol --detector`**

1. 정지점에서 둘러볼 때 손목 화면을 검출기로도 봅니다. 뎁스 덩어리를 마스크가 절반 이상 덮으면 그 탐지가 물품을 정합니다(점수 0.55 이상).
   - 크기·색 규칙으로는 빠지던 물품(찌그러져서 멀쩡한 크기가 아닌 것, 색이 애매한 것)도 받습니다.
   - 너무 큼, 잘림, 가려짐은 그대로 무시합니다.
   - 확실한 탐지가 어느 덩어리에도 안 붙으면 마스크 안 뎁스 점만 따로 잽니다. 12-10에는 찌그러진 캔(0.94)이 뒤 벽 기둥과 23 cm 한 덩어리가 되어 '너무 큼'으로 빠졌습니다.
   - 둘러보기 거리보다 먼 확실한 탐지(2.5 m까지)는 다시 볼 자리로 남깁니다. 위치는 마스크 뎁스와 마스크가 바닥에 닿는 선 중 가까운 쪽입니다. 뒤 벽이 마스크에 들어오면 뎁스가 13-20 cm 멀게 나오기 때문입니다. 그 정지점이 끝나면 자리마다 0.7 m 앞에서 그쪽만 다시 봅니다(정지점마다 최대 3곳). Nav2는 30 cm 덜 와도 도착으로 칩니다. 그래서 12-10에는 캔이 0.84-0.91 m에 남아 또 '멀리'가 됐고, 끝내 안 집었습니다. 이제 다시 봐도 멀면 그쪽으로 돌아 0.7 m까지 곧게 다가가서 한 번 더 봅니다(최대 2번, 지도 벽과 다른 물품을 피해 못 가면 절반만). Pi가 찾은 물품을 볼 때도 같습니다.
2. 정지점 사이를 달리는 동안 Pi 탐지 노드가 계속 돕니다. 아는 물품이 아닌 확인된 트랙이 로봇 1 m 안에 생기면 Nav2를 멈춥니다(경기장 바닥 밖, 벽, 수거함 근처는 제외).
3. 멈추면 물품 쪽으로 돌아 손목 뎁스로 한 번 봅니다. 너무 가까우면 먼저 물러납니다.
4. 물품이 맞으면 바로 수거하고, 원래 정지점으로 이어서 갑니다. 정지점 하나로 가는 동안 최대 4번 멈춥니다.
   - 정지점에서 둘러볼 때도 새 물품이 보이면 그 자리에서 바로 묻습니다(2026-12-10, 9방향을 다 돈 뒤가 아니라). Enter면 바로 집어 수거함에 넣고, 둘러보던 자리로 돌아와 남은 방향을 같은 지도 방향으로 마저 봅니다. `l`은 다 둘러본 뒤에, `s`는 건너뛰기, `q`는 끝내기입니다. `--auto`와 `--look-only`는 묻지 않고 예전처럼 다 둘러본 뒤 수거합니다. 구역 미션의 실패 뒤 둘러보기도 같습니다.
5. 아직 안 주운 물품(손목으로 본 것, 확인된 Pi 트랙, 다시 볼 자리)은 반경 12 cm keepout으로 넣어 Nav2가 피해 갑니다(`zones:=true`일 때). 12-07에는 사용자 요청으로 순찰 중 가상 장애물을 뺐습니다. 그런데 12-10 실물에서 바퀴가 찌그러진 캔을 밟아 odom이 약 20 cm 튀어서 다시 넣었습니다.

정지점 계획과 둘러보기도 12-10 실물 기록으로 고쳤습니다.
- 둘러보기 거리를 0.45-1.10 m에서 0.45-0.85 m로 줄였습니다. 정지점이 3곳(사이 0.64-0.70 m)이라 가는 길에 물품을 치고, 도착하면 물품이 너무 가까웠습니다. 지금 지도에서는 정지점 5곳에 바닥 95 %를 봅니다. 그동안 순찰에서 손목으로 찾은 7번은 모두 0.85 m 안쪽이었습니다.
- 출발점 모서리에서 9방향 중 2방향이 벽에 막혀 못 돌았습니다. 이제 못 본 방향이 남으면 그쪽으로 돌 수 있게 8-15 cm 앞뒤로 옮긴 뒤(옮겨 가는 바닥이 지도 벽에서 3 cm, 본 물품 중심에서 13 cm, 본 상자 피함) 나머지 방향을 봅니다.

탐지 노드 기록은 `patrol-*/detect/`(`detections.jsonl`, 그린 영상, `tracks.json`)에 남고, 손목 탐지 그림은 `view*_det.jpg`에 남습니다.

`detect`는 창(`tools/detect_view.py`, 시스템 python3)도 같이 띄웁니다. 왼쪽은 그린 Pi 영상(2배)이고, 오른쪽 위는 위에서 본 트랙입니다(앞이 위, Pi 시야 ±31°와 0.85 m를 초록으로 표시). 채운 점은 확인된 트랙, 고리는 아직 확인 전, 회색은 종류 추정, 가로줄은 누움입니다. 오른쪽 아래는 확인 목록과 최근 `+`/`-`입니다. `NOVIEW=1`이면 창을 띄우지 않고, `tools/real_mission.sh view`는 창만 띄웁니다.

```bash
tools/real_mission.sh detect --log ~/waffle_mpx/learning_runs/detect-test   # 탐지만 (RViz에 MarkerArray /item_detector/markers)
tools/real_mission.sh patrol --look-only --detector                         # 순찰 + 주행 중 탐지, 집지는 않음
tools/real_mission.sh patrol --detector --auto
```

`--detector`면 정밀 접근(`precise_dock.py --detector`)도 같은 검출기로 물품·자세를 정하고, 순찰이 본 물품 종류에 가장 가까운 탐지로 도킹합니다(`run --detector`도 같음).

오프라인 시험은 `python3 -m pytest learning/test_item_detector.py`입니다. 확인한 것은 다음과 같습니다.
- 원기둥을 Pi 모델로 그려 위치를 다시 구하면 2-3 cm 안으로 돌아옵니다.
- 뎁스 위치, 마스크 매칭, 트랙 합치기(다른 종류는 따로, 한 프레임 두 캔은 따로), 시야 판정, 사라진 트랙 삭제.
