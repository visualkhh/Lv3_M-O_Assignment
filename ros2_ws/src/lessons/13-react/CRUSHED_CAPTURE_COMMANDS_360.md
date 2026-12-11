# 찌그러진 물품 촬영 명령 — 640×360 (12-09 밤, CAPTURE-360)

> **Lv3 CAPTURE-360-01 조건부 승인(12-09 밤): Pi 설치 1회 + 사용자 촬영 5회.** 조건 C1~C5는 아래 해당 단계에 적었다. 설치 스크립트 `install_capture360_to_pi.sh` **fc4a5df4**(C1: Pi capture_urdf c5889d80 대조), 파일 묶음 SHA256SUMS da6ba62f.

> 이전 명령서 [CRUSHED_CAPTURE_COMMANDS.md](CRUSHED_CAPTURE_COMMANDS.md)(640×480)와 **같은 순서·같은 옵션**이다. 바뀐 것은 세 가지뿐이다.
> 1. 촬영 폴더가 `~/p3_capture_360`이다(Pi). 원래 `~/p3_capture_runtime_v13l`은 그대로 두고, 펴기만 거기서 한다.
> 2. launch가 `start_capture_360.sh`다. D435 컬러 640×360@30, 깊이 424×240@30(컬러에 정렬 → 저장은 640×360)로 고정한다.
> 3. PC 복사 폴더가 `artifacts/orbit_multi_360/`다(480 자료와 섞지 않음).
>
> - **Lv3 승인 뒤**, 사용자가 "로봇 사용 가능"이라고 한 뒤 사용자가 실행한다.
> - **매 실행 뒤 바로 4번(복사→수 비교→Pi 비우기)**을 한다. Pi 전원을 끄면 사진이 지워진다.
> - 이상이 생기면: Ctrl+C → 팔을 아래에서 받친다 → 전원을 끈다 → 보고한다. 같은 명령을 다시 돌리지 않는다.
> - 고정 설정(사용자 12-09): D435 컬러 640×360, 깊이 424×240, Pi 카메라 400×300, 모두 30 fps. (사용자가 적은 "424×280"은 D435에 없는 모드라 424×240으로 했다. 공장 모드 목록 `artifacts/meas_20261209/d435_intrinsics_20261209T155226.txt`.)
> - Pi 카메라는 이 촬영에서 쓰지 않는다(사용자 12-09 "Pi 카메라 안 씀"). 400×300@30은 팀 규격으로만 기록한다.

## 이번에 찍을 것 (사용자 12-09 밤)
- 지난번 캔(crushed1)은 균형이 안 잡혀 세울 수 없었다 → 캔은 새로 두 모양.

| 묶음 | 물품 이름(`--item`) | 자세 | 비고 |
|---|---|---|---|
| A 캔 | `coke250_crushed2` | standing | 새 모양 |
| A 캔 | `coke250_crushed2` | lying | 같은 캔 |
| A 캔 | `coke250_crushed3` | standing | 또 다른 모양 |
| B 팩 | `chocoemong190_choco_crushed2` | standing | 새 모양 |
| B 팩 | `chocoemong190_choco_crushed2` | lying | 같은 팩 |

- 원래 물품은 그대로 둔다. 모양마다 **휴대폰 사진 1장과 한 줄 설명**(예: "캔 위쪽 1/3 비틀어 눌림, 높이 −1.5 cm, 세우면 섬").
- 물품은 차체 **왼쪽 옆 약 0.60 m**에 둔다. 그리퍼는 12-09와 같게(펴기 도구 그대로) 둔다.
- 날짜와 바닥을 따로 알려 준다(예: "다른 날, 같은 바닥"). 둘 다 12-07과 다를 때만 "독립 검증용"이다.

## 0. 처음 한 번: PC → Pi 설치 (로봇 켠 뒤, PC)
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/capture360/install_capture360_to_pi.sh
```
- 마지막 줄이 `완료: Pi ~/p3_capture_360 = v13l 사본 + 360 파일 8개(SHA256SUMS 일치)`여야 한다. "중단"이 나오면 촬영하지 않고 그 줄을 보고한다.
- 이미 `~/p3_capture_360`이 있으면 스크립트가 멈춘다(덮어쓰지 않음). 두 번째 촬영 날부터는 0번을 건너뛴다.
- **Lv3 C2: 스크립트는 1회만 실행한다.** 복사·SHA 확인 단계에서 실패해 `~/p3_capture_360`이 반쯤 남아도 **손으로 지우거나 다시 돌리지 말고** 출력 그대로 보고한다. v13l·v2t는 읽기만 한다.

## 1. 펴기·launch (Pi, 묶음마다 처음부터)
> 12-09 Lv3 주의 그대로: 펴기 경로 충돌 계산에 차체 Pi 카메라·브래킷이 없다. 펴는 동안 팔을 눈으로 보고 Ctrl+C 준비. **접기 명령은 쓰지 않는다.**
```bash
bash ~/p3_capture_runtime_v13l/unfold_only_v13m.sh
```
```bash
bash ~/p3_capture_360/start_capture_360.sh
```
**1-1. 카메라 설정 확인 (Pi, 새 터미널, launch가 뜬 뒤 1회):**
```bash
source ~/p3_capture_360/capture_env_v2t.bash && python3 ~/p3_capture_360/check_cam_360.py
```
- 마지막 줄 `RESULT OK — fixed settings`일 때만 찍는다. `FAIL`이면 찍지 않고 출력 전체를 보고한다.
- `WARN … Hz`는 멈추지 않는다(촬영은 4 Hz로 저장). **그 Hz를 회차 기록에 남긴다**(Lv3 C4). launch를 다시 켤 때마다 1-1을 다시 한다.

## 2. 감시 (PC)
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml python3 arm_watch.py
```

## 3. 촬영 (Pi) — 매번 `--dry`를 먼저 돌리고, 통과하면 `--dry`를 빼고 같은 줄을 다시 돌린다
**Lv3 C3 (매 회차 시작 전):** 2번 arm_watch(f9e77a42, 12-11 처짐은 컨트롤러 명령 대비·Lv3 CODEX-AUDIT-EH-01, 이전 aa2b2f18·1129ea5f)가 촬영 내내 켜져 있어야 한다. 회차를 시작하기 전에 자동 측정 전압이 **12.0 V 이상**이고, arm_watch에 **'값 안 옴'이나 전류 경고가 없어야** 한다. 하나라도 어긋나면 그 회차는 시작하지 않고, 팔을 받친 뒤 정상 종료하고 끈다. 펴기 1회에 캔 3회까지 허용(사용자 12-09 "편 팔 시간 제한 없음"). 눈 감시·Ctrl+C 준비는 그대로(접기 금지는 12-10 밤 Lv3 FOLD-UNBAN-01로 삭제 — 접기는 smooth --to fold_stop, S′ 뒤 받치고 끄기).

**Lv3 C5 (첫 회차가 끝나면 다음 회차 전에, PC에서 4번 복사 뒤):** 아래가 모두 맞아야 다음 회차를 한다. 하나라도 다르면 멈추고 보고.
- **PC 터미널에서** 실행한다(Pi 창에서 돌리면 폴더가 없어 IndexError가 난다). 가장 최근에 복사한 `run_*` 폴더를 스스로 찾는다.
- 12-10 정정: 예전 줄은 4-1의 `$D`에 기대고, 깊이 형식을 PIL dtype으로 보여 줬다. PIL 10.2는 16-bit PNG를 int32로 읽어 헷갈렸다. 이제 PNG 머리의 비트 수를 직접 읽는다(판정 기준은 같다).
```bash
cd ~/waffle-mpx-lyrical && D=$(ls -d artifacts/orbit_multi_360/run_* | tail -1) && python3 -c "import glob,sys;from PIL import Image;d=sorted(glob.glob(sys.argv[1]+'/*/'))[-1];r=sorted(glob.glob(d+'rgb/*.png'))[0];z=sorted(glob.glob(d+'depth/*.png'))[0];print(d);print('컬러',Image.open(r).size,'(640, 360)이어야');print('깊이',Image.open(z).size,open(z,'rb').read(25)[24],'bit','(640, 360) 16 bit이어야');print('장 수',sum(1 for _ in open(d+'frames.jsonl')))" "$D" && ssh pa23@pa23.local 'df -h / /dev/shm | tail -2'
```

**12-10 Lv3 디스크 조건 (회차 시작 전마다, PC에서):**
```bash
ssh pa23@pa23.local 'df -m / /dev/shm | tail -2; free -m | head -2'
```
- `/` 남은 MB(넷째 칸)가 **1000 이상**이어야 한다(12-10 낮 1145).
- `/dev/shm` 남은 MB가 **1350 이상**이어야 한다. 가장 큰 회차(캔 crushed2 눕힘 797장, Pi에서 약 880 MB)에 ×1.5를 했다. 처음에는 734 MB 기준 1100이었다. 4-3으로 비운 뒤에는 약 1890이다. **즉 4-2 수가 맞고 4-3으로 비운 뒤에만 다음 회차를 시작한다.**
- `/dev/shm`은 RAM이다. `free -m`의 `Mem:` 줄 마지막 칸(available)이 **500 이상**이어야 한다(Lv3 12-10 추가).
- 하나라도 미만이면 촬영하지 않고 보고한다. 세 값은 회차마다 기록한다.
- Pi `/`에서 아무것도 지우지 않는다. 지울 대상은 Claude가 목록을 먼저 Lv3에 보고한다.
- (Lv3 12-10 승인: 앞서 `/`에 회차 크기 기준을 건 것은 철회됨.)

**묶음 A (펴기 1회): 캔**

캔 crushed2 세움 (거부되면 `--r-step 0.05`):
```bash
source ~/p3_capture_360/capture_env_v2t.bash && cd ~/p3_capture_360 && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item coke250_crushed2 --orientation standing --obj-radius 0.02 --hz 4 --dry
```
캔 crushed2 눕힘:
```bash
source ~/p3_capture_360/capture_env_v2t.bash && cd ~/p3_capture_360 && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item coke250_crushed2 --orientation lying --obj-radius 0.02 --hz 4 --r-step 0.2 --dry
```
캔 crushed3 세움:
```bash
source ~/p3_capture_360/capture_env_v2t.bash && cd ~/p3_capture_360 && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item coke250_crushed3 --orientation standing --obj-radius 0.02 --hz 4 --dry
```

**묶음 B (펴기 1회): 종이팩**

초코에몽 crushed2 세움:
```bash
source ~/p3_capture_360/capture_env_v2t.bash && cd ~/p3_capture_360 && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item chocoemong190_choco_crushed2 --orientation standing --obj-radius 0.02 --hz 4 --dry
```
초코에몽 crushed2 눕힘:
```bash
source ~/p3_capture_360/capture_env_v2t.bash && cd ~/p3_capture_360 && ROS_LOG_DIR=/dev/shm/ros_log python3 orbit_multi_v1.py --item chocoemong190_choco_crushed2 --orientation lying --obj-radius 0.02 --hz 4 --r-step 0.2 --dry
```

**`--dry`가 거부할 때 (12-09와 같음):**
- "여백 밖": `--r-step`을 줄인다(.2 → .1 → .05 → 0).
- "그리퍼 영역" 또는 "그리퍼 자리": 물품을 약 5 cm 멀리 둔다.
- "저장 공간": 물품을 .60~.65 m에 두고 `--r-step 0.2`. (저장 계산은 480 기준 1.7 MB/장 그대로라 360에서는 실제보다 넉넉히 잡는다.)
  - 12-10 실제: 초코 crushed2 눕힘이 도구 r0 .678 m + `--r-step 0.2`로 필요 1661 MB×1.2 > /dev/shm 한도 1981 MB로 거부됐다(남은 파일 없음). 물품을 그대로 두고 `--r-step 0.15`로 통과했다(필요 1610 MB). 실제 사용량은 약 1.1 MB/장이다.
- "화면 계산 보정"이 150 px(640×480 기준, 360에서는 112 px)를 넘으면 시작하지 않고 보고한다.
- **`camera_info 거부`**가 나오면 찍지 않고 그 줄을 보고한다(360 설정이 안 먹은 것).

## 4. 매 실행 뒤 바로 (PC). 4-1과 4-2는 같은 터미널에서 연달아 실행한다
**4-1. 복사 (480 자료와 다른 폴더):**
```bash
D=~/waffle-mpx-lyrical/artifacts/orbit_multi_360/run_$(date +%m%d_%H%M) && mkdir -p "$D" && scp -r pa23@pa23.local:/dev/shm/orbit_runs/. "$D"/ && echo "$D"
```
**4-2. 수 비교** (Pi와 PC 두 줄씩, 숫자가 같아야 함):
```bash
ssh pa23@pa23.local 'cd /dev/shm/orbit_runs && find . -type f | wc -l && cat */frames.jsonl | wc -l' && (cd "$D" && find . -type f | wc -l && cat */frames.jsonl | wc -l)
```
**4-3. 같을 때만 Pi 비우기:**
```bash
ssh pa23@pa23.local 'rm -r /dev/shm/orbit_runs/*'
```
**4-4. 팔 전류 최대값:**
```bash
python3 -c "import json,glob;p=sorted(glob.glob('$HOME/waffle-mpx-lyrical/artifacts/arm_watch/watch_*.jsonl'))[-1];L=[json.loads(x) for x in open(p)];print(p);print('팔 전류 최대 mA',[max(abs(l['ma'][i]) for l in L if l['ma'][i]==l['ma'][i]) for i in range(4)]);print('전압',sorted({l['volt'] for l in L if l['volt']})[:1] or '없음(ROS로 안 나옴)')"
```

## 5. 끝낼 때
launch를 Ctrl+C로 한 번 끈다 → 팔을 받친다 → 전원을 끈다.

알려 줄 것:
- 폴더(`artifacts/orbit_multi_360/run_…`)
- 각 실행의 끝 각도·장 수, 멈췄다면 그 이유
- 1-1 카메라 확인의 `RESULT` 줄과 Hz 숫자
- 펴기 횟수·시간, 전압(모르면 모른다고)
- 모양마다 휴대폰 사진과 한 줄 설명, 날짜·바닥

## 촬영 뒤 (Claude, 묻지 않고 진행 — Lv3 CRUSHED-INDEX 규칙과 같음)
`make_gripper_mask_360.py` → `crushed_index_v3_360.py rules` → `draft` → 사용자 상자 검토(`crushed_box_review_v3_360.py`, 포트 8767) → `final` → extract 전 Lv3 보고.
