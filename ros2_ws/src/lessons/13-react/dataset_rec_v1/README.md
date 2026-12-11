# dataset_rec_v1 — 팀 설계안2 녹화·보정·기준 사진 도구 (DATASET-REC-01, 2026-12-10)

Lv3 DATASET-REC-01 조건부 승인(12-09, 코드·모의만) 범위로 만들었다. **실물 녹화는 따로 Lv3 요청이 필요하다.** 녹화 도구는 아무 토픽도 발행하지 않고(D3: ROS 기반 토픽만), `/cmd_vel`은 기록만 한다.

## 파일
| 파일 | 하는 일 |
|---|---|
| `spec.py` | 고정값과 판정 함수(순수 함수). fps 15/30, 해상도, JPEG 60, png, Q3 기준값 |
| `ros_io.py` | 구독·파라미터 읽기와 쓰기(`--set-jpeg` 때만)·그래프 조회 |
| `rec_bag.py` | R1 녹화기: 시작 전 검사 → `ros2 bag record -s mcap`(PC 디스크) → 끝난 뒤 검사 |
| `calib_board.py` | R2 체커보드: 인쇄 그림·사진 자동 저장(구독만)·보정 yaml |
| `ref_check.py` | R3 기준 자리 사진: 처음 2회 저장 / 데이터 날마다 비교 |
| `pi_health.py` | D2(12-11): 녹화 전·후 Pi CPU·loadavg·top과 ros2_control overrun(최대·200 ms 초과 수·직전 같은 길이 비교)을 ssh로 읽기만 해서 `meta.yaml` `pi_health`에 남김. 녹화를 막지 않음(못 읽으면 ok false·이유, 0으로 안 적음). `--pi`, `--pi-log-dir`(기본 /dev/shm/ros_log), `--no-pi-health` |
| `fake_pub.py`, `synth.py` | 시험 전용: 모의 도메인 77/78 LOCALHOST에서만 도는 가짜 카메라, 합성 체커보드 |
| `test_dataset_rec.py` | R4 시험(순수·보정·기준·모의 ROS) |

## 속도 (사용자 12-10)
- 카메라 launch는 30 fps(팀 통일)다. 팀은 rosbag을 15 Hz로 해도 된다고 했다(용량 때문).
- 녹화기는 `--fps 15|30`이고 기본값은 15다.
- **녹화하는 동안에는 카메라를 같은 fps로 켜야 한다.** 녹화기는 메시지를 버리지 않는다. 그러니 15로 녹화하려면 카메라 프로파일을 640,360,15 / 424,240,15로 켠다. 다르면 시작 전 검사가 거부한다.
- 실제 수신이 0.9×fps보다 낮으면 거부한다. 예를 들어 와이파이 대역 때문에 낮아질 수 있다. 이때는 낮추지 말고 사용자에게 알린다.

## 쓰는 법 (실물은 Lv3 승인 뒤)
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react/dataset_rec_v1 && source ../../../tools/lyrical_env.bash
python3 calib_board.py board --out board_9x6_25mm_A4.png        # A4 가로 100 % 인쇄, 칸 25 mm 확인
python3 calib_board.py snap --topic /camera/color/image_raw/compressed --out ~/calib_d435_$(date +%m%d)   # 보드를 여러 자세로
python3 calib_board.py calib ~/calib_d435_MMDD --camera d435_color --out calib/d435_640x360.yaml --driver-info drv.json
python3 ref_check.py save  --camera d435      # 처음 1회(팔이 이미 접힌 상태에서만, 접기 명령 금지)
python3 ref_check.py check --camera d435      # 데이터 찍는 날마다
python3 rec_bag.py --scene reproduce --mode 0 --position "front 25cm" --floor carpet --light ceiling --secs 5 --calib-yaml calib/d435_640x360.yaml
```
- 장면은 reproduce/approach/grasp_try/drive/diversity, 모드는 0~7이다. 파일 이름은 `r23_<장면>_m<모드>_<YYMMDD_HHMMSS>`다.
- bag 폴더에는 다음이 생긴다: mcap, `meta.yaml`, `bag_info.txt`, `README_bag.txt`(재생 명령), `robot_description.urdf`(Q1), `recorder_output.txt`. 끝난 뒤 검사에 실패하면 `FAILED`가 생긴다. bag은 지우지 않는다.
- 거부된 시작 전 검사는 `<out>/_refused/<이름>_preflight.json`에 남는다. 이때는 아무것도 녹화되지 않는다.
- 종료 코드: 0 녹화·검사 통과 / 1 거부(녹화 없음) / 3 녹화했으나 FAILED / 2 ROS·사용법 오류.

## 시험
```bash
source ../../../tools/lyrical_env.bash && python3 test_dataset_rec.py          # 모의 ROS 포함(도메인 78, 몇 분)
python3 test_dataset_rec.py --no-ros                                          # 순수·보정·기준만
python3 test_pi_health.py                                                     # D2 Pi 기록 순수 시험
```
