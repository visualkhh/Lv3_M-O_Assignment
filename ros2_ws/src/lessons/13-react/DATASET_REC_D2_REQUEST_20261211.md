# DATASET-REC-01 D2 — 녹화 중 Pi CPU·ros2_control 지연 기록 (12-11, 「VLA 261210 4」)

사용자: "미리 D해도 되잖아. D도 마저 진행하고 멈춤 유지로 해." 코드·모의만 했다. 실물·Pi 0, 녹화 0.

## 0. Lv3 D2 원문 요지 (DATASET_REC_V1_REPORT_20261210.md 80행)
"Pi ros2_control overrun 최대값과 200 ms 초과 수(launch 로그 grep), Pi CPU(top -b -n1 또는 /proc/loadavg 녹화 전후)를 기록한다. 12-10 집기 launch에서 약 1 s마다 1번 140~156 ms(Write 약 131 ms)를 관측했다." 같은 보고서 105행에 따르면 실물 녹화 요청에는 이 기록 방법이 들어가야 한다.

## 1. 만든 것
| 파일 | SHA | 하는 일 |
|---|---|---|
| `dataset_rec_v1/pi_health.py` | ea6252b8 | PC에서 ssh로 읽기만: 녹화 전·후 Pi 시각·/proc/loadavg·/proc/stat cpu 줄·`top -b -n1 \| head -15`, 녹화 뒤 ros2_control overrun 줄 |
| `dataset_rec_v1/rec_bag.py` | aef8b19a (전 fe5e332b) | 녹화 시작 직전 before, 녹화기 멈춘 뒤 after → `meta.yaml`의 `pi_health`와 화면 한 줄. diff `DATASET_REC_D2_rec_bag_fe5e332b_to_new.diff` |
| `dataset_rec_v1/test_pi_health.py` | 0954cb95 | 순수 시험 19 |
| `dataset_rec_v1/test_dataset_rec.py` | d89353df | 모의 ROS 시험에 I22·I23 추가, 기존 모의 녹화는 `--no-pi-health` |

**기록하는 값 (`meta.yaml` pi_health):**
- `cpu_busy_pct`: 녹화 구간 Pi CPU 사용률. /proc/stat 차이로 계산하고, idle과 iowait은 쉼으로 센다.
- `loadavg_before_after`, `before.top`, `after.top`
- `overrun`: 녹화 구간(Pi 시계 기준)의 횟수, 분당 횟수, 최대 ms, 200 ms 초과 수, missed cycles 합
- `overrun_before_same_length`: 녹화 직전 같은 길이 구간의 같은 값(비교용)
- `overrun_source`·`overrun_files`·`log_dir`

**overrun 읽기:**
- 실제 Pi 로그 문구에 맞췄다(`artifacts/orbit_real_v1/still_v2t/ros_log/ros2_control_node_*.log`, 344줄을 grep 수와 같게 읽음, 시험 1).
- `ROS_LOG_DIR`(기본 `/dev/shm/ros_log`, make_demo_launch 시작 스크립트가 export하는 값) 바로 아래 `ros2_control_node_*.log`만 쓴다. 없을 때만 `launch.log`를 쓴다. 같은 줄이 두 곳에 찍히므로 두 번 세지 않으려는 것이다.

**바꾸지 않은 것·정한 원칙:**
- 읽기만 한다. Pi에 쓰기·프로세스 종료·설정 변경·ros2 명령이 없다(시험 4가 명령 문자열로 확인).
- **녹화를 막지 않는다.** Pi를 못 읽거나 로그가 없으면 `ok: false`와 이유만 남긴다. overrun 수는 0으로 적지 않고 None으로 둔다. 새 거부 조건을 만들지 않았다.
- 시각 비교는 Pi `date +%s.%N` 하나로만 한다. PC·Pi 시계 차이는 영향이 없다.
- ssh는 `BatchMode=yes`, `ConnectTimeout=5`, 한 번에 20 s 상한이다.
- `--pi`(기본 P3_PI 또는 pa23@pa23.local), `--pi-log-dir`, `--no-pi-health`(모의 시험용).

## 2. 시험
- `python3 lessons/13-react/dataset_rec_v1/test_pi_health.py` → 19 PASS
  - 실제 Pi 로그 줄 수·첫 값(181.761585 ms, missed 10)
  - 구간 요약
  - CPU 계산
  - ros2_control 로그 우선 / launch.log 대체 / 로그 없음 → None
  - 녹화 전·뒤·로그 읽기 실패 → ok false와 이유
  - 읽기 전용
  - rec_bag 순서(before → 녹화 시작 → 멈춤 → after)
  - Pi를 못 읽어도 녹화 거부 안 함
- `source tools/lyrical_env.bash && python3 lessons/13-react/dataset_rec_v1/test_dataset_rec.py` → 60/60 PASS. 모의 도메인 78 LOCALHOST.
  - I22: 가짜 ssh로 구간 안 overrun 1번(250.5 ms, 200 초과 1), 직전 구간 0번, CPU 기록
  - I23: 없는 Pi 주소면 녹화는 rc 0, pi_health ok false와 이유, overrun 숫자 없음
  - 기존 I1~I21은 그대로 통과

## 3. 질문
- **Q1.** 이 기록 방법으로 D2를 충족하는가? 실물 녹화 요청(바퀴 장면 전, 15 fps 카메라 launch와 함께)은 사용자가 녹화할 때 따로 낸다.
- **Q2.** 기록만 하고 녹화를 막지 않는 것이 맞는가? 판정 기준(예: 200 ms 초과 몇 번이면 FAILED)은 만들지 않았다. 정하려면 실물 기준선(12-10 약 1 s마다 140~156 ms)을 본 뒤 Lv3·사용자가 정한다.
