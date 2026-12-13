# 04. ROS 2 bag 기록 · 재현

> 발제문 ⑪: 한 회차의 영상 · 지시 · 모델 원출력 · TF · 실행 상태를 같은 회차로 맞춘다. 그다음 **다른 팀원**이 bag을 재생해, 저장된 출력으로 대상 선택 · 보류, 명령 전송 · 거부, 완료 판정을 다시 계산하고 원 회차와 대조한다. 모델 재추론은 선택 사항이다.

## 1. 현재 상태

> 진행: [이슈 #5](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5) "테스트 중 나온 bag 저장" — 담당 온창범(2026-12-12 등록).


| 항목 | 상태 | 근거 (`ros2_ws/src/lessons/13-react/` 기준) |
|---|---|---|
| 녹화 도구 | 있음: `dataset_rec_v1/rec_bag.py`. 시작 전 검사 → `ros2 bag record -s mcap` → 끝난 뒤 검사(개수 · 간격 · 시각 역행) | `dataset_rec_v1/README.md` |
| 도구 시험 | 모의 도메인 78에서 58/58 PASS, D2 뒤 60/60 | `../../artifacts/dataset_rec_v1/test_runs/` |
| **실물 녹화** | **0회.** 미션 · 자동 교사는 bag을 녹화하지 않고, 2 Hz jpg · png · json을 따로 저장한다 | `DATASET_REC_V1_REPORT_20261210.md`, `AUTO_TEACH2_REQUEST_20261210.md` §9 |
| 미션 bag 녹화 (2026-12-12 추가) | `mission_run_v2/mission_all.sh bag` — 미션과 같이 5번 탭에서 녹화. 모의 도메인 78 시험 PASS. 실물 평가 회차 R1 ~ R4와 무효 R3V2 · R4V 녹화 6회(카메라 영상 0장, [results/bags/](results/bags/README.md)) | `mission_run_v2/test_mission_bag.sh`, `MISSION_BAG_REQUEST_20261212.md` |
| 재생 재계산 스크립트 | **없음.** 지금 있는 "재생" 회귀는 bag이 아니라 사진 메타 JSON을 search_spin 함수에 다시 넣는 방식이다 | `../../artifacts/bin_tag_v1/tag_replay.py`, `../../artifacts/*/replay_*.py` |

## 2. 녹화 도구가 담는 토픽

`dataset_rec_v1/spec.py` 기준이다.

| 토픽 | 내용 |
|---|---|
| `/camera/color/image_raw/compressed` | D435 컬러 640×360 JPEG |
| `/camera/aligned_depth_to_color/image_raw/compressed` | 정렬 깊이 PNG16 |
| `/camera/color/camera_info` | 내부값 |
| `/joint_states`, `/odom` | 상태 |
| `/cmd_vel`, `/tf_static` | 기록만 |

- 녹화 중에는 카메라 fps를 녹화 fps(기본 15)와 같게 켜야 한다. 다르면 시작 전 검사가 거부한다.
- 이름은 `r23_<장면>_m<모드>_<YYMMDD_HHMMSS>`다.
- bag 폴더에 `meta.yaml`, `bag_info.txt`(`ros2 bag info` 결과), `README_bag.txt`(재생 명령), URDF 사본이 같이 생긴다.

**발제문 재현에 모자란 토픽**:
- 대상 판단 원출력: `/yolo_item/request`, `/yolo_item/result`
- 행동 명령: `/robot_task`, `/arm_controller/joint_trajectory`, `/gripper_controller/joint_trajectory`
- 위치 · 정지 판단: `/tf`, `/scan`

**결정(v1)**: 평가 회차는 아래 §3처럼 `ros2 bag record`로 위 토픽을 모두 녹화한다([이슈 #5](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5)).

## 3. 평가 회차 녹화 절차

### 3-1. 미션과 같이 녹화 (권장, `mission_all.sh bag`)

```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh bag         # 키보드
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh voice bag   # 말
```

- 5번 탭 'bag 녹화'가 launch를 확인한 뒤 PC `~/bags/mission_<시각>/`에 mcap으로 녹화한다. 4번 탭(대화)을 q로 끝내면 저절로 멈춘다.
- 녹화 토픽: 아래 목록 + `/mission/event`.
  - `/mission/event`(std_msgs/String, JSON 한 줄)에는 지시 원문, LLM 출력, 미션 명령, 종료 코드가 들어간다.
  - 원본은 PC `talk.jsonl` · `mission.jsonl`이다.
- **카메라 영상 토픽 이름이 원래와 다르다:** `/mission_bag/color/image_raw/compressed`, 15 fps(`P3_BAG_FPS`, 0.5 ~ 30).
  - 카메라 launch는 30 fps 그대로라 미션 입력은 같다.
  - PC가 원래 토픽을 받아 header 시각 간격으로 골라 다시 낸다. 이미지 바이트는 그대로다.
  - `P3_BAG_FPS=30`이면 원래 토픽 이름으로 녹화한다.
  - 깊이는 `P3_BAG_DEPTH=1`일 때만 녹화한다(`/mission_bag/aligned_depth_to_color/...`).
- 끝나면 같은 폴더에 다음이 생긴다:
  - `bag_info.txt`, `README_bag.txt`(재생 명령)
  - `pi_health.json`: 녹화 앞뒤 Pi CPU · overrun
  - `records/`: talk · mission jsonl, Pi `pick_<RUN>.json` · `console_<RUN>.log`
  - 탭에 주요 토픽 개수가 나오고, 0개면 경고한다.

### 3-2. 손으로 녹화 (참고)

> 주의: ROS 2 Lyrical의 `ros2 bag record`는 토픽을 위치 인자로 주면 `unrecognized arguments`로 거부한다. 반드시 `--topics`를 붙인다(2026-12-12 PC에서 확인).

PC에서 미션과 같은 도메인으로 녹화한다. 녹화기는 아무것도 발행하지 않는다.

```bash
source ~/waffle-mpx-lyrical/tools/lyrical_env.bash   # 또는 $R/tools/lyrical_env.bash
export ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ROUND=E-20261213-01   # 시작 전에 정한 회차 ID
ros2 bag record -s mcap -o ~/bags/${ROUND} --disable-keyboard-controls --topics \
  /camera/color/image_raw/compressed /camera/aligned_depth_to_color/image_raw/compressed /camera/color/camera_info \
  /joint_states /odom /tf /tf_static /scan \
  /robot_task /cmd_vel /arm_controller/joint_trajectory /gripper_controller/joint_trajectory \
  /yolo_item/request /yolo_item/result
# 다른 터미널에서 mission_run.py --run … 실행, 끝나면 Ctrl+C
ros2 bag info ~/bags/${ROUND} > ~/bags/${ROUND}/bag_info.txt
# 저장소에는 텍스트만 올린다(mcap은 .gitignore): docs/results/bags/${ROUND}/bag_info.txt + 팀 노션 링크
mkdir -p docs/results/bags/${ROUND} && cp ~/bags/${ROUND}/bag_info.txt docs/results/bags/${ROUND}/
```

- Wi-Fi 대역이 모자라면 카메라 수신이 떨어질 수 있다. 시작 전에 `ros2 topic hz`로 확인한다.
- bag은 크기 때문에 git에 넣지 않는다(`.gitignore`의 `*.mcap`). [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)에 올리고, 회차 ID와 해당 장면 시각을 함께 적는다.
- 같은 회차의 Pi `pick_<RUN>.json`, 사진 폴더, PC `mission.jsonl`도 같은 링크 폴더에 둔다.

## 4. 재생 · 재계산 절차 (다른 팀원이 수행)

```bash
ros2 bag info <bag>
ros2 bag play <bag> --clock        # 재생
```

재계산할 항목은 다음과 같다. 원 회차 결과와 다시 계산한 결과를 표로 대조하고, 단순히 재생만 한 값은 따로 표시한다.

| 항목 | 입력 (bag 안 + Pi 기록) | 다시 계산하는 코드 | 원 회차와 비교 |
|---|---|---|---|
| 대상 선택 · 보류 | `/yolo_item/request`(req · stamp, 보낸 시각), `/yolo_item/result`(저장된 YOLO 출력, 받은 시각) + `pick_<RUN>.json`의 `yolo.per_frame[].roi`(깊이 ROI. 결과 토픽에는 없다) | `L/demo_nav_pick_test_20261207/pi/yolo_check.py`의 `check_result` → `frame_verdict` → `candidate_verdict`. 한 장: 같은 클래스, conf ≥ 0.62, ROI 덮음 ≥ 0.5면 맞음 · 다른 클래스가 그렇게 덮으면 다른 물품. 후보: 3장 중 맞음 2 → 통과, 다른 물품 2 → 뺌, 그 밖 → 뺌. **그 전에** 한 장이라도 2.0 s 안에 안 왔거나 req · stamp · 모델(`826d588a`) · τ · 해상도가 다르면 후보 전체를 뺀다(fail-closed) | 통과 · 다른 물품 · 확인 안 됨 · fail, `pick_<RUN>.json`의 `yolo.verdict` |
| 명령 전송 · 거부 | `/robot_task`, `/scan`, `/cmd_vel`(Pi가 실제로 낸 값, 20 Hz) | `L/demo_nav_pick_test_20261207/pi/pi_exec_cont.py`(SPEED-X2 판. `L/pi_exec_cont.py`는 옛 판 0.08 / 0.20). `twist`만 ±0.16 m/s · ±0.40 rad/s로 자르고, 전진 · 후진은 0.08 m/s, 회전은 0.20 rad/s 고정. 정지: 움직일 때만, 진행 방향 ±20° 구역의 세 번째 가까운 점(0.22 m 이하 무시) < 0.30 m, 0.30 ~ 0.70 m는 감속(× max(0.3, (d − 0.30) / 0.40)), `/scan` 1 s 끊김. lease: twist 0.6 s, 전진 8 s. 램프 0.25 m/s² · 1.5 rad/s²(정지는 즉시) | 정지 여부 · 시각, 전송값(`/cmd_vel`). 정지 사유는 토픽이 아니라 Pi 로그로만 남는다 |
| 완료 판정 | 넣기 직전 `/tf`(link1 ← odom), `/joint_states` + `pick_<RUN>.json`의 `bin_reloc_used`(라이다로 다시 맞춘 수거함 중심 · 방향) · `bin_final`. 넣은 뒤 컬러 · 깊이 | `search_spin.deliver`: `inside` = 잡은 x − 수거함 앞 끝의 link1 x, `lateral` = 앞 끝의 link1 y. `inside` < 0.03 m 또는 `|lateral − tip_y|` > 0.12 − 물품 반폭 − 0.02(`drop_lateral_ok`, `tip_y`는 관절 FK)면 놓지 않음 / 사진 `binafter` 판정 | 종료 코드 · `inside` · `lateral` |

- Pi에 깔린 `pi_exec_cont.py`는 `mission_run.py`의 `APPROVED_PI_SHA` 대조 목록에 없다. 평가 회차마다 Pi 파일의 sha256을 `eval_rounds.csv` `notes`에 적는다(재계산할 판을 고르기 위해).
- 정지 사유를 bag에 남기려면 `/rosout`도 녹화한다(Pi `pi_exec` 로그 `BLOCK: …`, 1 s에 한 번).
- 팔을 더 뻗은 회차는 `inside`가 측정값이 아니라 뻗은 목표값(`want − 앞 끝 x`)으로 기록된다. 재계산은 뻗기 전 값을 내므로 이 회차는 따로 표시한다.
- 재계산 스크립트(`docs/tools/replay_check.py`)는 첫 평가 bag이 생기면 그 토픽 형식에 맞춰 만든다(재현 담당 김민식, 2026-12-13 R1 ~ R4 재현 완료. 재계산 스크립트 · 출력은 [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)에 올린다. bag은 [이슈 #5](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/5)).
- 3D 좌표를 기록에서 그대로 쓰면 "3D 결과 재생"으로, 원본 센서로 검출기를 다시 돌리면 "3D 검출 재실행"으로 구분해 적는다.

## 5. 재현 결과표

| 원 회차 ID | bag 링크 | 재생한 사람 | 항목 | 원 결과 | 재계산 결과 | 일치 | 단순 재생 / 재계산 | 한계 |
|---|---|---|---|---|---|---|---|---|
| E-20261213-R1 ~ R4 | [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) | 김민식 | 대상 선택 · 보류 | `pick_<RUN>.json`의 `yolo.verdict` | 김민식 재계산([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)) | **일치** | 재계산 | 깊이 후보 생성은 재실행하지 않음(3D 결과 재생). 받은 시각은 PC 녹화 시각이라 Pi가 받은 시각과 조금 다르다 → 2.0 s 경계 근처 장은 따로 표시 |
| E-20261213-R1 ~ R4 | [팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47) | 김민식 | 명령 전송 · 거부 · 전송값 | Pi 로그 정지 · 막힘(종료 5 등) | 김민식 재계산([팀 노션](https://app.notion.com/p/teamsparta/B-_M-O-4252dc3ef5148051a811fa64e3810f47)) | **일치** | 재계산 | `/scan` 15 Hz 녹화면 정지 시점이 1프레임(약 0.07 s) 어긋날 수 있음. Pi 20 Hz 루프 시각은 bag에 없어 샘플 단위로는 맞추지 않는다 |
| E-20261213-R1 ~ R4 | — | 김민식 | 배치 · 그리퍼 분리 판정 | 넣은 물품 0 | **대상 없음** | — | — | tf 보간 차이, 분리 자동 판정 코드 없음, 수거함 위치는 Pi 기록(`bin_reloc_used`)을 그대로 씀 |
