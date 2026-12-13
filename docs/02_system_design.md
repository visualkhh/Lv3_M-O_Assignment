# 02. 시스템 설계

> 기준: `ros2_ws/src/lessons/13-react/` (온창범 구현, 2026-12-11). 아래 경로는 모두 이 폴더 기준이다.

## 1. 구조도

```mermaid
flowchart LR
  subgraph PC["PC"]
    LLM["mission_run_v2/llm_mission.py<br/>말 → gemma4:e4b(Ollama) → 행동 하나 · 되묻기 · talk.jsonl"]
    MR["mission_run_v2/mission_run.py<br/>작업 지시 --items · SHA 대조 · 판정 · mission.jsonl"]
    YOLO["yolo_item/yolo_item_node.py<br/>YOLO11n 5클래스 · τ 0.62 · CPU"]
    AW["arm_watch.py<br/>팔 감시(표시만)"]
  end
  subgraph PI["Raspberry Pi (ROS 2 Lyrical, domain 23)"]
    SS["demo_nav_pick_test_20261207/pi/search_spin.py<br/>찾기·3D 위치·접근·집기·운반·넣기"]
    EX["pi_exec_cont.py<br/>/robot_task → /cmd_vel · 라이다 정지"]
    RC["ros2_control_node<br/>diff_drive · arm · gripper 컨트롤러"]
    CAM["realsense2_camera (손목 D435)"]
    LID["coin_d4_driver (LiDAR)"]
    RSP["robot_state_publisher + joint_frames_relay"]
  end
  OCR["OpenCR (공식 펌웨어)<br/>바퀴 · XM430 서보"]

  LLM -- "mission_run.main(--items …)" --> MR
  LLM -- "ssh: search_spin --turn / --move" --> SS
  MR -- "ssh: search_spin --pick --bin --item X" --> SS
  SS -- "종료 코드 · pick_RUN.json" --> MR
  SS -- "/yolo_item/request (CompressedImage)" --> YOLO
  YOLO -- "/yolo_item/result (String JSON)" --> SS
  CAM -- "/camera/color/image_raw<br/>/camera/aligned_depth_to_color/image_raw<br/>/camera/color/camera_info" --> SS
  LID -- "/scan" --> SS
  LID -- "/scan" --> EX
  RC -- "/odom · /joint_states" --> SS
  RSP -- "tf" --> SS
  SS -- "/robot_task (String JSON)" --> EX
  EX -- "/cmd_vel (TwistStamped 20 Hz)" --> RC
  SS -- "/arm_controller/joint_trajectory<br/>/gripper_controller/joint_trajectory" --> RC
  RC <--> OCR
  RC -- "/joint_states" --> AW
```

- **입력**:
  - 작업 지시는 사람의 말(터미널 문장)이다. `llm_mission.py`가 로컬 LLM(gemma4:e4b)으로 행동 하나를 고르고, 빈칸은 코드가 되묻는다. 3회차부터는 `vla_skill_v2.py --scene`(e7bea14b)이 말마다 카메라 1장의 PC YOLO 결과를 LLM 입력 앞에 붙인다([01 §8-1](01_mission_map.md#8-1-평가-회차-중-바뀐-코드)). 미션이면 `--items`(물품 키 + `:lying`)로 `mission_run`을 부른다([이슈 #9](https://github.com/visualkhh/Lv3_M-O_Assignment/issues/9)).
  - 영상은 D435 컬러 640×360과 깊이(424×240을 컬러에 정렬, 16UC1 mm)다.
  - 그 밖에 `/scan`, `/odom`, `/joint_states`, tf를 쓴다.
- **출력**:
  - 바퀴 명령은 `/robot_task` → Pi `pi_exec_cont` → `/cmd_vel`로 간다.
  - 팔 · 그리퍼는 `joint_trajectory`로 명령한다.
  - 기록은 `pick_<RUN>.json`, 사진 메타 JSON, `mission.jsonl`에 남는다.
- **원칙**: PC는 `/cmd_vel` · `/robot_task`를 발행하지 않는다. LLM도 바퀴 · 팔에 직접 명령하지 않는다. PC 미션 실행기는 ROS를 쓰지 않고 ssh로 Pi 명령만 부른다. 서비스 · 액션은 쓰지 않고 토픽만 쓴다.
- **Pi launch**: `~/p3_demo_search/start_pick_demo_360.sh`. 생성기는 `demo_nav_pick_test_20261207/pi/make_demo_launch_360.py`다.
  - 띄우는 노드: ros2_control_node(드라이버 overlay v2t), joint_state_broadcaster, diff_drive_controller, arm_controller, gripper_controller, imu_broadcaster, robot_state_publisher, coin_d4_driver, realsense2_camera, joint_frames_relay, pi_exec_cont, pi_arm_exec.

## 2. 모델 · 계산이 맡는 부분

| 기능 | 담당 | 구현 | 실물 경로 사용 |
|---|---|---|---|
| 지시 해석 | 로컬 LLM gemma4:e4b(Ollama, `think=False`, `keep_alive=2h`) + 코드 되묻기(자세 · 라벨 · 맛) | `mission_run_v2/llm_mission.py` | 사용(평가 회차 포함) |
| 대상 판단 | YOLO 확인 + 깊이 규칙 (**VLM 없음**, 튜터 확인 선택 사항) | `search_spin.confirm()`, `yolo_check.py`, `yolo_item/` | 사용 |
| 3D 위치 | D435 깊이 + 핀홀 역투영 + tf → odom | `search_spin.py`, `orbit_auto_roi.find_roi` | 사용 |
| 이동 · 탐색 | odom + 라이다 ICP(LO) + 본 바닥 A* + 기억 표 (**SLAM 지도 · Nav2 미사용**) | `nav_seen.py`, `roam_mem.py` | 사용 |
| 수거함 찾기 · 재고정 | AprilTag(tag36h11) + 라이다 ICP | `search_spin.tag_bins`, `nav_seen.py` | 사용 |
| 집기 · 넣기 | 해석적 IK + 처짐 보정 + 그리퍼 접촉 + 깊이 잡음 판정 | `arm_ik.py`, `search_spin.grasp_tail`, `lying_pick.py`, `lying_grasp.py` | 사용 |
| VLA (바퀴 twist) | SmolVLM2 고정 특징 + 단계별 ridge (계획 v5) | `vla_v1_team_v5.py` | **미사용**(학습 · 실행 전) |

> 발제문 기준 VLA는 필수다. 현재 상태는 [01 §4](01_mission_map.md#4-vla-담당-동작)에 정리했다.

## 3. 공정 순서 (한 물품)

`mission_run.py`가 물품마다 Pi에서 `search_spin.py --pick --item X --orientation O --bin --bin-max-carry 1.5 --bin-tags bin_tags_mission.json --yolo --mem …`을 1회 실행한다. 실물 경로에는 형식을 갖춘 상태 기계가 없고, 아래 순차 단계가 그 역할을 한다.

```mermaid
stateDiagram-v2
  [*] --> SHA대조: mission_run --run
  SHA대조 --> 처음보기: --first-view (turn 31° → move 0.583 → turn −31°)
  SHA대조 --> 수거함찾기
  처음보기 --> 수거함찾기
  수거함찾기 --> 물품찾기: AprilTag로 수거함 위치 기억(보기 자세 j4 −0.20)
  수거함찾기 --> 종료3: 못 찾음
  물품찾기 --> 다시재기: 깊이 후보 3장 + YOLO 2/3 통과
  물품찾기 --> 종료3: 3바퀴 안에 없음
  다시재기 --> 집기: link1 앞 0.42 m에서 재측정 → 0.30 m까지 odom 직진
  다시재기 --> 종료14: 재측정 실패
  집기 --> 운반: 들기 후 잡음 판정 통과
  집기 --> 종료9: 빈손
  운반 --> 정렬점: 운반 자세 · 라이다 확인 → 지나온 길 / 본 바닥 A*
  운반 --> 종료11_12: 든 물품이 라이다에 보임 / 길이 초과 → 내려놓음
  정렬점 --> 넣기: 라이다 ICP 재고정(≤0.20 m · 10°)
  정렬점 --> 종료13: 재고정 실패 → 내려놓음
  넣기 --> 복귀: inside ≥ 0.03 · lateral 기준 안 → 그리퍼 열기 → +0.06 들기 → 0.25 m 후진
  복귀 --> 종료0: 정면 자세
  종료0 --> 사람확인: Enter 계속 / q 정지
  사람확인 --> 수거함찾기: 다음 물품
  종료0 --> [*]
```

| 단계 | 넘어가는 조건 (다음 단계 입력) | 근거 위치 |
|---|---|---|
| 수거함 찾기 | 태그 3D 위치 = 태그 사각형 안 깊이 중앙값. 수거함 중심 = 태그 + 카메라 쪽 0.098 m. 찾는 거리는 0.50 ~ 1.35 m | `search_spin.py` `tag_bins` |
| 물품 찾기 | 바닥 위 0.018 ~ 0.23 m 덩어리, 폭 0.025 ~ 0.24 m, 거리 0.35 ~ 0.90 m, 지시 물품 꼭대기 높이 ±0.035. 콜라는 빨강 비율 ≥ 0.08. 같은 자리 3장 이상 + YOLO 2/3 | `orbit_auto_roi.find_roi`, `search_spin.confirm()` |
| 다시 재기 | link1 앞 0.42 m에서 재측정. 마지막 측정 뒤 0.20 m 넘게 움직였으면 팔을 내리지 않음 | `search_spin.pick` |
| 집기 | 잡는 높이 = 꼭대기 − 0.012. 물품 위(+0.06) → 내리기 → 처짐 보정(0.5 ~ 3 cm면 재조준) → 닫기(목표 = 폭 − 10 mm, 0.4 s 정체 = 접촉) → 들기(+0.08) | `search_spin.grasp_tail`, `arm_ik.py` |
| 잡음 판정 | 손끝 간격 [폭 − 6, 폭 + 2] mm. 들기 뒤 손가락 사이 깊이 유효 비율 < 0.5. HELD-LIFT: 들기 전후 변화 < 0.25이고 그리퍼가 덜 닫힘 | `search_spin.py`, `gripper_tip_table_v1.json` |
| 운반 | 지나온 길 되짚기, 또는 본 바닥 A*가 0.10 이상 짧으면 그 길. 든 채 회전 ≤ 0.15 rad/s × SPEED | `nav_seen.py` `SeenFloor`/`plan_carry` |
| 넣기 | 앞 입구로 수평으로 밀어 넣는다. 물품 중심이 앞 끝 안쪽 0.08에 오도록 한다 | `search_spin.deliver` |

누운 물품(`--orientation lying --shape measured`, O4)은 물품 끝 쪽 자리로 차체를 옮긴 뒤 위에서 내려 잡는다. 짧은 변 > 0.0725 m(최대 벌림 초과)면 건너뛴다. 팔은 PC에서 계산한 O2 창(예: 콜라 0.275 ~ 0.305 m) 안일 때만 내린다.

## 4. 좌표계 · 단위

| 항목 | 내용 |
|---|---|
| 단위 | 길이 m, 각도 rad(문서에서 ° 병기), 깊이 영상 16비트 **mm → 코드에서 /1000 → m**, 그리퍼 관절값 m → 손끝 간격 mm(A표), 서보 전류 단위당 2.69 mA |
| 위치 기준 | **odom** 평면 (x, y, yaw). LO 보정 G(SE2)를 위치 · 본 바닥 · 지나온 길 · 수거함 기억에 같이 적용 |
| 팔 계산 | IK/FK는 `link1` 좌표계. 물품 · 수거함 거리도 "link1 앞 x"로 표현. 범퍼 = base + 0.077 m |
| TF 사슬 (URDF `artifacts/pi_runtime_snapshot_20261210/p3_capture_runtime_v13l/r6.urdf`) | odom → base_footprint → base_link → link1 → … → link5 → wrist_bracket → camera_bottom_screw_frame(pitch 30°) → camera_link → camera_color_frame → camera_color_optical_frame |
| 카메라 → 로봇 | 화소 (u, v) + 깊이 Z → `((u−cx)·Z/fx, (v−cy)·Z/fy, Z)`(핀홀, 왜곡 보정 없음) → 4×4 변환으로 odom. 내부값은 실행 중 `camera_info` K. 로봇 23: fx 454.388, fy 454.260, cx 323.274, cy 183.854 |
| 카메라 보정 | `CAM_PITCH_FIX_DEG = 4.35`(모형 카메라가 실제보다 4.35° 아래를 봄. 실물 53장 바닥 맞춤, sd 0.4°) |
| 시각 맞춤 | 컬러 · 깊이는 stamp 차 ≤ 0.05 s인 짝만 쓴다. **TF는 이미지 stamp 시각이 아니라 최신 값(`Time()`)으로 조회한다.** 그래서 확인 · 재기는 멈춘 상태의 장으로만 한다(한계). |
| 관절값 | raw(모터, `/joint_states`) / logical = raw − offsets(IK · 명령) / RSP 입력(`/joint_states_urdf`). tick = (rad + offset) × 4096/2π + 2048 |
| 경기장 좌표 | 설치도 layout(x, y) m, launch 원점 = 출발 ▶ (0.55, 0.55) |

## 5. 하드웨어 설정 요약

| 항목 | 값 | 근거 |
|---|---|---|
| 팔 관절 범위(URDF R6, rad) | j1 ±2.827 / j2 −1.791 ~ 1.12 / j3 −0.942 ~ 0.25 / j4 −1.30 ~ 0.35. 코드 `LIM_R6`은 양쪽 0.05 더 좁힘 | `arm_ik.py`, `JOINT_LIMIT_REVIEW.md` |
| 집기 launch 범위 | `LIM_R6` ∪ (정면 자세 ±0.15) ∪ (B 자세 ±0.15). `enforce_command_limits=false` 유지(켜면 q3 상한이 잘리는 결함) | `make_demo_launch.py` |
| 정면 자세(logical) | [0, −0.27303, 1.10982, −0.80752] | `arm_poses.json`, `README_ARM_POSES.md` |
| 그리퍼 | −0.010(닫힘) ~ 0.019(열림), 열기 명령 0.018. 손끝 간격 21 ~ 70 mm(A표 8점, 캘리퍼 실측) | `gripper_tip_table_v1.json` |
| 바퀴 상한 | 기본 0.08 m/s · 0.20 rad/s, twist 상한 0.16 m/s · 0.40 rad/s, 가속 0.25 m/s² · 1.5 rad/s² | `pi_exec_cont.py` |
| Pi 드라이버 패치 | 오른쪽 바퀴 부호 반전, 관절 profile acc 8 / vel 38, `write()` 왕복 줄이기(odom 3 ~ 5 Hz → 13 ~ 14 Hz), `enforce_command_limits: false` | `ros2_ws/src/patches/pi_base_waffle_mpx_5files.diff` |
| 충돌 검사 | PC 오프라인 FCL(부품 쌍 ≥ 10 mm). Pi에서는 돌리지 않음 | `tools/project3/fcl_*_probe.cpp` |

## 6. 안전 장치

| 위치 | 조건 → 동작 |
|---|---|
| Pi `pi_exec_cont` | 앞(후진 시 뒤) ±20° 세 번째로 가까운 점 < 0.30 m → 정지, < 0.70 m → 감속. 0.22 m 안 점은 차체로 보고 무시. `/scan` 1 s 끊김 → 정지. lease(twist 0.6 s, 주행 8 s) 만료 → 정지. NaN → 0 |
| `search_spin` 회전 · 전진 | 회전 궤적(차체 + 팔 끝)에 라이다 여유 < 0.05 → 종료 5. 전진은 앞 ≥ d + 0.30일 때만. 손목 D435 낮은 장애물(바닥 위 0.03 ~ 0.40, 폭 ±0.185, 2장 넘게) → 정지 · 대기 |
| 전류 | 운반 중 팔 전류 > 900 mA → hold · 중단. effort를 못 받으면 `--bin` 시작 거부(2) |
| 센서 끊김 | 5 s 기다린 뒤에도 안 오면 종료 4 |
| 든 물품 | 운반 자세에서 Pi가 든 물품을 앞 장애물로 보면(0.22 ~ 0.30 m, ±20°, 3점 이상) → 그 자리에 내려놓고 종료 11 |
| 넣기 | inside < 0.03 또는 옆 오차 초과 → 든 채 정지(사람이 팔 아래를 받침) |
| 승인 | 기본 dry, `--run`일 때만 움직임. Pi 파일 11개 SHA를 시작할 때와 물품마다 대조. 물품 2개 이상은 `confirmed=true` 태그 표일 때만 |
| LLM 지시 | LLM은 행동 하나(JSON)만 고른다. `turn` −360 ~ 360°, `move` −1.0 ~ 1.5 m 밖이면 실행 안 함. 이동 전마다 Pi SHA 대조. 직전 미션이 든 채 끝났을 수 있으면 "그리퍼가 비었나요?" 답 전에는 움직이지 않음 |
| 사람 | Ctrl+C(바퀴 정지, 팔 토크 유지). 물품 사이 Enter/q 확인 |

## 7. 설정 · 지도 파일

발제문 6️⃣ "좌표계 · 지도 · 설정 파일" 항목이다. 경로는 저장소 루트 기준이다.

| 구분 | 파일 | 비고 |
|---|---|---|
| 미션 · 수거함 | `ros2_ws/src/lessons/13-react/mission_run_v2/bin_tags_mission.json` | 태그 30 · 31 · 32 ↔ 캔 · 페트 · 종이팩, 물품 → 수거함 |
| 경기장 명목 좌표 | `ros2_ws/src/lessons/13-react/nav_cfg/real_maps/p3_layout_nominal_v1.json` | 벽 · 칸막이 · 물품 구역 · 수거함 · 출발(m) |
| 팔 영점 | `ros2_ws/src/arm_poses.json` | **로봇 23 전용**. 로봇마다 Pi `~/arm_poses.json`을 따로 잰다 |
| 그리퍼 환산표 | `ros2_ws/src/lessons/13-react/demo_nav_pick_test_20261207/pi/gripper_tip_table_v1.json` | 관절값 → 손끝 간격(mm) |
| URDF(R6, 손목 D435) | `ros2_ws/src/artifacts/pi_runtime_snapshot_20261210/p3_capture_runtime_v13l/r6.urdf` | TF 사슬 · 카메라 장착 |
| 집기 launch 생성기 | `ros2_ws/src/lessons/13-react/demo_nav_pick_test_20261207/pi/make_demo_launch_360.py` | 노드 · 카메라 프로파일 · 관절 범위 |
| DDS | `ros2_ws/src/tools/cyclonedds_rx.xml`, `ros2_ws/src/tools/lyrical_env.bash` | 수신 버퍼 · 환경 |
| Pi 드라이버 패치 | `ros2_ws/src/patches/pi_base_waffle_mpx_5files.diff` | §5 |
| SLAM 절차 | `ros2_ws/src/lessons/13-react/SLAM_NEW_MAP.md`, `carto_continue.launch.py`, `nav_cfg/turtlebot3_2d_loc.lua` | cartographer |
| 경기장 지도 v1 | `docs/map/arena_map_v1.{pgm,yaml}` (+ `_preview.png`) | 설치도 좌표계, 0.05 m/칸. 도면 기준 지도(센서 SLAM 아님) → [docs/map/README.md](map/README.md) |
| SLAM 지도(파생본) | `ros2_ws/src/artifacts/realmap_world_v1/{A,B,C}/world.{pgm,yaml}` | 원본 `~/p3_A/B/C.{pgm,yaml,pbstream}`은 저장소에 없음. 센서 지도 원본은 [docs/map/slam_20261202/](map/slam_20261202/)에 있다 |
| 지도 대 설치도 비교 | `ros2_ws/src/lessons/13-react/p3_maps_vs_layout.png` | 근사 정합(벽 잔차 중앙 0.9 ~ 2.0 cm) |
| Nav2 설정 | `ros2_ws/src/lessons/13-react/nav2_lab_params.yaml`, `nav2_lab.launch.py`, `nav_cfg/` | **모의에서만 사용**, 실물 미션은 Nav2 미사용 |
