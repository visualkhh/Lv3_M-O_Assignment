# 팀 저장소 clone만으로 PC·Pi 준비하기 (2026-12-10 밤 늦게)

사용자 12-10: "내 브랜치를 기준으로" clone만 해도 돌아야 한다. 아래 경로는 clone한 저장소의 `ros2_ws/src/` 기준이다(이하 `S`). (12-11 사용자: 팀 정책 채택으로 `on_ros2_ws/src`를 `ros2_ws/src`로 이름을 바꿈.) 자동 교사 팀원용 순서는 `S/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md`.
**새 Pi·새 PC에서 처음부터 깔아 본 적은 없다.** 사본과 순서는 12-10 19:30 지금 Pi(pa23)와 이 PC에서 확인한 것이다.

## 전제 (팀 저장소 밖)
- PC: Ubuntu, ROS 2 Lyrical, CycloneDDS. 환경 `source S/tools/lyrical_env.bash`.
- 학습·M3·VLA 파이썬: Isaac Sim 6.1 venv(torch·transformers·onnxruntime).
  - 특징 모델: `HuggingFaceTB/SmolVLM2-500M-Video-Instruct`, revision 4cde9d20으로 고정. HF에서 한 번 받는다(약 1.9 GB).
- Pi: 과목 기본 이미지(ROS 2 Lyrical, `~/waffle-mpx-lyrical` 기본 저장소 빌드).
  - 하드웨어 패치 `S/patches/turtlebot3_manipulation_hardware.diff`가 적용되어 있어야 한다.
  - OpenCR 펌웨어는 지금 그대로다.

## Pi에 까는 순서 (PC에서 scp, Pi에서 빌드)
1. **R6 frames overlay** → `~/p3_r6_frames_v3_20261203`
   - 소스: `S/artifacts/pi_runtime_snapshot_20261210/p3_r6_frames_v3_20261203/`(메시 stl 제외).
   - 메시 16개는 기본 저장소 `~/waffle-mpx-lyrical/turtlebot3_manipulation_description/meshes/`와 SHA가 같다(`MESH_SHA256_on_pi.txt`로 대조). 같은 상대 경로로 복사한다.
   - 빌드: 같은 폴더의 `build_r6_overlay_inactive.py`(두 패키지만 빌드, 장치 접근 없음).
2. **팔 드라이버 overlay v2t** → `~/p3_capture_overlay_v2t`
   - `S/artifacts/r6_capture_overlay_v2t/src`를 `~/p3_capture_overlay_v2t/src`로 복사한다.
   - Pi에서 `bash pi/p0p4_overlay_build_v2t.sh`를 실행한다. 기본 저장소 opencr.cpp·헤더 SHA를 확인한 뒤 빌드한다.
   - 로그에서 STOP·FAILED·not found가 0이어야 한다.
3. **실행 런타임 v13l** → `~/p3_capture_runtime_v13l`
   - `S/artifacts/pi_runtime_snapshot_20261210/p3_capture_runtime_v13l/` 그대로 복사한다. r6.urdf와 안의 SHA256SUMS를 포함한다.
4. **집기·수거함 실행 폴더** → `~/p3_demo_search`
   - `S/artifacts/pi_runtime_snapshot_20261210/p3_demo_search/` 그대로 복사한다. demo_bringup·생성된 launch·그리퍼 A표를 포함한다.
   - 이후 판 올리기는 `S/lessons/13-react/demo_nav_pick_test_20261207/pi/install_*.sh`로 한다. 스크립트는 자기 위치 기준이라 clone 경로에서 돈다. Pi 주소는 `P3_PI` 또는 기본 `pa23@pa23.local`이다.
5. 사본 확인: `SNAPSHOT_SHA256`(사본 폴더 맨 위)로 `sha256sum -c`.

## PC에서 쓰는 것
- M3 판정: `S/artifacts/crushed_e3_360/onnx/m3_{rev,auto}.onnx`(입력 `feat` 960차원 = SmolVLM2 시각 특징, 출력 item·pose·type 점수).
  - 원본 npz도 같은 폴더 위에 있다.
  - 대조: `python S/lessons/13-react/export_m3_onnx.py` → "모두 argmax 같음".
- 자동 교사 자료 당기기: `S/lessons/13-react/demo_nav_pick_test_20261207/pi/auto_teach_pull.py`. 기본 저장 위치는 `S/artifacts/auto_teach_data`다.
- YOLO 물품 확인 PC 노드(search_spin `--yolo`, 미션은 기본 켬): `bash S/lessons/13-react/yolo_item/run_node.sh`. 셸 ROS_DOMAIN_ID는 무시하고 `YOLO_DOMAIN`(없으면 23)을 쓴다(run_node.sh b14da984, 12-11 실물에서 bashrc 26 때문에 미션이 종료 2로 멈춘 뒤 고침).
  - 가중치 `S/artifacts/yolo_item_v1/train/weights/best.pt`(SHA 826d588a, 다르면 노드가 시작하지 않음)와 `tau.json`이 저장소에 있다.
  - 파이썬은 `~/yolo-venv`(이 PC: ultralytics 8.4.189, torch 2.11.0, Python 3.12)다. 팀 저장소에 없으니 따로 만든다(다운로드는 사용자 결정).
  - `run_node.sh`는 `S/tools/lyrical_env.bash`를 부른다. 12-11부터 저장소에 들어 있다(수업 기본 저장소 것과 같음). CycloneDDS 설정 `S/tools/cyclonedds_rx.xml`도 같이 있다.
  - `yolo_item/test_yolo_item_node.py`는 원주·실물 사진(jpg, 저장소에 없음)을 읽어 clone에서는 돌지 않는다.

## 한계
- Pi 사본은 12-10 19:30 판이다. 그 뒤 Pi에 새로 깐 것은 해당 묶음의 lessons 원본과 설치 스크립트로 맞춘다.
- 기본 이미지 자체(ROS·기본 저장소·펌웨어)는 팀 저장소에 없다.
