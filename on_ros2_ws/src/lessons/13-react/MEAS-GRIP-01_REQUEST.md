# MEAS-GRIP-01 — 그리퍼 간격↔관절값 대응·D435 공장값·Pi 카메라 사각 촬영: 실물 실행 요청 (2026-12-09, 세션 「VLA 261209 2」)

## 왜
- 12-08 콜라 집기에서 53 mm 캔이 그리퍼 환산 43.1 mm로 읽혔다(0-FS).
  - 원인 후보는 두 가지다. 빈 캔이 눌렸거나, 2점 직선 환산(관절 .019↔72.5 mm, −.010↔17 mm, 전원 끈 손 실측)이 틀렸다. 지금은 둘을 구분할 수 없다.
  - search_spin의 닫기 목표(폭 −10 mm)와 G3 잡음 판정이 이 환산에 달려 있다.
  - 팀 VLA 출력(12-09 팀 결정)도 그리퍼 관절값이다.
- 팀 결정(12-09 정정): D435 컬러 640×360@30, 깊이 424×240@30(컬러 정렬). 이 해상도의 공장 내부값을 아직 읽지 않았다(Q4: 주 값 = 드라이버 공장값).
- Pi 카메라 범퍼 앞 사각 거리(GRASP §4-3 정정). 사용자는 "낮은 장애물이 보인다"는 것을 확인했고, 사각 거리는 아직 모른다.

## 새 파일 (코드·시험만, Pi 미설치 — Pi에 연결 안 됨)
| 파일 | SHA256 앞 12 | 내용 |
|---|---|---|
| `demo_nav_pick_test_20261207/pi/gripper_map.py` | 61d345f29eea | Pi ROS 노드. **발행은 `/gripper_controller/joint_trajectory` 하나**(값 [−.010, .018]로 자름). 팔·바퀴 명령 0. A: 빈 그리퍼 8점, 닫기 8 + 열기 7, 사람이 손끝·뿌리 간격 입력. B: 물체 G3 닫기(search_spin.grip_close_g3와 같은 판정·목표 폭 −10 mm·접촉 hold), 멈춘 값·2 s 뒤 값·캘리퍼스·밀림·눌림 기록. `--open`: .018로 열기만. |
| `demo_nav_pick_test_20261207/pi/d435_intrinsics.py` | 086265bae373 | 읽기만, launch 끈 뒤 실행. ① pyrealsense2로 프로파일 내부값(스트림 안 켬) → ② `rs-enumerate-devices -c` → ③ realsense2_camera 노드를 자기 프로세스 그룹으로 20 s 켜서 camera_info 1개 받고 그 그룹만 SIGINT. 카메라 노드가 이미 돌면 거부(pgrep 읽기만). |
| `demo_nav_pick_test_20261207/pi/install_meas_to_pi.sh` | 9ff46346bf6f | 위 2개만 복사·SHA 출력·SMOOTH_STOPPED.lock 확인. 기존 시연 파일·launch 재생성 없음. |
| `demo_nav_pick_test_20261207/pi/pull_meas_reports.sh` | 2244f9f2a85f | 오늘 보고서만 PC로 scp(Pi 삭제 없음). |
| `artifacts/picam_fov_v1/capture_labeled.sh` | aadbd4f1ac54 | PC에서 ssh `rpicam-still` 1640×1232 1장씩, 이름 붙여 저장(기존 capture.sh와 같은 명령). |
| 시험 `demo_nav_pick_test_20261207/test_gripper_map.py` | 18defba608a4 | 가짜 그리퍼 38항목 전부 통과. 내용: 범위 자르기, 입력 검사, 접촉/도착/시간 초과, 감시 5종, A·B 흐름, 감시 정지 뒤 명령 0, --open, 요약, 발행 토픽 1개 소스 검사. |

- 명령서: `MEAS_GRIPPER_COMMANDS_20261209.md`(그리퍼·D435), `PICAM_BLIND_CAPTURE_20261209.md`(Pi 카메라, 나중에 다른 촬영과 함께).
- 감시(gripper_map 배경 10 Hz). 아래 중 하나가 걸리면 그리퍼 명령을 끊고 경고·저장 뒤 종료 2. 팔은 launch가 유지한다.
  - joint_states 1 s 끊김
  - 팔 관절이 시작보다 .05 rad 넘게 바뀜
  - 팔 전류 > 850 mA가 2 s 연속
  - `/dynamic_joint_states`의 voltage < 11.5 V (값이 있을 때만, 있는지 실물 미확인. 없으면 `voltage_available=false`로 기록)
  - 시작 뒤 25분 (`--max-min` 5..30)
- 시작 거부: gripper가 든 joint_states가 5 s 안에 없거나, 팔이 정면/B ±.15 rad가 아니면 거부한다(명령 0).

## 실행 순서 (명령서 그대로)
1. 설치
2. `unfold_only.sh` 정면 펴기 1회(DEMO-FRONT-SMOOTH-01의 기존 승인 도구·조건 그대로: 배터리 ≥12.0 V 시작, stopped면 잠금)
3. `start_pick_demo.sh`
4. `gripper_map.py`(≤25분)
5. launch Ctrl+C(팔 토크 유지)
6. `d435_intrinsics.py`
7. 보고서 가져오기
8. `sudo poweroff` → 팔 받치고 전원 OFF → 손으로 쉬는 자리에 내려놓기(도구로 접지 않음)

## 판단 요청
- Q1. 팔을 정면으로 편 채 그리퍼만 ≤25분 측정해도 되는가?
  - 전압은 launch 중에 OpenCR로 못 읽는다. 시작 값(펴기 보고서 ≥12.0 V)과 `/dynamic_joint_states`(있으면)로 대신한다.
  - 12-07 ORBIT-V2T의 "편 뒤 10분 안"은 --still 시험 조건이라고 이해했다. 이 측정에 10분 상한이 필요하면 A·B를 나눠 두 번 편다.
- Q2. 펴기는 기존 `unfold_only.sh`를 쓴다. Pi 카메라 브래킷(현재 2층 천장, 거꾸로)은 FCL 모형에 없다. 동작 중 눈 감시·Ctrl+C로 충분한가?
- Q3. 끝내기에서 도구로 접지 않는다. Pi poweroff → 팔 받치고 전원 OFF → 손으로 내려놓기. 이 방법이 맞는가? (0-EQ+ "팔 받치고 정상 종료 후 전원 OFF" 기준)
- Q4. D435 방법 ③(realsense 노드 20 s 단독 실행)을 허용하는가? ①·②가 안 될 때만 쓴다.
- Q5. Pi 카메라 촬영: 팔은 쉬는 자리, launch 없음, 카메라 읽기만, 줄자 사진 + 직육면체 8장. 사용자가 다른 촬영과 함께 나중에 한다.
- Q6. B 단계는 빈 캔·빈 팩을 실제 집기와 같은 힘으로 닫는다. 눌림 자체가 측정 대상이라 허용하는지 확인한다(사람 손가락은 패드 밖, 1초 뒤 닫힘).

## 한계
- 실물·Pi 실행 0이다. Pi 연결이 안 돼 `/dynamic_joint_states`의 voltage 존재 여부, `rs-enumerate-devices` 설치 여부를 확인하지 못했다.
- 그리퍼 전류는 드라이버가 내지 않는다(effort 0). 그래서 접촉은 위치 정체로만 본다(G3와 같음).
