# DATASET-REC-01 구현 보고 (2026-12-10, Claude) — 코드·모의만, 실물 0

Lv3 DATASET-REC-01 조건부 승인(12-09, 요청서 36483788)의 범위다. 새 파일만 만들었고, 기존 `artifacts/picam_fov_v1/picam_calib_live.py`(204660f8, 수정 시각 12-09 12:08)는 그대로다. Pi·로봇·실물 카메라는 0이다. 모의 시험은 도메인 78 LOCALHOST에서 했고, 자기 프로세스 그룹과 시험 중 생긴 ros2 daemon(78)만 정리했다.

## 파일 (`lessons/13-react/dataset_rec_v1/`)
| 파일 | SHA | 역할 |
|---|---|---|
| spec.py | e0cb7a2b | 고정값·판정 함수(순수) |
| ros_io.py | a2d5e8db | 구독·파라미터·그래프 조회. 노드는 rosout 끔·파라미터 서비스 끔 |
| rec_bag.py | b21b8cbf | R1 녹화기 |
| calib_board.py | 6d26ff50 | R2 보정(board/snap/calib) |
| ref_check.py | d7c62709 | R3 기준 사진(save/check) |
| fake_pub.py | 06f15767 | 시험 전용 가짜 카메라. 도메인 77/78 LOCALHOST가 아니면 실행 거부 |
| synth.py | a5a1c54a | 시험 전용 합성 체커보드 |
| test_dataset_rec.py | 553983dc | R4 시험 |
| README.md | 8219c427 | 사용법 |

**시험: 58/58 PASS**
- 구성: 순수 19, 보정 8, 기준 9(오프라인), 모의 ROS 22.
- 로그: `artifacts/dataset_rec_v1/test_runs/test_full.log` ca9e1103. 실행 폴더 `dsrec_test_a0r19jfk/`(bag 포함 78 MB).

## 사용자 결정 반영 (12-10)
- 카메라 launch는 모두 30 fps(팀 통일)다. 팀은 "rosbag은 15 Hz로 해도 된다(용량)"고 했고, Claude도 15를 권했다. 근거:
  - PC 디스크 여유가 20 GB다.
  - 깊이 png 30 Hz는 와이파이로 60~80 Mbps가 필요하다.
  - VLA 입력은 10프레임이다.
- 그래서 녹화기는 `--fps 15|30`, **기본 15**다.
  - 녹화기는 메시지를 버리지 않는다(발행 0 조건 때문에 중계 노드를 두지 않음). 따라서 **녹화하는 동안에는 카메라를 같은 fps로 켜야** 한다. 다르면 시작 전 검사가 거부한다(I17c).
  - 녹화용 15 fps launch는 실물 녹화 요청 때 따로 낸다.
- 12-08 STATUS의 "Notion 15 fps" 기록은 낡은 기록으로 정정했다. 사용자는 팀이 30으로 통일했다고 했다.
- Pi 카메라 녹화는 `--with-picam`일 때만 한다(우리 쪽은 Pi 카메라를 쓰지 않음, 사용자 12-09). 지금 로봇에는 Pi 카메라 ROS 노드가 없다.

## 조건 대응
| 조건 | 구현 | 시험 |
|---|---|---|
| Q1 /tf_static 추가, URDF는 시작 때 1회 | `/tf_static` 기록·보이는지 검사. RSP 파라미터 `robot_description`을 읽어 bag 폴더에 사본을 두고, SHA는 meta에 남긴다. 못 읽으면 거부 | I1, I10 |
| Q2 깊이 프로파일 파라미터 없으면 거부 | `depth_module.depth_profile` 접미사 탐색. 없으면 FAIL, `--allow-unverified-depth-profile`일 때만 UNVERIFIED로 meta에 남김 | I11, I12, P4·P5 |
| Q3 기준값 + ≥15장·≥7/9칸 + 첫 기준 2회 | 보정: 선명도(estimateChessboardSharpness) ≤3 px인 장만 쓰고 ≥15장·≥7/9칸·rms ≤.5. 첫 기준: 2회 차이가 기준값의 절반을 넘으면 REF_IMPOSSIBLE | C3·C4·C5, R1·R2 |
| Q4 드라이버 camera_info 주 값, 보드 보정은 대조 | yaml에 `x_note`·`x_compare`(드라이버 대비 %)를 넣는다. `--convert-from-480`은 세로 자르기(cy−60)로 바꾸고 방법·원래 K를 기록. 파이캠 400×300 직접 보정은 316.5와 비교 | C1·C2·C6·C7 |
| Q5 위치 | `lessons/13-react/dataset_rec_v1/`. 팀 저장소 복사는 사용자 | — |
| D1 `--set-jpeg` 명시 때만 | 바꾸기 전후 값과 성공 여부를 meta `jpeg_change`에 남김. 다른 파라미터는 읽기만 | I16 |
| D3 녹화기 발행자 | 녹화 2 s 뒤 `/rosbag2_recorder` 발행자를 읽어 기반 토픽 밖이 있으면 녹화를 멈추고 FAILED | I1, I18 |
| D4 접힌 상태에서만 기준 사진 | `/joint_states_urdf` joint3(논리) ≥ 1.30이 아니면 사진 없이 거부. 접기 명령 없음 | I19 |
| 거부 추가: 깊이 png 아님(rvl)·시각 역행 | 파라미터 format과 메시지 format 둘 다 검사 / 끝난 뒤 header·수신 시각 역행이면 FAILED | I9, P7·P9, I15 |

## 변경·이유 (Lv3 12-10 판정 반영)
- **개수 검사(판정 2):** 요청서 문구는 "모든 토픽 ±10 %"였다. 구현은 다음과 같고, 이 차이는 Lv3가 승인했다.
  - 카메라 토픽은 기간×fps의 ±10 %로 본다.
  - /joint_states·/odom은 0.9×fps **하한만** 본다. 이 둘은 카메라 fps와 무관하게 더 빠르게(조인트 50 Hz 등) 나와서 상한이 의미 없다.
  - 시작 전 속도는 3 s 창 전체 개수/창 길이로 잰다. 처음과 끝 시각 차이로 재면 창 중간에 멈춘 흐름을 통과시켰다.
  - 끝난 뒤 꼬리 공백(마지막 메시지~녹화 끝)이 >1 s면 FAILED다.
- **D3(판정 1):** 허용 목록은 정확한 이름 4개다(/rosout, /events/write_split, /events/rosbag2_messages_lost, /parameter_events). 접두어는 일치로 보지 않는다.
  - meta에 녹화기 실제 발행자 목록(`recorder_publishers`)을 남긴다.
  - meta에 /cmd_vel·/robot_task 발행자 목록(`control_topic_publishers`, 노드 이름·네임스페이스)도 남긴다(rec_bag fe5e332b). 실물 녹화 때는 `ros2 topic info -v /cmd_vel`·`/robot_task` 출력을 함께 기록한다(명령서에 넣음).
- **판정 3:** 기준값은 바꾸지 않는다. '기준 불가'가 나오면 그대로 보고한다.
- **판정 4:** ref_check `--camera` 기본은 d435다. picam은 사용자가 명시할 때만 쓴다(3d793416).
- **판정 5:** D4 판정 때 joint1~4 논리값 전체를 `joints_logical`로 남긴다. 거부해도 `refused_*.json`에 남긴다(3d793416).
- 시험: test_dataset_rec 40b78f9d **58/58 PASS**, 로그 4ba468cb.

## R1 — 녹화 fps (사용자 12-10 답: (a) 녹화 때만 카메라 15 fps)
- 설계는 녹화용 launch를 따로 만들지 않는 것이다. **640×360 집기 launch에 `camera_fps` 인자(기본 30, 15·30만 허용)**를 두고, 녹화할 때만 `start_pick_demo_360.sh --fps 15`로 켠다. 이 launch는 A8 팀 규격 전환과 같은 파일이다.
  - `demo_nav_pick_test_20261207/pi/make_demo_launch_360.py` **1983041a**: Pi에서 make_demo_launch(1af8c30e)가 만든 480 묶음 옆에 새 파일 3개만 만든다.
    - capture_robot_360.launch.py: RealSense 컬러 640,360,fps / 깊이 424,240,fps / infra 424,240,fps(꺼짐), camera_fps 검사, 로그.
    - pi_pick_demo_360.launch.py
    - start_pick_demo_360.sh
  - 480 판은 byte 그대로다. 모양이 다르면 아무것도 쓰지 않는다.
  - 녹화기는 `rec_bag.py --fps 15 --set-jpeg`로 켠다. jpeg 60·png는 D1대로 런타임에 바꾸고 전후 값을 기록한다. launch 파라미터 이름을 추측해 넣지 않는다.
- 시험 `tests/test_pick360.py` 346cd9c7 **25/25 PASS**(로그 artifacts/pick360_test_v1.log fcfd3d1b):
  - diff 허용 목록, 640,480 문자열 0
  - `--fps 20` 거부
  - launch start()에서 camera_fps 20 거부, 15·30 통과
  - 모양 다르면 거부
  - orbit_auto_roi C2 find_roi 360 합성 장면 찾음, 360 깊이에 480 K를 주면 거부
  - search_spin에 640·480 상수 없음
- Pi 반영에는 search_spin이 import하는 `~/p3_capture_runtime_v13l/orbit_auto_roi.py`(d8ca79a9)를 C2 판(1d2875a6)+camera_scale(230a8bdd)로 바꿔야 한다(Lv3 12-08 "묶어서만").
  - 근거: C2 R1에서 640×480 출력이 byte 동일(5eeacc0c)하다. ~/p3_capture_360은 같은 SHA로 12-09 촬영에 이미 쓰였다.
  - 설치 스크립트와 Pi 요청은 수거함 보기 자세(BIN-LOOK) 결과와 함께 따로 올린다.

## R2 — 실물 녹화 요청에 넣을 것
- D2: Pi ros2_control overrun 최대값과 200 ms 초과 수(launch 로그 grep), Pi CPU(`top -b -n1` 또는 `/proc/loadavg` 녹화 전후)를 기록한다. 12-10 집기 launch에서 약 1 s마다 1번 140~156 ms(Write 약 131 ms)를 관측했다.
- 디스크 하한: PC 쪽 기존 하한(rec_bag)과 Pi /dev/shm·홈 여유(Pi는 12-10 87.6 % 사용)를 함께 확인한다.
- 녹화가 멈추면 bag을 지우지 않는다. FAILED 표시(exit 3)와 README_bag에 이유를 남긴다(구현됨).

## 판단이 필요한 것 (가감 없이)
1. **D3 "발행자 0"은 글자 그대로는 불가능하다.**
   - `ros2 node info /rosbag2_recorder` 결과 발행자는 `/rosout`, `/events/write_split`, `/events/rosbag2_messages_lost`다(rosbag2 자체 이벤트).
   - 검사용 rclpy 노드에는 rclpy가 항상 만드는 `/parameter_events`가 있다.
   - 그래서 **이 4개만 허용하는 목록**으로 판정한다(spec.INFRA_PUBLISHERS). 로봇 제어 토픽(/cmd_vel·/robot_task·팔)은 0이다. 시험에서 `/cmd_vel` 발행자는 가짜 fake_base 하나뿐이었다(I18).
   - 이 해석을 승인해 주세요.
2. **끝난 뒤 개수 검사를 바꿨다.**
   - 요청서는 "토픽별 길이×15 ±10 %"였다. 그러나 /joint_states·/odom은 실물에서 카메라와 주기가 달라서, 카메라·camera_info만 ±10 %로 하고 상태 토픽은 ≥0.9×fps로 했다.
   - 시작 전 Hz도 3 s 창 전체의 개수/창으로 바꿨다. 첫 시도는 "받은 구간의 간격"이었는데, 창 중간에 끊긴 스트림이 통과했다. 시험을 만들면서 발견해 고쳤다.
   - 녹화 중 끊김은 꼬리 공백까지 1 s 넘는 공백으로 잡는다.
3. **기준 사진 기준값의 실제 의미.**
   - 640×360 D435(fx 454)에서 50 cm 보드를 1 cm 옆으로 옮기면 약 9 px다. 그래서 **코너 3 px 기준이 1 cm 기준보다 먼저 걸린다**(R5: .5 cm에서 REFUSE).
   - 거리(앞뒤) 변화는 1 cm 기준이 잡는다(R9: 1.5 cm REFUSE).
   - 합성 PnP 각 추정 잡음은 약 .25°다(R6: .5° 돌림이 .75°로 측정됨). 첫 기준의 절반 기준(.5°)이 실물 잡음으로 "기준 불가"를 낼 수 있다. 첫 실물 기준 때 2회 차이를 그대로 보고하고, 값은 바꾸지 않는다.
4. **기준 사진 카메라.** 팀 문서는 파이캠 3초인데, 우리는 Pi 카메라를 쓰지 않는다.
   - 도구는 `--camera d435|picam` 둘 다 받는다.
   - D435는 팔이 접힌 상태에서 보드가 보일지 모른다(손목 카메라 방향이 접힘마다 다름).
   - 실물 녹화 요청 때 어느 카메라로 할지 사용자에게 묻고 정한다.
5. **D4 접힘 판정값 1.30**은 demo launch의 접힘 관측(j3 논리 1.39~1.69, 켤 때 범위 상한 1.2598)에서 골랐다. 실측 근거가 더 필요하면 첫 실물 때 값을 기록한다.

## 다음
- 실물 녹화는 따로 요청한다(D2: Pi ros2_control overrun 최대·200 ms 초과 수와 Pi CPU 기록 방법 포함, 바퀴 장면은 그 뒤). 녹화용 15 fps 카메라 launch도 함께 낸다.
