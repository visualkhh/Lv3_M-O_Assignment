# CAPTURE-360-01 — 찌그러짐 촬영 640×360 전환 + 360 색인 도구 (Lv3 요청, 12-09 밤, Claude)

## 0. 사용자 결정 (12-09 밤, 원문 요지)
- 이제 D435 컬러 **640×360**, Pi 카메라 **400×300**, D435 깊이 "424×280"으로 고정, **모두 30 fps**. 화질처럼 나중에 하나로 모으기 쉬운 것은 통일한다.
- 촬영 설정·도구 검토는 360으로 모두 진행 → 사용자가 **지난번 명령어대로** 촬영하고 끝나면 알려 준다.
- 지난번 캔(crushed1)은 균형이 안 잡혀 세울 수 없었다 → **캔 crushed2 세움·눕힘, 캔 crushed3 세움, 초코에몽 crushed2 세움·눕힘** (5회).
- 로봇 없이 되는 일(360 전환 → Nav2 → 미션 플래닝 → VLA 다가가기·집기·주행) 먼저.

**Claude 반대·정정(가감 없이):** D435에는 424×280 모드가 없다. 12-09 공장값 목록(`artifacts/meas_20261209/d435_intrinsics_20261209T155226.txt`)의 깊이 모드는 …/640×360/480×270/**424×240**/…이고, 팀 결정(12-09 오후 5)도 424×240이다 → **424×240으로 했다.** 사용자에게 알린다.

## 1. 촬영 쪽 — 새 파일만, 원본 불변 (`lessons/13-react/capture360/`)
| 파일 | SHA | 내용 |
|---|---|---|
| `capture_robot_360.launch.py` | 35810661 | v2t `capture_robot.launch.py`(d121beb2) 사본. 바뀐 것 2가지뿐: ① `capture_urdf`를 **설치된 v2t share**에서 import(파일 위치가 runtime 폴더라서) ② RealSense `rgb_camera.color_profile 640,360,30`, `depth_module.depth_profile 424,240,30`, `infra_profile 424,240,30`(infra는 꺼진 채, 같은 센서 크기). 정렬(align_depth)·sync·나머지 검사는 그대로 |
| `pi_capture_360.launch.py` | 6f706642 | runtime v13l `pi_capture.launch.py`(6366a5ed) 사본. bringup include만 위 파일로 |
| `start_capture_360.sh` | 08d47a2b | `start_capture_v2t.sh`(c5551dff) 사본. 마지막 exec만 `pi_capture_360.launch.py` |
| `check_cam_360.py` | dcb50b6e | **구독만**(발행·저장 0). `/camera/color/camera_info` 640×360·공장 K ±.5 px, `/camera/depth/camera_info` 424×240·공장 K, 정렬 깊이 640×360. 틀리면 exit 1(촬영 금지). 속도는 <25 Hz면 WARN만(촬영 저장 4 Hz) |
| `install_capture360_to_pi.sh` | 3c2edab2 | PC에서 1회. PC 파일 8개 = `SHA256SUMS`(da6ba62f) 확인 → Pi 기준 파일 SHA(pi_capture 6366a5ed·start c5551dff·env 390b5c43·orbit_multi a48a8b61·v2t capture_urdf 존재) 확인 → `~/p3_capture_runtime_v13l`을 **새 폴더 `~/p3_capture_360`으로 복사**(있으면 거부, ≤50 MB·디스크 여유 확인) → 8개 복사 → Pi SHA 대조·문법 확인(파일 쓰기 없음). **v13l·v2t overlay는 읽기만** |
| `SHA256SUMS` | da6ba62f | 위 4개 + C2에서 Lv3 승인된 360 묶음 4개: orbit_multi_v1 **d46e53f6**, orbit_auto_roi **1d2875a6**, camera_scale **230a8bdd**, orbit_simple_v2 **36ac1b27**(바꾸지 않음) |

- 명령서 `lessons/13-react/CRUSHED_CAPTURE_COMMANDS_360.md` **14e7e486** — 지난 명령서(a9d1d4d4)와 같은 순서·옵션. 바뀐 것: 폴더 `~/p3_capture_360`, launch `start_capture_360.sh`, launch 뒤 `check_cam_360.py` 1회(RESULT OK일 때만 촬영), PC 복사 폴더 `artifacts/orbit_multi_360/`(480 자료와 분리). 펴기는 그대로 `~/p3_capture_runtime_v13l/unfold_only_v13m.sh`, 접기 금지·눈 감시(12-09 Lv3 주의) 유지.
- **빠진 것(일부러):** pi_pick_ik 360판(34466ddc)은 이 촬영 launch가 부르지 않아 넣지 않았다. 시연·집기 쪽(search_spin 등) 360 전환은 별도 요청.

### 시험
- `capture360/test_capture360.py`: **11/11**(`artifacts/capture360_prep/test_capture360.log`). 세 파일이 원본과 허용된 줄만 다름(줄 단위 diff 화이트리스트), RealSense 인자 정확히 3개, check_cam 판정(정상 통과·480 컬러/깊이·스트림 없음·K .6 px 어긋남 FAIL·저속 WARN만), SHA256SUMS = 파일, camera_scale 360 K 수용·424×240 컬러 거부, grip_box 이동.
- `capture360/check_launch_args_pc.py`: 원본과 360 launch의 `start()`를 PC에서 mock으로 실행(아무것도 안 띄움, PC install에 project3_cameras.xacro·Pi yaml이 없어 URDF·yaml만 두 파일에 같게 대체) → **노드 종류 같음, 다른 RealSense 인자는 세 profile뿐** PASS. 360 쪽 capture_urdf는 설치된 v2t share에서 읽힘.

## 2. 360 색인 도구 — 새 파일 (v2 02b992ff·orbit_box_v2·orbit_box_review는 불변)
| 파일 | SHA | 내용 |
|---|---|---|
| `crushed_index_v3_360.py` | 66b21c40 | v2 사본. 입력 `artifacts/orbit_multi_360`만, **640×360 + 공장 K ±.5 px**가 아니면 폴더 거부(480 폴더는 못 들어옴). 출력 `artifacts/crushed_index_v3_360/`. 자동 상자 = find_roi(camera_scale) + `box_v2_360`(orbit_box_v2.box_v2의 화소 상수를 camera_scale로 옮기고 360 마스크 사용; 원래 box_v2는 import 때 12-07 480 마스크를 읽어 360 사진을 못 받음). M4·리뷰 상자 검사 640×360. report 모드 없음(평가는 나중 별도 prereg) |
| `make_gripper_mask_360.py` | 3385f05b | **360 사진에서 마스크를 새로 만든다**(12-07/12-09 방법 그대로: 25장마다, V<70, 95 %). 480 마스크는 못 씀 — 360은 좌우로 80 px 더 보여서 12-09에 화면 밖이던 오른쪽 손가락이 들어올 수 있다. 원천 바퀴 = **규칙으로 고름: 쓸 수 있는 바퀴 중 가장 먼저 시작한 것**(M2: 원천은 증거 아님, 나머지 모두 C9 cover .95/IoU .70). M3: 모든 바퀴의 그리퍼 관절이 원천 바퀴 중앙값 ±.002(값 기록, 12-09는 .0145). 바퀴 2개 미만이면 거부 |
| `crushed_box_review_v3_360.py` | 487611c6 | orbit_box_review(불변 파일)의 페이지 문자열 2곳만 메모리에서 바꿈(캔버스 960×540, 사진 640·S×360·S). 각 문자열이 정확히 1번 있을 때만, 포트 8767 |

### 시험 `test_crushed_index_v3_360.py` 5e07baaf: **9/9**(`artifacts/capture360_prep/test_crushed_index_v3_360.log`)
- 가짜 360 바퀴 = 12-09 실제 찌그러짐 바퀴 3개를 orbit_convert_360으로 바꾼 것(임시 폴더, 원본 읽기만, 원본 SHA 불변 확인).
- 확인: 360 통과 / 480 원본 폴더 거부 / K .6 px 어긋남 거부 / 원천 바퀴 = 먼저 시작한 것(먼저 복사한 것 아님) / 바퀴 1개 거부 / 회색 띠가 마스크에 안 들어감 / M3 그리퍼 +.0025 거부 / 덮어쓰기 거부 / 규칙 동결 뒤 변경 거부 / 리뷰 상자 y≥360 거부 / 리뷰 페이지 수정 1회만.
- **끝까지 흐름(rules→draft→가짜 리뷰→final): 검토할 장 521 = 480 색인 v2와 같은 수, 바퀴별 고른 장 204/116/201·auto_none 0, M4 세 바퀴 0.0.**
- box_v2_360 vs 480 box_v2를 360으로 옮긴 것: 36장 IoU 중앙값 .974(하위 10 % .939).

## 3. 묻는 것
1. 촬영 묶음(§1) Pi 설치·명령서대로 사용자 촬영 승인. 순서: 사용자 "로봇 사용 가능" → install 1회(마지막 줄 "완료") → 펴기(v13m) → start_capture_360 → check_cam_360 RESULT OK → `--dry` → 실행 → 매회 복사·수 비교.
2. **펴기 1회당 2회·10분 조건:** 사용자 12-09 정정 "편 팔 시간 제한 없음"(STATUS 0-GD). 묶음 A는 3회다. 펴기 1회에 3회(캔)를 허용할지, 아니면 2회+1회로 나눌지.
3. 360 색인 도구(§2) 승인 — 사진이 오면 묻지 않고 mask→rules→draft→사용자 상자 검토→final까지, extract 전 Lv3 보고(CRUSHED-INDEX 규칙과 같음).
4. 역할: crushed2·crushed3는 E5대로 "새 모양 시험용"(학습에 안 넣음)으로 둘지 — E3 360 prereg 때 정한다고 적어 두겠다.
5. 알려진 한계: ① 실제 640×360 영상 0장(공장 K로만 시험). ② orbit_multi 저장 공간 계산은 480 기준 1.7 MB/장 그대로(360 실제 약 .9 MB) → 보수적으로 거부할 수 있음(명령서에 대처 적음). ③ 정렬 깊이는 424×240에서 올려 맞춘 것이라 640×480 깊이보다 성기다 → find_roi 화소 수 기준(84)이 실물에서 맞는지는 `--dry` 결과로 본다. ④ Pi CPU에서 30 fps 정렬이 유지되는지 모름(check_cam이 Hz를 기록).
