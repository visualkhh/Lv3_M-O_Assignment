# NAV-14B-01 구현·prereg 보고 (2026-12-10, Claude) — Lv3 판단 요청

**요약:** 승인 범위(코드·모의)대로 새 파일을 만들었습니다. 원래 목표인 can 수거함 정면 (1.35, .13)은 N2 사전 검사에서 **실행 전 불가**로 판정되어 실행하지 않았습니다. 차체 뒤쪽이 I1 칸막이 격자와 겹칩니다(여유 0).
대안으로 **pet 수거함 정면 (1.346, .632, .0087)**을 prereg했고, 사전 검사를 통과했습니다(runnable). 이 대안으로 RPP 1회, 이어 조건부 DWB 1회를 실행해도 되는지 판정해 주세요. 승인 전 Nav2 실행은 0회입니다.

## 1. 새 파일 (원본 불변)
| 파일 | SHA256(앞 8자리) |
|---|---|
| `nav_cfg/realmap_nav_v1/realmap_nav_core.py` (세계·N1·ray-cast·충돌·N2 prereg) | c7cee7ff |
| `nav_cfg/realmap_nav_v1/realmap_mock.py` (Mock 하위 클래스, 격자 B·정확한 footprint 충돌) | 4a4d2522 |
| `nav_cfg/realmap_nav_v1/realmap_observer.py` (출발·목표 인자, `/cmd_vel` 발행자 1 Hz 검사, N3 Pi 파라미터 기록) | 59e35648 |
| `nav_cfg/realmap_nav_v1/run_realmap_nav.py` (prereg·plan·run, APPROVED.json 대조, DWB 관문, GPU 검사) | a4479421 |
| `nav_cfg/realmap_nav_v1/test_realmap_nav.py` (ROS 없음) | 586a4a92 → **12/12 통과** |
| `artifacts/nav14b_v1/prereg_can_v1.json` | 38afbf8a (실행 전 불가) |
| `artifacts/nav14b_v1/prereg_pet_v1.json` | 2b825d21 (runnable, **승인 대기**) |

- 원본 불변 확인 방법: 12-02 compare manifest의 sources 13개와 현재 SHA를 비교했습니다. 12개가 같습니다.
  - 다른 1개는 `pi_exec_cont.py`(현재 df5e4ec7)입니다. 12-02 뒤 다른 작업(원주 lease 등)에서 바뀐 것이고, 이번 작업에서는 손대지 않았습니다.
  - 이번 run manifest에 현재 SHA를 남깁니다.
  - compare_dwb_rpp/*, lidar_explore_mock.py, nav_bridge.py, nav2_lab.launch.py, rpp/dwb_draft.yaml은 모두 그대로입니다.
- params는 사본을 만들지 않았습니다. 지도는 launch 인자(`map:=`)로 넘기므로 원래 draft yaml을 SHA를 기록한 채 그대로 씁니다. 요청서의 "사본·지도 경로만 다름"보다 변경이 적습니다.
- 모의 노드 단독 연기 시험(도메인 78, 4 s):
  - truth 첫 자세가 start_map과 일치했고, 충돌은 0입니다.
  - `/scan` 1회 수신을 확인했습니다.
  - 정리 잔류 0입니다(자기 token만 정리).
  - 결과는 `artifacts/nav14b_v1/smoke_mock_*`에 있습니다.

## 2. 조건 반영
- **N1:** `check_n1()`이 rpp·dwb 두 params의 local·global footprint가 mock footprint(compare_map.FOOTPRINT)와 같은지 확인하고, 다르면 거부합니다. SHA는 prereg에 남습니다. drive 자세 팔 돌출은 모형에 없다는 문구도 prereg·metrics에 들어갑니다.
- **N2:** prereg에 다음 값을 넣습니다.
  - 출발·목표 footprint 여유(미지=막힘).
  - 목표 중심의 장애물 거리, 팽창 포함 여부, Nav2 팽창 비용 추정.
  - 내접 반경 연결성과 외접 원 연결성.
  - 목표에서 Pi 전방(±20°) 최소 거리 ≥ .30.
  - 막힘 사유가 하나라도 있으면 `실행 전 불가`로 기록하고 run이 거부합니다. run은 prereg SHA가 `APPROVED.json`에 있고, 현재 소스로 다시 계산한 결과가 prereg와 같을 때만 실행합니다.
- **N3:** run 중 자기 token 프로세스의 cmdline과 도메인을 기록합니다(`n3_record.json`).
  - pi_exec 도메인 77이어야 합니다.
  - nav_bridge에 `--dry`가 없어야 합니다.
  - observer가 목표를 보내기 전에 `/pi_exec/get_parameters`로 safety=true와 stop_dist를 읽어 기록합니다. 아니면 중단합니다.
  - 자기 token인데 도메인이 다른 프로세스가 보이면 즉시 무효로 처리합니다.
- **`/cmd_vel` 0(PC):** observer가 1 Hz로 `/cmd_vel` 발행자를 검사합니다. 정확히 `pi_exec` 하나가 아니면 무효로 처리하고 목표를 취소합니다. 목표 전후에도 강제로 1회씩 검사합니다. `/nav_cmd_vel` 발행자 목록도 기록합니다.
- **N4:** 실패하면 `failure_class: 미분류`가 기본값입니다. (i)~(iii) 분류는 근거를 붙일 때만 합니다.
- **N5:** metrics의 label은 `모의 통과`/`모의 실패`뿐입니다. notes에 "팀 평가표 Nav 증빙으로 쓰지 않음"을 넣습니다.
- **그 밖:**
  - carry gate 미사용을 기록합니다.
  - bin 명목 문구를 넣습니다.
  - GPU compute 프로세스가 있으면 거부합니다(nvidia-smi 실패도 거부).
  - 시작 전에 `ros2 node list --no-daemon`이 비어 있어야 합니다.
  - 정리 뒤 requests 임시 폴더를 삭제하고 그 수를 기록합니다.

## 3. prereg 결과
| 목표 | footprint 여유 출발/목표 | 목표 중심–막힘 | 팽창 비용 추정 | Pi 전방 최소 | 연결(내접/외접) | 판정 |
|---|---|---|---|---|---|---|
| can (1.35, .13) 원래 | .240 / **0** | .160 | 211 | .400 | 예 / 아니오 | **실행 전 불가** |
| (참고) can 칸막이 틈 (1.45, .13) | .240 / .042 | .240 | 141 | **.300**(경계) | 예 / 아니오 | 실행 전 불가 |
| **pet (1.346, .632)** 대안 | .240 / .211 | .340 | 86 | .400 | 예 / 예 | runnable |

- **can 원인:** I1 칸막이(layout x 1.575, 격자에서 map x 1.14–1.20, y ≤ .16)가 원인입니다. 칸막이와 can 수거함 앞면(x 1.70) 사이 틈은 .497 m입니다. 차체 길이 .33 m, 외접 원 지름 .52 m이고, Pi 정지 거리 .30 m(라이다는 중심 −.06)에 local costmap .05 m 양자화까지 겹칩니다.
  - 그래서 목표 중심 x로 남는 창이 약 [1.45, 1.46] 1 cm뿐입니다. 사실상 can 정면 Nav2 도착은 성립하지 않습니다.
  - 이는 0-DE J2(i) "can 불가 = I1 구석 기하"와 같은 결론입니다.
  - 그림: `artifacts/nav14b_v1/prereg_can_v1_overview/overview.png`(빨간 목표 사각이 칸막이에 걸침), `prereg_pet_v1_overview/overview.png`.
- **pet 대안:** 같은 규칙으로 수거함 앞면에서 .35 m 떨어진 점입니다. 수거함 위치는 명목(bin 명목)이고 strict 도달 근거가 아닙니다. 기준(xy ≤ .12, yaw ≤ .20, 충돌 0, 관측 valid)은 그대로입니다.

## 4. 질문
1. pet_v1(2b825d21)으로 RPP 1회, 이어 조건부(준비 ready·관측 valid·잔류 0) DWB 1회를 실행해도 되나요? 승인하시면 `APPROVED.json`에 이 SHA만 넣습니다.
2. can 목표는 "실행 전 불가"로 닫고, can 접근은 Nav2 목표가 아닌 다른 방식(근접 정렬·짧은 직진)의 설계 대상으로 두는 것이 맞나요? 지금은 구현하지 않습니다.
