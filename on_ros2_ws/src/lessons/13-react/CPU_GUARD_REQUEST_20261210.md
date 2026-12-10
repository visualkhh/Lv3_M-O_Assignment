# CPU-GUARD-01 요청 (2026-12-10 16시대, Claude) — 코드·시험 끝, Pi 미설치

## 0. 근거: run 160756(2a88005c/cafca121 설치본, 종료 14)
- 사용자가 콜라 바로 앞에서 시작 → 1바퀴째 못 찾음(.35 안) → .30 전진 → 2바퀴째 .384 m에서 찾음 → link1 .42 다시 재기: 8 s에 5장만 처리·같은 자리 3장(필요 5) → 14(팔 안 내림). 보인 3장 자리는 맞음.
- stale 6번, 최대 odom 1.2 s·js 1.48 s·scan 1.46 s. LO 76번(실패 0, odom 과대 +55.1°), 정합 최대 1.73 s.
- 오늘 기록 비교: SEEN-FLOOR 전 확인 8~10장·끊김 0~1번 → 뒤 5~7장·2~6번.
- Pi 측정(launch 켬): ICP 400점 중앙 .989 s, 250점 .572 s; add_depth .0617 s; mark_rect .0078 s. search_spin 없을 때 Pi idle 59 %(realsense 56~74 %·pi_cam_relay ~30 %·control 22~30 %·pi_exec ~19 %), 68.6 °C.
- 결론: 회전 찾기 중 10°마다 ~1 s 정합 → 코어 하나 거의 다 씀 → Pi 포화 → 프레임 처리·센서 수신 지연.

## 1. 바꾼 것
| # | 파일 | 내용 | 근거 |
|---|---|---|---|
| 1 | search_spin | `--confirm-need` 기본 5 → **3**(찾기 확인·다시 재기·수거함 확인 모두, ±3 cm 같은 자리·near .10 그대로) | 사용자 12-10 원문 "아까부터 종종 기준을 넘지 못해 인식못한경우가 있는데 조건을 3장으로 내리자." |
| 2 | search_spin | LO 키프레임 점 400 → **250**(`LO_PTS`). 기준 scan·정렬점 재고정은 400 그대로(수거함 둘레 점 기준이 400에서 정해짐) | 기록 4개 재생 정확도 같음(15.11→15.09°, 2.98→2.80°, .56→.57°, 10.51→10.61°), 200점부터 실패. 사용자 "라이다 수 내리고" |
| 3 | search_spin | 정지 10장(`gather`) 동안 새 LO 정합·본 바닥 깊이 넣기 쉼(끝나면 원래 pause 값 복원) | 사용자 "바닥 지도 계산을 그 때 쉬도록". 정지 중이라 놓치는 움직임 없음 |
| 4 | search_spin | 끝낼 때 정합 프로세스를 닫은 뒤 '프로세스 끝남' 문구가 찍히던 것 막음(closing 표시) | 160756 끝 문구 |
| 5 | make_demo_launch | 480 집기 launch(pi_pick_demo.launch.py)에서 `pi_cam_relay.py` 줄을 주석 처리. 생성물 전체를 옛것과 비교: 이 한 줄만 다름. 360 launch는 다시 만들지 않음(그대로) | 사용자 "Pi카메라 자체를 안쓸거니까 꺼도 돼". Pi CPU ~30 % |
| 6 | search_spin·nav_seen | `--guard`(기본 꺼짐, 자동 집기 교사용): 처음 보는 가까운 물체(라이다 .45 m 안, 배운 칸 ±7.5 cm 밖 점 3개 이상, 2 scan 잇달아)이고 바퀴가 움직이는 중(마지막 0 아닌 명령 .5 s 안)이면 바퀴 정지·사진 'guard' → 1 s 비면 계속, 5 s 안 비면 Abort(4). 멈춘 동안 센서 끊김 → Abort. 멈춘 시간은 움직임 루프 시간 상한·안 다가감 판정(`mono()`)에서 뺌. 배우기: 시작 1 s(정지)는 모든 점, 그 뒤엔 .45 m 밖 같은 칸에 2 s 넘게·3번 이상 보인 칸만(걸어오는 사람은 안 배워짐). LO 보정 때 칸도 옮김 | 사용자 "예상하지 않았던 물체가 라이다에 가까이 있다고 잡히면 긴급정지는 해야하는게 맞긴해. 멈췄다가 몇초 이내로 사라지면 사람이 지나간거로 인식해서 다시 작동하는 형식으로." |
| 7 | search_spin | `--move` 음수(후진): 시작 전·가는 중 남은 거리 뒤 띠(rear_gap) 검사 → 막히면 정지·종료 5 | 자동 교사가 후진을 씀 |

- 근접 정지 판정 한계: 처음부터 가까이 서 있던 사람은 '원래 있던 것'으로 봄(Pi 앞 .30 정지·회전 검사가 맡음). 라이다 평면 아래 물체(누운 캔 등)는 못 봄.
- 실제 라이다 기록 4개(움직인 scan 895개) 재생: 움직이는 중 잘못 멈춤 0번. 정지 중에는 가까운 새 점(사람 등) 최대 70점 잡힘(정지 중이라 멈춤 동작 없음).
- GuardMap.update PC .0001 s, Pi 측정 .0003 s(이전 판 기준).

## 2. SHA·diff
- search_spin 2a88005c → **45f2dcd5** (`SEARCH_SPIN_GUARD_2a88005c_to_45f2dcd5.diff` 71431c70)
- nav_seen cafca121 → **121b6474** (`NAV_SEEN_GUARD_cafca121_to_121b6474.diff` 596bed86)
- make_demo_launch 1af8c30e → **89822576** (`MAKE_DEMO_LAUNCH_NORELAY_1af8c30e_to_89822576.diff` d61b25b0)

## 3. 시험(python3, 모두 demo_nav_pick_test_20261207/tests)
- 새 test_guard d0262656: 37 PASS(GuardMap 배우기·걸어오는 사람·멀리 서 있던 사람·다가간 벽·drift / guard_check 비킴·안 비킴·잠깐 빈 것·바퀴 정지·streak 1·꺼짐·센서 끊김 / mono·rear_gap·confirm 3·gather 쉼·LO 250 정적).
- test_lo_replay a19deb89(250점): ALL PASS. "잇달아 3번 실패" 비교 기준만 −.5° → −.1°(250점에서 잃는 양 .23°, 400점 .63°).
- 하네스에 mono·guard 빈 함수만 넣음: test_bin_deliver 9d44f8e6·test_search_spin_logic a950c187·test_photo_log db7ecb93·test_bin_look 88299de0 모두 통과.
- test_lo_solver·test_nav_seen·test_hangup_stop·test_grip_inside·test_pick_measure_b1 통과.
- test_pick360 56a2e7ae: make_demo_launch SHA를 89822576으로 바꿈, T7(설치본 = 2a88005c)만 설치 전이라 FAIL(설치 승인 때 45f2dcd5로 바꿈).

## 4. 설치(승인되면, Pi가 켜진 뒤 Claude가 직접)
1. Pi 백업: search_spin.py.2a88005c·nav_seen.py.cafca121·pi_pick_demo.launch.py.relay(launch 꺼진 상태 확인).
2. `bash pi/install_grip_table_to_pi.sh`(search_spin·nav_seen·표, SHA·import 확인).
3. make_demo_launch.py 복사 → Pi에서 `python3 make_demo_launch.py` → pi_pick_demo.launch.py diff가 relay 한 줄인지 확인.
4. 다음 launch부터 relay 없음(사용자 펴기 → launch → --bin).
