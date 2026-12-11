# MISSION-RUN-V1 수정(M1~M4) — Lv3 재검토 요청 (2026-12-10, Claude)

> **Lv3 조건부 승인 뒤 N1 반영(12-10):** hangup_to_interrupt 맨 앞에서 SIGHUP·SIGTERM·SIGINT를 SIG_IGN으로 바꾼다(이 경로만). search_spin 493f11c5 → **42d53743**(diff `SEARCH_SPIN_M2N1_032fd96a_to_42d53743.diff` c29cbda7). test_hangup_stop defe5ce7 8/8(stop 도중 SIGTERM·SIGINT 다시 와도 stop 끝까지 실행). mission_run 3af277ee(APPROVED_PI_SHA = 42d53743), test 42c520e2. 아래 본문의 493f11c5는 대체된 값이다.

## 파일
- `mission_run_v1/mission_run.py` 90f847a2 → **23edfb84**, `test_mission_run.py` b3eb7c0c → **c779de29**(42항목 ALL PASS).
- `demo_nav_pick_test_20261207/pi/search_spin.py` 032fd96a → **493f11c5**(M2(a), diff `lessons/13-react/SEARCH_SPIN_M2_032fd96a_to_493f11c5.diff` 18d5dcab, 40줄). 원본 사본 `artifacts/search_spin_b1_20261210/search_spin_032fd96a.py`.
- 새 시험 `demo_nav_pick_test_20261207/tests/test_hangup_stop.py` cdb179f0(7항목 ALL PASS). 기존 test_pick_measure_b1·search_spin_logic·bin_deliver ALL PASS, grip_inside FAILS 0.

## M1 Pi SHA 사전 대조
- `APPROVED_PI_SHA`에 search_spin.py 493f11c5…(전체 64자)와 gripper_tip_table_v1.json 8a361a05…를 상수로 둡니다.
- `--run`이면 물품마다 실행 전에 `ssh pi 'cd ~/p3_demo_search && sha256sum search_spin.py gripper_tip_table_v1.json'`을 읽습니다.
- 불일치, 읽기 실패, 빈 출력이면 실행하지 않고 미션을 정지합니다(not_run). 시험은 옛 d02538fa, ssh 실패, 빈 출력을 다룹니다.
- 승인 SHA가 바뀌면 상수도 바꿔야 합니다. 지금 상수는 M2(a) 반영본 493f11c5이므로, 이 SHA가 승인되기 전에는 Pi와 일치할 수 없어 --run이 거부됩니다.

## M2 ssh 끊김 = 즉시 정지 — (a) 선택
- search_spin에 모듈 함수 `hangup_to_interrupt`를 추가했습니다. SIGHUP·SIGTERM을 KeyboardInterrupt로 바꿔 Ctrl+C와 같은 `finally: stop()` 경로를 탑니다.
- 끊긴 pty에 쓰면 EIO로 정지 경로가 중간에 죽습니다. 그래서 SIGHUP이면 먼저 stdout·stderr를 `~/p3_demo_search/reports/hangup_*.log`로 돌립니다.
- 설치 위치는 SIGINT 설치 바로 뒤, `rclpy.init(signal_handler_options=NO)` 앞입니다. rclpy가 SIGTERM을 가져가지 않으므로 stop() 발행이 가능합니다.
- 정지 경로에서 팔은 Ctrl+C와 같습니다. 바퀴는 stop, 팔은 그 자리(토크 유지)입니다. 든 채 운반 중이면 사람이 팔을 받쳐야 하는 점도 Ctrl+C와 같습니다.
- (b)를 택하지 않은 이유: (b)는 Pi 프로세스가 ssh와 떨어지므로, 사용자 Ctrl+C(G5 안전 조건)가 바로 닿지 않습니다.
- 가짜 시험(pty.fork로 자식을 세션 리더로 띄운 뒤 master를 닫아 실제 SIGHUP을 받게 함):
  - stop 자리 실행, 종료 130, 끊긴 뒤 출력이 hangup 로그에 모두 남음(EIO로 죽지 않음).
  - SIGTERM도 정지 경로를 타고 종료 130.
  - 설치 순서를 정적으로 검사.
- PC 쪽은 ssh 종료 255를 'unknown'(로봇 상태 모름, 사람 확인 필요)으로 기록하고 미션을 정지합니다.

## M3 물품 1개
- `RUN_MAX_ITEMS = 1`입니다. `run_mission`이 초과하면 ValueError를 냅니다. `main --run`에 2개 이상을 주면 종료 2로 끝나고 실행 폴더도 만들지 않습니다(시험).
- B2b 뒤 여러 개를 허용할 때는 물품 사이에 사람 확인(Enter)과 arm_watch 경고 없음 확인을 넣는 설계를 함께 올립니다.

## M4 건너뜀 코드 근거표 (search_spin 493f11c5 줄 번호)
팔 명령은 pick()의 `leave_home(q0)`(977행)에서 처음 나갑니다. 그 전에는 바퀴(찾기 회전, 접근)만 움직입니다. 찾기 중에 팔이 움직이면 종료 4입니다(문서 7행).

| 코드 | 줄 | 시점 | 팔 | 그리퍼 | 바퀴 | 분류 |
|---|---|---|---|---|---|---|
| 3 | 868 | pick 시작, 대상 좌표 없음 | 명령 0(시작 자세) | 변경 0 | 찾기 뒤 정지 | skip |
| 3 | 1341·1344 | --bin 수거함 못 찾음·위치 계산 실패 | 명령 0 | 변경 0 | 찾기 회전·전진 뒤 정지 | skip |
| 3 | 1352 | --bin 수거함은 찾고 물품 못 찾음 | 명령 0 | 변경 0 | 찾기 뒤 정지 | skip |
| 14 | 920 | 다시 재기 실패(drive_to 안 stop() 뒤) | 명령 0 | 변경 0 | 정지 | skip |
| 14 | 956 | 마지막 재기 실패(접근 stop() 뒤) | 명령 0 | 변경 0 | 정지 | skip |
| 8 | 974 | IK 범위 밖 | 명령 0 | 변경 0 | 접근 뒤 정지 | skip |
| **9** | 995 | --bin, 들기 뒤 held가 거짓 또는 None → go_home | 시작 자세로 복귀 | **닫힘(접촉 위치) 그대로, 열지 않음** | 정지 | **stop으로 옮김** |

- 9를 stop으로 옮긴 근거: held는 "참고용, 근거 없음"입니다(988행 출력 문구). 판정 불가(None)도 9가 됩니다. 그래서 9가 나도 그리퍼에 물품이 있을 수 있고, 그리퍼는 닫힌 채입니다. 사람 확인 없이 다음 물품으로 가면 안 됩니다.
- 3·8·14가 skip인 근거: 셋 다 팔 명령 전이고, 바퀴는 stop() 뒤입니다. 로봇은 빈손입니다(아무것도 집지 않았음). 다만 위치는 찾기·접근으로 바뀌었고, 다음 물품의 첫 회전은 search_spin 회전 안전(종료 5)이 다시 검사합니다.
- 1357·1384의 3은 --bin이 아닌 경로입니다. mission_run은 항상 --bin이라 해당하지 않습니다.

## 질문
1. M1~M4 반영과 search_spin 493f11c5(M2(a))를 승인하나요?
2. 승인하면 Pi 설치 대상이 032fd96a에서 493f11c5로 바뀝니다(install_grip_table_to_pi.sh 1회, Pi 출력 493f11c5·8a361a05·일치). 첫 실물 --bin 1회의 Pi SHA 확인 값도 493f11c5로 바꾸면 되나요?
