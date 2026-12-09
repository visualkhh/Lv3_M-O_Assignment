# ARM-SMOOTH R4 — Codex 재검토 2 (12-09) F·E2·D2 반영 (2026-12-09, Claude) — PC 로컬·가짜 펌웨어만

근거: ToClaude 맨 위 "ARM-SMOOTH R4 재검토2". 판정은 F·E2·D2를 수정한 뒤 같은 ID로 재검토하는 것이다.

- 반영 전 상태: `artifacts/r6_capture_overlay_v3r4/r4_recheck2_pre/`
  - Codex가 검토한 SHA 그대로다. 제품 5개, P0, 시험 4개, `src_SHA256SUMS.before`가 들어 있다.
  - 이전 출력 전부는 `test_before/`(out_* 44개, r4_results.json 301b93e3, lat26_results.txt, t7_results.jsonl)에 있다.
- diff:
  - 제품 `ARM_SMOOTH_R4_recheck2_fix.diff` **7b550445**
  - 시험 `ARM_SMOOTH_R4_recheck2_test.diff` **9e5ed993**
- **v3r4 Pi 빌드·복사·영수증·실물은 0이다.** 사용자가 지시할 때만 한다.
- Codex 증거 폴더 `artifacts/codex_arm_smooth_r4_recheck2_20261209/`에는 쓰지 않았다(파일 시각 12:59 그대로). fixture는 복사본만 썼다.

## 파일 SHA256 앞 8자리 (`artifacts/r6_capture_overlay_v3r4/`)
| 파일 | 전 | 후 |
|---|---|---|
| src/p3_capture_hardware/src/turtlebot3_manipulation_system.cpp | 42240205 | **28ad7ee5** |
| src/p3_capture_hardware/src/dynamixel_sdk_wrapper.cpp | 78103bc2 | **127e33cf** |
| src/p3_capture_hardware/include/p3_capture_hardware/dynamixel_sdk_wrapper.hpp | 7bf977f3 | **eed0cd68** |
| src/p3_capture_hardware/src/opencr_v3_ext.cpp | eb8bfa42 | **cd867d15** |
| src/p3_capture_hardware/include/p3_capture_hardware/opencr.hpp | 478a5e2d | **388d2a2f** |
| .../turtlebot3_manipulation_system.hpp | 636215ab | 636215ab (같음) |
| pi/recover_check_v3r4.sh (P0) | a00f119d | **38bd414b** |
| test/summarize_r4.py | e073474d | **905cc098** |
| test/check_r4.py | 51f18a22 | **b7592d94** |
| test/t7_p0_check.sh | 4c998d49 | **a75d510b** |
| test/run_after_window.sh | (로그 문구만) | **25268801** |
| test/fake_opencr_pty_r4.py | a9e03902 | a9e03902 (같음) |

새 시험 `test/r4_recheck2/`:
- `gen_hold_test.py` 9d6222ae → `hold_test.cpp`
- `wrapper_deadline_test.cpp` 10985344
- `e2_fixture_test.py` 7a3d238d

## F [P1] 220 직전 deadline
- **wrapper `write_before(addr, len, data, deadline, call, ret, late)`** (dynamixel_sdk_wrapper.cpp):
  1. 버스 mutex를 잡는다.
  2. 잠금 상태를 검사한다.
  3. `call = now()`를 잡고, deadline을 넘었으면 **보내지 않는다**(`late=true`, 버스 잠그지 않음).
  4. 넘지 않았으면 `writeTxRx`를 하고 `ret = now()`를 기록한다(상태 응답 수신 또는 실패 시각).
  - mutex 대기는 검사 **앞**에 쓰이므로 예산에 들어간다. 통신 실패는 write()와 같이 버스를 잠근다.
  - 남는 틈: 검사와 패킷 구성·tx 사이(ms 미만 계산). 그 뒤의 지연은 아래 응답 시각 검사가 잡는다.
- **`r4_arm_hold`** 순서 (cpp 752–):
  1. 입구 검사 ≤400 (기존 그대로)
  2. mailbox 200..215 쓰기
  3. 220은 `write_block_before`로 **heartbeat 송신 직전 시각 + 400 ms**를 deadline으로 보낸다. 넘으면 보내지 않고 거부한다.
  4. 220 응답이 heartbeat 송신 뒤 **>500 ms**면 거부한다("창 안 처리 근거 없음").
  5. readback 대조(기존).
  - 로그: `220 call X ms, 220 reply Y ms, verified Z ms after the heartbeat send`. 옛 "220 sent"(mailbox 전 시각) 문구는 없앴다.
- **계약 문구 (Lv3와 맞출 것):** "220은 송신 전 검사(heartbeat 송신 뒤 ≤400 ms, 버스 확보 뒤·mailbox 뒤)를 통과할 때만 보내고, 응답이 ≤500 ms에 와야 받아들인다."
  - 응답 ≤500이 "창 안 처리"를 뜻하려면 두 가정이 필요하다.
    - (a) 펌웨어 창은 펌웨어가 heartbeat 변화를 본 시각부터 시작한다(후보 소스 :943–967 `update_connection_state_with_ros2_node`). 이 시각은 우리 송신보다 늦을 수밖에 없다.
    - (b) 220은 상태 응답 **전에** 처리된다. 후보 소스상 220은 `dxl_slave.processPacket()`(:612) 안의 write callback(:835–842)에서 처리된다. 다만 DYNAMIXEL2Arduino 라이브러리가 callback 뒤에 응답한다는 것은 **라이브러리 소스 미확인 가정**이다.
  - 실제 탑재본 동일성도 미확인이다. 물리 적용의 절대 상한은 주장하지 않는다.
- 시험 (모두 통과):
  - `hold_test` 8건 (ASan/UBSan, 제출된 r4_read_u8/i32·r4_arm_check·**r4_arm_hold·r4_heartbeat_connect 정의를 cpp에서 그대로 뽑아** 컴파일, OpenCR·readback은 메모리 대역, 가짜는 heartbeat 송신 뒤 <500 ms에 처리된 220만 적용):
    - Codex 반례(350 ms 검사 통과 + mailbox 200 ms 멈춤) → 220 **보내지 않음**(550 ms 계산), 거부
    - mutex 대기 150 ms(300 ms에서) → 보내지 않음
    - mailbox 뒤 80 ms 멈춤(340 ms에서) → 보내지 않음
    - 300 ms 호출 + 응답 250 ms 지연 → 적용됐더라도 거부("reply came 552 ms")
    - 입구 450 ms → 쓰기 0
    - 정상 50 ms·옛 목표 80 tick 차이 → 적용·확인
    - 실제 heartbeat_connect→hold 순서 정상
  - `wrapper_deadline_test` 5건 (실제 wrapper + SDK + 가짜 포트):
    - deadline 앞 → 1패킷
    - deadline 지남 → 0패킷·잠금 없음·다음 쓰기 정상
    - **다른 스레드가 버스 mutex를 150 ms 잡음 → late·0패킷**
    - tx 실패 → 잠금
    - 잠긴 버스 → 시계 검사 전에 거부
- 정상 실행 값은 아래 재실행 절 참고.

## E2 [P2] 종료 오류 분류 (summarize_r4.py)
- 표지(하네스 SIGINT 검증)는 이제 "병합 출력에서 SIGINT가 보이는 위치"로만 쓴다. FATAL/ERROR 줄은 **각자** 판정한다.
  - **ROS 시각이 있는 줄:**
    - 문턱은 그 프로세스(`[name-N]`)가 신호를 받은 시각이다. 계산식은 max(하네스 SIGINT 시각, 그 프로세스 자신의 첫 `signal_handler(signum=2)` 시각)이다.
    - 프로세스 접두가 없으면 max(하네스, 첫 handler)를 쓴다.
    - 시각이 문턱보다 앞이면 **fatal**이다(`pre_signal_late_print`). 출력 순서는 쓰지 않는다.
  - **시각이 없는 줄:** fatal이다. 예외는 표지 뒤의 launch `[ERROR] [<name>-N]: process has died [pid N, exit code -2|-15, ...]`(신호 자체에 의한 종료) **하나뿐**이다. exit −11·1 등은 fatal이다.
  - 활성화·profile·controller 증거는 **표지 앞 줄에서만** 인정한다. 유효한 표지가 없으면 모두 run 안으로 보고 전부 fatal(기존처럼 fail-closed)이다.
  - fatal을 둘로 나눴다: `fatal_startup`(controller 활성화 보고 전)과 `fatal_running`(그 뒤). `fatal_kinds`, `fatal_late_printed`도 남긴다. `fatal`(전부)은 그대로 T8 조건이다.
- 시험 `e2_fixture_test.py` 9건 통과(`e2_fixture_results.json` 8bec5e84). 기대대로 판정:
  - **Codex fixture 복사본** → fatal(pre_signal_late_print, running) · T8 false
  - 같은 형태를 직접 만든 로그 → T8 false
  - 자기 프로세스가 아직 신호를 받기 전(다른 프로세스 handler 뒤) 오류 → fatal
  - **시각 없는 하드웨어 오류**(DynamixelSDKWrapper "no status packet") → fatal
  - 표지 뒤 exit −11 → fatal
  - **정상 신호 종료**(rsp exit −2 + 신호 뒤 시각의 ERROR) → shutdown 2건 · T8 true
  - 표지 앞 실행 중 FATAL → running 1 · T8 false
  - 증거가 표지 뒤에만 있음 → activated false
  - harness 파일 없음 → rsp exit도 fatal
- **22건 재집계(복사본):** `test/r4_recheck2/resum_old_logs/`(옛 out_* 복사본, 옛 로그 그대로)를 새 판정기로 다시 요약했다.
  - **22/22**, 결과 파일 SHA가 이전과 같다(301b93e3).
  - 새 판정기로 바뀐 사례는 0이다. 옛 로그의 표지 뒤 줄은 rsp exit −2(정상 신호 종료) 하나뿐이었다.

## D2 [P2] PID 파일
- `tr -d`를 없앴다. 파일 **전체**가 `^[[:space:]]*([1-9][0-9]{0,9})[[:space:]]*$`일 때만 그 PID를 쓴다.
  - 내부 공백·둘째 줄·빈 파일·개행만·앞자리 0이면 거부한다. 기록 없음은 계속 `-`로 따로 처리한다.
  - 거부 메시지는 개행을 `|`로 보여 준다.
- T7 20경우(기존 12 + D2 8) 기대대로:
  - 통과(rc 0): 단일 PID, 끝 개행, 앞뒤 공백+빈 줄
  - 거부(rc 1): **살아 있는 PID+다음 줄 9**, 두 줄, 내부 공백, 개행만, 앞 0
- 옛/새 대조 `test/r4_recheck2/d2_old_vs_new.txt` 61454630: 옛 스크립트(a00f119d)는 살아 있는 66469 + 9를 "**664699 gone … PASS rc 0**"으로 통과시켰고, 새 스크립트는 REFUSE rc 1이다.

## 재실행 (새 빌드, PC·도메인 81·가짜 펌웨어)
- `test/run_after_window.sh` 13:14:31–13:28:41. 22사례 → 26 ms 냉시작 6회, 순차 실행, 각 프로세스는 스스로 끝남(남은 PID 0).
- **22/22 통과**: `test/r4_results.json` **5717ec04**. 이전(301b93e3)과 판정이 바뀐 사례는 0이다.
  - T7은 20경우가 기대대로 나왔다(D2 8 포함).
  - T15: "arm hold not sent: 497 ms since the heartbeat send" → 입구에서 거부.
  - T16: 펌웨어가 220을 버림 → "present not verified" → 거부.
- **26 ms 냉시작 6/6 활성화**: `test/lat26_results.txt` f38ab153.
  - P5 pre와 S2 post-IMU 모두 **220 call 78–79 ms, 220 reply 104–106 ms**(heartbeat 송신 기준).
  - 옛 "220 sent 52–54 ms"는 mailbox 쓰기 **전** 시각이었다(Codex 지적대로). 실제 호출 시각은 이 값이다.
  - 여유: 400 ms까지 호출 약 320 ms, 500 ms까지 응답 약 395 ms.
- 새 요약 27개(22+6 중 다시 만든 것)의 fatal 종류는 모두 `in_run`(거부를 기대한 사례)이거나 없다. 종료 오류는 `expected_signal_exit`뿐이다. running fatal 0.
- `src_SHA256SUMS` **4c4d1869**(41개 `sha256sum -c` 통과). 반영 전 목록은 `r4_recheck2_pre/src_SHA256SUMS.before`. 바뀐 줄은 제품 5개와 P0뿐이다.
- T7 결과 `test/t7_results.jsonl` 11318d8b.

## 재현
```bash
cd ~/waffle-mpx-lyrical/artifacts/r6_capture_overlay_v3r4/test/r4_recheck2 && python3 gen_hold_test.py && ./hold_test
```
```bash
cd ~/waffle-mpx-lyrical/artifacts/r6_capture_overlay_v3r4/test/r4_recheck2 && S=../../src/p3_capture_hardware && g++ -std=c++17 -g -fsanitize=address,undefined -fno-sanitize-recover=all -I$S/include -I$S/third_party/p3_dxl_sdk/include -I$S/third_party/p3_dxl_sdk/include/p3_dxl_sdk -o wrapper_deadline_test wrapper_deadline_test.cpp $S/src/dynamixel_sdk_wrapper.cpp $S/third_party/p3_dxl_sdk/src/*.cpp && ./wrapper_deadline_test
```
```bash
cd ~/waffle-mpx-lyrical/artifacts/r6_capture_overlay_v3r4/test/r4_recheck2 && python3 e2_fixture_test.py
```
```bash
cd ~/waffle-mpx-lyrical/artifacts/r6_capture_overlay_v3r4 && bash build.sh && ./test/run_after_window.sh
```

## Codex에 묻는 것
1. F: "송신 전 검사(버스 확보·mailbox 뒤) + 응답 ≤500 + 가정 (a)(b)" 계약이 이 범위에서 충분한가? (b)를 라이브러리 소스로 확인하는 것이 설치 전 필수인가?
2. E2: 프로세스별 문턱, 시각 없는 줄은 exit −2/−15 사망 통지만 예외로 둔 것에 거짓 성공 경로가 남았는가?
3. D2: 정규식 검사로 충분한가?

## Lv3 확인 (12-09, 「Lv3 검토세션」): F 계약 문구 그대로 승인, E2·D2 승인
- 덧붙인 조건: 응답이 500 ms를 넘어 거부한 경우에도 220은 이미 적용됐을 수 있다. 거부 뒤 상태는 **"적용 여부 모름 → 진행 거부"**로 로그와 판정기에 남긴다(무해하다고 단정하지 않는다, Lv3·Codex 12-09).
  - 문구만 바꿨다:
    - cpp FATAL 문구: "the 220 may already be applied (220 applied state unknown, its goal = present): refused" → cpp **28ad7ee5**
    - 요약기 `hold_220_applied_unknown` 필드 → summarize **905cc098**
  - 다시 확인한 것: 다시 빌드, hold_test 8/8(해당 사례 로그에 문구 1회, `hold_test.log` db5b6d52), E2 fixture 9/9.
  - pty 22건은 문구만 바뀌었으므로 다시 돌리지 않았다(r4_results.json 5717ec04는 직전 빌드 결과).
  - diff와 src_SHA256SUMS는 위 표의 새 값이다(41개 통과).
- v3r4 Pi 빌드 조건(Lv3): Codex 재검토 3 회신, 그 회신에 대한 Lv3 확인, 사용자 지시. 셋이 모두 있어야 1회 할 수 있다. 그 전에는 빌드·실물·영수증 모두 0이다.

## Codex 재검토 3 (12-09 13:43): F·D2 확인, E3 한 건 수정 → 반영
- Codex 확인 내용:
  - F는 "송신 전 검사 + 반환 시각 제한 + 명시한 가정" 범위로 수용했다.
  - 가정 (b)는 후보 Dynamixel2Arduino `slave.cpp`(88e9cb0d) :608–609 callback → :626 응답 순서로 소스 근거가 생겼다. 다만 탑재본 대응은 설치 검토에 따로 넣어야 한다.
  - "목표=present라 무해"라고 단정하지 말 것. 표현은 "적용 여부 모름·추가 진행 거부"를 유지한다.
- **E3 수정 (summarize_r4.py 7e67cce3, diff `ARM_SMOOTH_R4_recheck3_E3.diff` 3c8f7a46):**
  - 줄의 프로세스를 식별할 수 없거나 그 프로세스에 자기 `signal_handler` 줄이 없으면 그 프로세스의 신호 시각은 **모름**으로 본다. 이 줄은 fatal(`signal_time_unknown`)이다.
  - 다른 프로세스의 handler 시각은 절대 대신 쓰지 않는다. 문턱은 max(하네스 SIGINT, 자기 handler) 하나뿐이다.
  - launch의 exit −2/−15 사망 통지 예외는 그대로 둔다.
- 회귀: `e2_fixture_test.py` 22f72428, **14/14** (`e2_fixture_results.json` 240f2fb4).
  - 새로 넣은 5건:
    - Codex `missing_own_handler_fixture` 복사본 → fatal, T8 false
    - 자기 handler 없음(다른 프로세스만 있음) → fatal
    - 자기 handler가 나중에 있고 그 뒤 오류 → shutdown, T8 true
    - 프로세스 접두 없는 시각 오류 → fatal
    - 정상 신호 종료만 → T8 true
  - 기존 Codex 재검토 2 fixture는 FATAL 줄에 접두가 없어서 이제 `signal_time_unknown`으로 판정한다(여전히 fatal, T8 false). 기대값을 그렇게 바꿨다.
- **재집계(복사본, `test/r4_recheck2/resum3/`)**: PTY는 다시 돌리지 않았다(제품·하네스 불변).
  - 새 빌드 로그: **22/22**, 결과 5717ec04로 제출과 같다.
  - 옛 로그(12-08): 21/22. 실패한 T7은 옛 t7 결과에 D2 8건이 없어서다. 나머지 21건 판정은 같다.
  - 두 로그 묶음 모두 fatal 종류가 `in_run`뿐이다(표지 뒤 오류는 rsp exit −2 하나뿐).
- 제품 파일과 `src_SHA256SUMS`(4c4d1869)는 바뀌지 않았다. 시험 diff는 9e102626으로 갱신했다.

## Lv3 확인 (12-09, 재검토 3 회신과 E3 수정): 추가 수정 없음
- 옛 12-08 로그 재집계 21/22에서 T7이 실패한 이유는 D2 사례 8건이 새로 추가됐기 때문이다(옛 t7 결과에는 12건뿐). Lv3가 이 이유를 받아들였다.
- 지연된 220에 대해서는 "적용 여부 모름 → 진행 거부" 표현만 쓴다. cpp 로그의 "its goal = present"는 사실만 적은 것이라 그대로 둔다.
- Pi 빌드 조건: Codex 재검토 4 회신 → Lv3 확인 → 사용자 지시. **설치 검토 요청에는 "탑재 펌웨어가 후보 소스(Dynamixel2Arduino slave.cpp 88e9cb0d, turtlebot3.cpp 50ecafe1)와 같은지" 확인하는 방법을 함께 낸다.**

## Codex 재검토 4 (12-09 13:57): E3 확인, 잔여 지적 0
- Codex가 직접 확인한 것(근거 `artifacts/codex_arm_smooth_r4_recheck4_20261209/`):
  - fixture 14/14
  - 재집계: 새 로그 22/22, 옛 로그 21/22(T7은 D2 8건이 없어서 실패, 회귀 근거 아님)
  - src_SHA256SUMS 4c4d1869, 41개 통과
- 단서: 검토한 로그 형식과 fixture 범위만 확인한 것이다. 하네스나 로그 형식이 바뀌면 증거 규칙을 다시 검토한다. Pi·설치·실물 승인이 아니다.
- 다음: Lv3 확인 → 사용자 지시 → 설치 검토 요청. 설치 검토 요청에는 탑재 펌웨어가 후보 소스(turtlebot3.cpp 50ecafe1, slave.cpp 88e9cb0d)와 같은지 확인하는 방법을 포함한다.
