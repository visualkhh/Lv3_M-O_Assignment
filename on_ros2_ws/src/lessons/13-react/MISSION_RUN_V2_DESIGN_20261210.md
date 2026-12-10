# MISSION-RUN-V2 설계 초안 — 여러 물품 미션 (12-10 밤 늦게, 「VLA 261210 3」, 코드 0)

인수인계 `HANDOVER_20261210_LATE.md` §2 B. v1(`mission_run_v1/mission_run.py` 3af277ee 계열, Lv3 조건부 승인 M1~M4·N1~N3)을 고쳐 여러 물품을 차례로 넣는다.
**search_spin은 「VLA 261210 1」이 고치는 중이라, 이 설계는 PC 쪽 mission_run만 바꾼다.** Pi 설치·실물은 없다.

## 1. 지금 막힌 것
| 막힘 | 근거 | 풀리는 조건 |
|---|---|---|
| 물품 1개만(RUN_MAX_ITEMS 1) | Lv3 M3: 수거함 식별(B2b) 승인 전 | 사용자가 태그 번호↔수거함 종류를 알려 줌 → `bin_tags.json` confirmed true → Lv3 승인 |
| APPROVED_PI_SHA가 낡음(42d53743) | Pi는 지금 search_spin 50ebef14 | 「VLA 261210 1」 끝 SHA가 나오면 그 값으로 |
| 종료 코드 표가 42d53743 기준 | 그 뒤 BIN-NEAR-FIT·SEEN-START·SPEED-X2·BIN-RESET·WALL-SPLIT·ITEM-COLOR가 들어옴 | 끝 SHA에서 다시 뽑음(아래 §3) |

`bin_tags.json`(5ad27081)은 지금 `confirmed: false`(Claude가 임의로 30=can·31=pet·32=pack). confirmed false면 search_spin은 **어느 태그든 수거함으로 받는다** → 물품이 여럿이면 다른 칸에 넣을 수 있다. 그래서 여러 물품은 confirmed true가 먼저다.

## 2. 바꿀 것 (mission_run v2, 새 폴더 `mission_run_v2/`, v1은 그대로 둠)
1. **SHA 대조 대상 늘림:** search_spin.py·gripper_tip_table_v1.json에 더해 `nav_seen.py`와 `bin_tags.json`을 넣는다. bin_tags는 confirmed 값이 수거함 판정을 바꾸기 때문이다. 값은 Lv3가 승인한 설치본 한 곳(상수)에서만 바꾼다.
2. **여러 물품 허용 조건(코드로 막음):** Pi `bin_tags.json`을 읽어 `confirmed`가 true이고 SHA가 승인값일 때만 2개 이상 받는다. 아니면 지금처럼 1개만이고, 종료 2로 끝나며 폴더도 만들지 않는다.
3. **물품 사이 사람 확인:** 한 물품이 끝나면(0 또는 skip) 결과 한 줄과 Pi 보고서 경로를 보여 주고 Enter를 기다린다. 이때 확인할 것은 셋이다: 팔이 시작 자세인지, arm_watch에 경고가 없는지, 넣은 물품이 수거함 안에 있는지. Enter가 아니라 `q`면 정지한다. 자동 판정은 하지 않는다. arm_watch는 PC 화면 도구라 mission_run이 상태를 읽을 수 없다.
4. **종료 코드 표 다시 뽑기:** 끝 SHA에서 `return done(n)`·`put_back(…, n)`·`return n`을 모두 찾아 v1 M4 형식(줄·시점·팔·그리퍼·바퀴·분류)으로 만든다. 분류 원칙은 v1과 같다.
   - **skip:** 팔이 안 움직였을 때만. 3, 8, 14가 해당한다.
   - **stop:** 그 밖의 코드 모두. 11·12·13(내려놓음)도 stop이다. 내려놓은 물품이 바닥 다른 자리에 남아 다음 찾기가 그 물품을 다시 잡을 수 있기 때문이다.
   - **unknown:** 255.
5. **실행 순서:** 사용자가 준 목록 순서 그대로 한다. 같은 물품 두 번과 누운 물품은 지금처럼 거부한다(search_spin이 세움만 집음). TRASH-GRASP O4가 승인되면 그때 누운 물품을 연다.
6. **기록:** 물품마다 search_spin run id(보고서 `reports/pick_*.json`)와 사진 폴더를 mission.jsonl에 적는다. 사진 옮기기는 지금 pull_photos.sh를 그대로 쓴다.

바꾸지 않는 것: PC는 /cmd_vel·/robot_task를 내지 않는다. 한 번에 Pi 실행은 하나다. 기본은 dry다. 재시도는 없다. Nav2는 쓰지 않는다.

## 3. 사용자에게 물을 것
- **Q-B1. 수거함 태그 번호 ↔ 종류.** 30·31·32번 태그가 각각 캔·페트·팩 중 어느 수거함에 붙어 있는지 알려 주면 `bin_tags.json`을 고치고 confirmed를 true로 바꾼다. 이 파일은 공유 파일이라 바꾸기 전에 「VLA 261210 1」에 먼저 알린다.

## 4. 순서
사용자 Q-B1 답 → 「VLA 261210 1」 끝 SHA → 코드 표 다시 뽑기 → mission_run v2 코드·시험 → Lv3 → (실물은 사용자 "로봇 사용 가능" 뒤)
