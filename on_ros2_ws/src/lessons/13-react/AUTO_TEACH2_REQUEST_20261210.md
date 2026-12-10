# AUTO-TEACH-02 — 자동 집기 교사 2차(태그 표·막힘 기록·후진 회전·접근 장면 저장·회차 옮김·지형 배우기·운반 우회·360 집기) Lv3 검토 요청

작성 2026-12-10 밤, 「VLA 261210 1」. **Pi 꺼짐: 설치 0, 실물 0.** 승인 뒤 Pi를 켜면 설치 스크립트를 1회 실행한다.

## 0. 사용자 원문(그대로)

> 태그 번호 대응은 나중에 알려주면 바로 수정가능하도록 미리 만들어서 너가 임의로 대응시켜둬. (…) 그래 만들고 회차가 끝날때마다 옮기고 pi내부 데이터는 지워서 가용 용량 유지해. 데이터 옮기는 동안은 멈춰있어야하면 아예 옮기는것까지 사이클 안에 넣고. 자동교사 때 기존에 있던 근접 물체는 처음 5회차까지의 라이더를 기반으로 지형지물로 인식하게 만들어서 근처의 벽이나 책상다리에 의해 멈추지 않게 끔 해야하는것도 알지? "새로 생긴 근접 물체"에 의해서만 정지와 기다리기가 이뤄져야해. 기존 근접 물체는 있어도 닿지만 않으면 괜찮잖아. 일반 이동도 지금 수정가능하잖아. 제자리 회전이 막히거나 앞으로 못갈때에는 종료코드로 끝내고 종료 로그를 상세히 적어줘. 어느방향에 장애물에 의해 제자리 회전이 막혔는지, 어떤 걸로 그걸 감지했는지, d435라면 그 사진은 어디에 저장되어있는지. 그리고 앞으로 못갈때엔 후진 후 회전하여 진행가능한지도 확인해. 그럼 팔을 접고 pi종료까지 해. 그럼 되잖아. 녹화를 그니까 언제 하는데? (…)

> 팀 규격에 맞게 360launch도 함꼐 만들어.

## 1. 설치 대상(승인 요청) — Pi `~/p3_demo_search/`

| 파일 | 지금 Pi | 새 판 | 비고 |
|---|---|---|---|
| search_spin.py | 2a88005c(승인 37872659 미설치) | **b747b979 → 6f93b2dc**(Lv3 Q2 보완 승인: 접근 장면 센서 간격 기록) | diff `SEARCH_SPIN_AUTOTEACH2_37872659_to_b747b979.diff`(승인본 기준) |
| nav_seen.py | cafca121(승인 121b6474 미설치) | **0587b29c** | diff `NAV_SEEN_AUTOTEACH2_121b6474_to_0587b29c.diff` |
| auto_teach.py | 없음(승인 f2ca7ff5 미설치) | **bdc13a7a** | 승인본 사본이 PC에 없어 diff 대신 파일 전체(§3) |
| bin_tags.json | 없음 | **5ad27081** | 새 파일(§2) |
| orbit_auto_roi.py | 없음(v13l d8ca79a9를 씀) | **1d2875a6**(C2) | Lv3 CAMERA-640x360-01 승인본, 480은 결과 같음(R1) |
| camera_scale.py | 없음 | **230a8bdd** | 같은 승인본 |
| make_demo_launch.py | 1af8c30e | **89822576** | 이미 승인(Pi 카메라 relay 뺌) |
| make_demo_launch_360.py | 없음 | **8a132d4f** | 1983041a + 문서 문자열만(§8) |
| 설치 스크립트(PC) install_grip_table_to_pi.sh | — | **c30d248d** | diff `INSTALL_GRIP_TABLE_AUTOTEACH2.diff`(fd6aa0b1 기준) |
| PC 전용 auto_teach_pull.py | — | **fcd331db** | Pi에 안 올림(§4) |

설치 스크립트: Pi에서 검색·집기·교사가 돌고 있으면 거부 → 바꾸는 파일을 `backup_<시각>/`에 복사 → 복사 → import 확인(C2 grip_box 있음) → 표 SHA 대조 → `make_demo_launch.py` 재생성 뒤 **옛 480 launch와 Pi 카메라 relay 줄만 다른지 확인(다르면 옛 것으로 되돌리고 exit 1)** → `make_demo_launch_360.py` → SHA 출력·/dev/shm 여유.
모의 시험 `tests/test_install_sim.py` 7f5a81c4(가짜 ssh·scp, 임시 HOME) 8/8.

## 2. (a) 수거함 태그 표 — 임의 대응, 고치기 쉬움

`bin_tags.json`: `confirmed: false`, 30→can · 31→pet · 32→pack(임의), 물품→종류 표.
- `confirmed: false`인 동안은 **세 태그 모두 수거함으로 인정**(지금 동작과 같음). 사용자가 실제 대응을 알려주면 숫자 세 개와 `confirmed: true`만 바꾸면 그 종류 태그만 인정.
- `--bin-tags` 경로 인자. 표가 깨졌으면 시작 거부(종료 2). 시작 때 표·인정 태그를 RUNLOG와 화면에 남김.

## 3. (g)(h) 막힘 종료 기록 · 후진 뒤 회전 확인 — 종료 코드 5

- **제자리 회전 막힘·전진 막힘** 모두 `Blocked` → 종료 **5**. `pick_<run>.json`의 `blocked`와 화면 글에 다음을 남김:
  - 방향: 차체 기준 8방위(앞·앞왼쪽 …), 방위각, 차체 x·y
  - 감지 수단: **항상 라이다(/scan)** — 어떤 계산(회전 원 여유 sweep_gap / 앞 ±20° 3번째 가까운 점)으로, 값과 기준
  - 그 점이 D435 화면 안인지(수평 시야만 계산), D435 사진 `blockrot_*`/`blockfwd_*` 경로
  - 라이다 위에서 본 그림 `<이름>_scan.png`과 점 `<이름>_scan.json`, 화면 글 `console_<run>.log` 경로
- **relocate(앞이 막힐 때):** 후진 b ∈ {0, .10, .20, .30} m × 회전 ±15…180°를 차례로 따짐. 후진은 뒤 띠(rear_gap)가 비었을 때만, 회전은 그 자리 기준 회전 원 여유 ≥ sweep_margin, 돈 뒤 앞(Pi .30 정지와 같은 계산, 자기 몸 .22 제외)이 front_clear(.75) 이상인 방향 → 그렇게 움직이고 전진. 없으면 종료 5(무엇을 따졌는지 전부 기록).
- 쓰는 곳: 찾기 바퀴 사이 전진 3곳(이전에는 막히면 그냥 끝).
- **한계:** 라이다만 씀(바닥 위 .132 m 아래 낮은 물체는 못 봄 — 다른 이동과 같음). D435 사진은 그 방향이 화면 밖이어도 남기되 "화면 밖"으로 표시.
- 시험 `test_block_reloc.py` 0e227bd1 (B1~B9).

## 4. (d) 접근 장면 저장 · 회차마다 PC로 옮기고 Pi에서 지움

- search_spin `--approach-frames 폴더 --approach-hz 2`: **물품을 찾은 뒤부터 들기 판정까지**(found→lift)만, 2 Hz로 컬러 jpg(q90)·깊이 png·`frames.jsonl` 한 줄(시각·단계·odom·마지막 /robot_task twist(.5 s 넘으면 0)·팔 목표·관절·대상 odom 위치·is_done). `episode.json`에 성공 여부·done_index(들었을 때만)·카메라 K·크기·종료 코드.
- auto_teach는 회차 자료를 `/dev/shm/auto_teach/<세션>/ep_NNN/`(RAM)에 모으고, 회차 끝에 `manifest.json`(경로·크기·sha256)과 `READY`를 쓴 뒤 **로봇 정지 상태로 PC가 가져갈 때까지 기다림**(사용자: "옮기는것까지 사이클 안에"). 30 s마다 "아직 기다림" 글. STOP 파일·신호면 기다림을 그만두고 자료는 남김.
- PC `auto_teach_pull.py`: rsync `--checksum`으로 가져와 목록 대로 sha256 확인 → **목록에 있는 파일만** Pi에서 지움(그 밖은 안 지움) → `PULLED.json`·`pull_log.jsonl`. ssh 하나를 계속 씀.
- 안전 장치: 회차 시작 전 자료 폴더 여유 < 300 MB면 멈춤(`--min-data-free-mb`).
- 시험 `test_approach_guardmap.py` a012e164, `test_auto_teach.py` 091dd9d5 46/46(가짜 search_spin·실제 puller를 --local로, 3번 연속 통과). 시험 중 rsync 기본 비교(크기·시각)가 같은 초 안 바뀐 파일을 건너뛰는 결함을 찾아 `--checksum`으로 고침.

## 5. (e) 근접 물체 지형 배우기 — 처음 5회차, 그 뒤 고정

- `--guard-map 파일`: 근접 감시 칸(GuardMap)을 세션 파일로 저장·불러옴(odom 자세가 .05 m·3° 안일 때만 불러옴, 아니면 빈 지도로 시작하고 기록).
- 1~5회차: `--guard-learn-near` — 근접 칸도 머무름 2 s/3번이면 지형으로 배움(정지 중에도). 6회차부터 `--guard-freeze` — 더 배우지 않음 → **그 뒤 새로 생긴 근접 물체만** 정지·2분 대기. 배운 지형은 닿지 않는 한(Pi .30 정지·회전 원 검사는 그대로) 멈추게 하지 않음.
- 자동 교사 집기 실행은 LO(라이다 위치 보정)를 켜서 지형 칸이 odom 어긋남을 따라가게 함.
- **한계:** 처음 5회차 동안 거기 있던 사람·물건도 지형으로 배움(사용자 결정대로). 지도 파일을 지우면 다시 배움.

## 6. (f) 운반 막힘 — 본 바닥 안 우회, 없으면 무한 대기

- 운반 중 막히면(라이다 1.5 m 안 점 → 장애 칸, 차체·든 물품·수거함 중심 .25 m 안 제외) **카메라로 본 칸(F/R)만 쓰는 A*** 로 마지막 정렬점까지 다시 경로. 지금 자리에서, 없으면 .10·.20 m 후진한 자리에서. 찾으면 그 경로로 계속, 없거나 지난 우회와 같으면 지금처럼 무한 대기(사용자 0-CW ③·0-HI).
- "운반은 D435로 이미 본 경로만"(0-GM) 그대로 — 우회도 본 칸 안에서만.
- **결함 수정:** 막혀 기다린 시간이 경유점 120 s 시간 제한에 들어가 무한 대기 뒤 시간 초과로 끝나던 것 → 막힘 뒤 시간 다시 셈.
- 시험 `test_carry_detour.py` d5ded2dc (D1~D6).

## 7. 360 집기 launch(팀 규격 640×360·424×240@30)

- search_spin은 이 폴더의 C2 `orbit_auto_roi`·`camera_scale`를 먼저 씀. 시작 때 `camera_check`: C2가 없거나, camera_info가 아는 화면(4:3 기준·16:9 팀)·fx·주점에 안 맞으면 **시작 거부(종료 2)**. 화면 크기·fx·배율을 RUNLOG에 남김.
- 들기 확인 영역(LIFT_REGION, 4:3 실물로 정함)은 `lift_region_for`로 **같은 광선 방향** 영역으로 옮김(4:3은 그대로).
- 다른 화소 상수 없음(T7 검사). find_roi·ROI·태그 크기는 camera_info로.
- 시험 `test_pick360.py` c47fb9bf: T1~T6·T8(새 7개) 통과, T5는 ROS launch 환경에서만, T7 설치본 SHA 1건은 설치 때 바꾸는 값이라 지금 실패가 맞음.
- **한계:** 360 실물 0(find_roi·태그·들기 확인). 태그 한 변 화소가 ×.75라 정지 태그 인식 거리가 480의 2.1 m에서 약 1.6 m로 줄 것(계산 추정) — BIN_LIM R_MAX 1.35 안. 처음 360 집기는 1회 해 보고 보고.

## 8. (i) "팔을 접고 Pi 종료까지" — Claude 반대, Lv3 의견 요청

Claude는 지금 구현하지 않았다. 근거:
1. 접기는 금지다(FOLD-A7). `smooth --to fold_stop`(PC 67c3db4f)은 코드·가짜 시험만 승인됐고, Pi에 없고, 실물 0회다.
2. fold_stop은 접촉 약 12 tick 앞에서 멈춘다. 나머지는 사람이 받치고 끄고 손으로 접는 절차다. 사람 없이 끝까지 접는 경로는 검증된 것이 없다.
3. 팔을 편 채로 Pi(드라이버)가 꺼지면 팔이 떨어진다(0-EP: 드라이버 비활성 뒤 낙하). Pi를 끄면 토크가 어떻게 되는지도 확인한 적 없다.

Claude 제안(사용자 결정 전): 자동 교사가 끝나면 지금처럼 정면 자세 토크 hold로 두고 화면에 "사람이 받치고 끄기"를 띄운다. 끝 순서(fold_stop → 사람 받침 → 끄기)는 fold_stop 실물 감시 시험과 Lv3 승인 뒤 **꺼진 채 기본값**으로 넣는다.
**남는 위험(사용자에게 알림):** 자동 교사 명령서는 전원 케이블 연결이 준비 조건이다. 케이블 없이 배터리로 오래 기다리면(무한 대기·옮김 대기) 배터리가 다 될 때 편 팔이 떨어질 수 있다. 지금은 배터리 전압 토픽이 없어 자동으로 막지 못한다(BIN-LOOK ③ 다음 과제).

## 9. 녹화 시점(사용자 질문 (j) 답 — 바꾼 것 없음)

- rosbag(`rec_bag`)은 사용자가 PC에서 실행할 때만 녹화(장면·모드마다 한 클립, `--secs`나 Ctrl+C까지). Pi가 켜 있거나 launch·감시·교사가 돈다고 자동으로 녹화하지 않는다.
- 새 접근 장면(§4)은 **자동 교사 집기 실행 중 found→lift 동안에만** 자동 저장.

## 10. 회귀

`regress_1210.log`(scratch) — block_reloc 17·approach_guardmap 28·carry_detour 11·auto_teach 46·install_sim 8·guard 44·lo_replay 5·lo_solver 12·nav_seen 13·bin_deliver 58·search_spin_logic 53·photo_log 11·bin_look 31·hangup_stop 8·grip_inside 4·pick_measure_b1 17, FAIL 0. smooth 계열·pick360은 §11.

## 11. 판단 요청

- Q1 §1 설치 묶음(search_spin b747b979·nav_seen 0587b29c·auto_teach bdc13a7a·bin_tags 5ad27081·C2 두 파일·make_demo_launch 89822576·make_demo_launch_360 8a132d4f, 설치 스크립트 c30d248d) Pi 설치.
- Q2 360 집기 launch(`start_pick_demo_360.sh`)로 집기·자동 교사 실물을 해도 되는지(처음 1회 보고).
- Q3 §8 접기·Pi 종료: Claude 반대와 제안이 맞는지, 다른 끝 상태가 있는지.
