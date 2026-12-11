# 자동 집기 교사 사용 안내 (12-10, AUTO-TEACH-01)

> **【12-11 12:10 지금 Pi 판】 search_spin 75cd37fe**(= b34d9c00 + 「VLA 261210 4」 FRONT-FRAC-01: `--bin` 정렬점 재고정에서 정면 점 짝·수거함 상자 짝 막이 — 자동 교사 동작과는 상관없음, 4가 설치). 그 앞 판 b34d9c00(= d5056462 + 「VLA 261210 3」 O4-NEAR-01, 3이 11:20 설치) · **바퀴 드라이버 overlay v2u**(「VLA 261210 1」 11:40 설치, capture_env_v2t.bash가 v2u를 가리킴 — launch 명령은 그대로).
> - O4-NEAR-01: 누운 물품을 .50 m보다 멀리서 찾으면 .45 m까지 다가가 다시 찾는다(세운 캔 자동 교사에는 영향 없음).
> - v2u: 바퀴 통신이 1번 실패하면 다시 보내고, 두 번째도 실패하면 예전처럼 꺼진다. **실행 뒤 launch 끄기 전에 §5-0 진단 명령을 돌려 나온 줄을 「VLA 261210 1」에 보낸다**(Lv3 조건).
> - **LYING-TEACH-01(Lv3 승인, 공유 auto_teach bf6a5a3d, Pi 설치 전 — 설치되면 이 줄을 바꾼다):** 사용자 12-11 "세움 누움 둘다 가능하도록 한번에". 세운 캔을 못 찾으면 누운 캔을 **집는다**(`--lying pick` 기본). 아래 ★ 표시가 설치 뒤 동작이다. 설치 전 Pi auto_teach는 cf9f68e2(누운 캔은 찾기만, 사람이 세움).
> - 예정(설치 전, 지금 쓰지 않음): FAR-LOOK-01(.90~1.40 m 물품을 멈춰 보기 자세로 확인) — Lv3 승인, 75cd37fe 위 합친 판 회귀 중. 설치되면 이 줄을 바꾼다.
>
> **【12-11 11:06 Pi 판(지난 판)】 search_spin d5056462**(= 38f15d72 + 1의 THIN-NEAR(가까이서 뺀 라이다 점 기록) + 3의 rotate 전 센서 신선도 확인, 1이 설치, 백업 backup_261211110635). 동작은 회전 시작 전에 센서를 기다리는 시간만 늘었다(회전마다 최대 약 .1~.2 s).
> - 그 앞 판 **38f15d72**(= 「VLA 261210 3」 edec92a1 + 「VLA 261210 1」 LIDAR-CLUSTER, Lv3 승인, 사용자 지시, 1이 설치, 백업 backup_261211102552). 회전·후진 검사에서 3점 미만 라이다 덩어리는 장애물로 안 본다. 실행 기록 끝에 `thin_lidar`가 남고, `--bin`이면 사진 폴더에 binref·binreloc·binalign scan이 남는다. 2의 시험 3개와 test_no_undefined가 이 판에서 PASS다.
> - 그 앞 판 6bdd5f61(= 2fa89042 + Lv3 HELD-LIFT-01). '잡았는데 빈손'으로 잘못 판정하던 것을 잡음으로 바꾼다: 들기 전후 깊이 유효 변화가 .25 미만이고 그리퍼가 목표 + .0005 이상에서 멈췄을 때다. 잡음을 빈손으로 바꾸지는 않는다.
>   - 교사 자료에서 승격 회차를 거르려면 report.json lift_check에서 `unchanged_held=true`·`lift_held_old=false`인 회차를 찾는다.
>   - 이전 판: 2fa89042(05dfc64d + R3-FIX-01, near_closer r3 NameError 한 줄), 처음 설치 09:09 05dfc64d·nav_seen 23f76db7·auto_teach cf9f68e2·yolo_check 94e79b7a·lying_grasp 7f14cbd7·lying_pick c6e42fc8(Lv3 설치 승인, 「VLA 261210 1」이 87349677로 설치, 백업 ~/p3_demo_search/backup_261211090855, 2가 Pi SHA 다시 읽어 같음 확인). 아래 86160748 배너는 지난 판 설명이다. 실행 전에 Pi에서 `sha256sum ~/p3_demo_search/search_spin.py | cut -c1-8`로 확인한다. 명령은 그대로이고, 달라지는 것은 다음과 같다.
> - 물품 찾기 확인이 같은 자리 3장이면 바로 끝난다(CONFIRM-EARLY, 5~9 s → 2~3 s 예상). 다시 재기·수거함은 10장 그대로다.
> - 다가가는 중 낮은 장애물(높이 3~40 cm)이 앞 띠에 보이면 멈춘다(LOWOBS, 기본 켬, `--no-lowobs`로 끔). 자동 교사는 `--guard`라 120 s 안에 안 치워지면 search_spin 종료 5 → 자동 교사가 멈춘다. **사각: 범퍼 앞 ~.10 m 안, 왼쪽 앞 ~.20 m 안**(그리퍼 손가락 왼쪽의 깊이 그림자 때문, 사용자가 위험으로 받아들임).
> - 세운 채 찌그러진 물품도 찾는다(세움 높이 하한 .062, `--standing-top-min`. 값은 사용자 결정 대기).
> - 센서 메시지가 끊기면 세운 채 5 s 기다린다(SENSOR-WAIT, `--sensor-wait`).
> - **회차 사이 후진·회전(`--move`·`--turn`)이 시간 초과로 끝나면 종료 10**(예전에는 0이라 계속 갔음). 자동 교사는 "뒤로 가기 종료 코드 10" 또는 "회전 종료 코드 10"을 띄우고 멈춘다. 로봇 둘레를 확인하고 다시 시작한다.
> - `--bin` 운반 회전 방향·정렬점 다시 맞추기(1의 TURN-SIDE·NEAR-CLOSER)는 `--bin`에서만 쓰여 자동 교사 동작과는 상관없다.
>
> **【12-10 밤 Pi 판(지난 판, 12-11 05dfc64d로 바뀜)】 search_spin 86160748·nav_seen 23f76db7·auto_teach cf9f68e2·yolo_check 94e79b7a**(「VLA 261210 2」 Lv3 YOLO-LINK-01 설치 승인·설치): 89bd89ce 그대로 + `--yolo`(기본 꺼짐) — 찾기 확인 단계 후보를 PC YOLO로 정체 확인(3장 중 2장 맞음이면 통과, 응답 없으면 그 후보 안 감). 켜려면 아래 **3-3**과 4의 `--yolo`.
>
> (그 앞 판) search_spin 89bd89ce·nav_seen 23f76db7(「VLA 261210 1」 Lv3 BIN-WALL-FIT-01 승인·설치): 87db2d26 그대로 + `--bin` 정렬점에서 벽에 붙은 수거함을 라이다로 맞추는 방식만 바뀜(방 벽을 뒷벽으로 잡지 않음, 가까이 맞춤 회전 창 ±16°). 라이다가 수거함을 못 보면 예전처럼 13(내려놓고 끝). 명령은 바뀐 것 없음.
>
> (그 앞 판) search_spin 87db2d26·nav_seen fcdedd09(「VLA 261210 1」 Lv3 BIN-RESET-02 승인·설치): 50ebef14(WALL-SPLIT·콜라 빨강 비율·Ctrl+C) 그대로 + `--reset` 원위치가 본 바닥 길이 없으면 지나온 길을 되짚어 출발 자리로 돌아감, 놓은 뒤 돌기 전에 곧장 .15 m 후진(못 하면 그 자리에서 끝), 무작위 자리는 돌아갈 길이 놓은 물품과 떨어진 자리만. `--reset` 없이 돌리면 동작 같음. 명령은 바뀐 것 없음.
>
> **【12-10 밤 늦게 — 담당 「VLA 261210 2」】 지금 Pi search_spin은 50ebef14·nav_seen fcdedd09·pi_exec_cont b3a135a2**(12-10 밤 Lv3 ITEM-COLOR-01 승인·설치: 콜라 후보는 상자 안 빨강 비율 ≥.08일 때만 물품(바닥 전선·어댑터를 누운 캔으로 잡던 것 제거, 빠진 물체는 본 바닥 지도에 장애물로 남음) + WALL-SPLIT-01(벽 앞 콜라가 벽과 한 덩어리로 묶이던 것 나눔) + Ctrl+C 두 번 처리. 그 앞 4dc5b195 = 「VLA 261210 1」 BIN-RESET-01 Lv3 승인·설치: `--bin` 끝 자동 원위치 `--reset`은 기본 꺼짐이라 자동 교사 동작 같음, nav_seen plan goal_free_r 기본 0. 그 앞 search_spin 533f9827 = 「VLA 261210 1」 SPEED-X2 Lv3 승인·설치: 사용자 지시로 팔·주행 속도 2배 — `--speed` 기본 2.0, 바퀴 기본값·상한 ×2, 팔 이동 시간 ÷2, 멈춤·안정 대기는 그대로, Pi twist 상한 .16/.40. auto_teach bdc13a7a는 파일 그대로 같이 빨라짐. 그 앞 search_spin 79a45a38: 「VLA 261210 1」 SELF-MASK-01 승인·설치: 본 바닥 지도에 깊이를 넣을 때 화면 아래 그리퍼 손가락 덩어리와 가장자리 12 px를 버림 → 차체 앞 가짜 장애물 제거. 그 앞 e046d382 = SEEN-START-01: 본 바닥 지도에서 차체가 지나간 칸의 옛 장애물 표시 지움·출발 반경 .20 면제, --bin 운반 경로만 바뀜). 그 앞 f3536c0f = BIN-NEAR-LOOK-01(--bin 정렬점), 아래 CUTLOOK 포함. 9ffda98c = Lv3 AUTO-TEACH-CUTLOOK-01 승인·설치판(이전 c9e04ce3 보관): 물품 찾기 중 화면 **위** 가장자리에만 잘린 물품 크기 덩어리가 보이면 바퀴를 세우고 카메라를 보기 자세(j4 −.20)로 들어 같은 자리 10장 확인 → 확인되면 그대로 집기, 끝나면 정면 복귀(사진 suspectcut). 첫 실물 보고: suspectcut 사진·cut_look 결과·max_gap. 그 앞 판: c9e04ce3(「VLA 261210 1」 BIN-NEAR-FIT-01, --bin 운반만)·aec3f922(아래 SNAPHOME). 처음 고친 판: search_spin **aec3f922**(Lv3 AUTO-TEACH-SNAPHOME-01, 이전 66da2854는 Pi에 `search_spin.py.66da2854`로 보관). 20261210T191729 실행에서 회차 1·2 모두 코크를 못 찾았다. 원인: 집기 뒤 "시작 자세 복귀"가 처진 실제값을 목표로 써서 실행마다 처짐이 쌓였다(j2 −.249 → −.183). 그래서 카메라가 7.6° 더 아래를 봤고, .75 m 코크의 윗부분이 화면 밖으로 잘려 "화면 가장자리에 걸림"으로 빠졌다. 고친 것: 물품 찾기 직전에 정면·B 근처면 설계 자세로 다시 맞추고, 복귀 목표를 설계 자세로 고정. "지형 배우기 1~5회차"는 원래대로 처음 5번의 집기 교사 동안 라이다 칸을 배우는 것이다(제자리 5바퀴가 아님). 화면의 "1바퀴째"는 물품 찾기 회전이다. 나머지 파일·명령은 아래와 같다.
>
> **【12-10 밤 새 판 — Lv3 AUTO-TEACH-02 승인(Q1 설치·Q2 360 집기·자동 교사 실물·Q3 접기/종료 반대에 동의). 설치 전에는 아래 새 단계(3-2·360·지형·옮김)를 쓰지 않는다】** search_spin은 b747b979에 접근 장면 센서 간격 기록을 더한 6f93b2dc(Lv3 Q2 보완 승인)에 다시 VLA 교사 단계 기록을 더한 **66da2854**(12-10 밤 Lv3 TEACH-V2-01 승인, 설치 대상 — 6f93b2dc는 따로 설치 안 함) · auto_teach **bdc13a7a** + search_spin(이전 승인) **b747b979** + nav_seen **0587b29c** + bin_tags **5ad27081** + C2 orbit_auto_roi 1d2875a6·camera_scale 230a8bdd + make_demo_launch_360 8a132d4f, PC auto_teach_pull **fcd331db**. 요청서 `AUTO_TEACH2_REQUEST_20261210.md`. 설치는 Pi를 켠 뒤 Claude가 `install_grip_table_to_pi.sh` c30d248d로 한다.
> 새 판에서 달라지는 것: 회차마다 접근 장면(TEACH-V2: **물품 찾기 회전부터**~들기, 2 Hz, 단계 search·approach·precise 표와 라이다 72칸·교사 값 포함 — auto_teach.py 안 설명 '찾은 뒤~'는 옛 뜻)을 RAM에 모아 **PC가 가져가고 Pi에서 지울 때까지 로봇이 기다림**(PC 3-2 필요) · 처음 5회차에 가까운 지형을 배우고 그 뒤 **새로 생긴 근접 물체만** 정지 · 막히면 후진·회전 확인 뒤 안 되면 종료 5와 상세 기록 · 운반 막힘은 본 바닥 안 우회 · 팀 규격 640×360 launch(`start_pick_demo_360.sh`)도 씀.
>
> **[이전 상태]** `auto_teach.py` **f2ca7ff5** + search_spin **37872659**(12-10 저녁: 사용자 결정 반영 — 자동 교사 근접 물체 대기 2분, 평소 운반 막힘 무한 대기). 이전 승인본 auto_teach 3e031dd3·search_spin 45f2dcd5(Lv3 AUTO-TEACH-01·CPU-GUARD-01). **Lv3 WAIT-POLICY-01 승인(12-10, 명령서 fd5cdd63 기준 — 이 줄만 고침).** nav_seen **121b6474**·make_demo_launch **89822576**은 승인됨. Pi 설치는 Pi를 켠 뒤 Claude가 한다(설치 끝 알림 뒤 사용).
> 사용자가 원할 때 직접 돌린다(사용자 12-10 "스스로 집기 교사는 만들어두고 검토 받았다가 내가 나중에 알아서 쓸게").

## 하는 일
1. 세운 콜라를 찾는다(한 자리에서 한 바퀴만, **찾기 중 전진 없음**: 라이다가 못 보는 낮은 캔을 밟지 않게).
   - ★(LYING-TEACH-01) 세운 콜라를 못 찾으면(3) 누운 콜라를 찾아 **집는다**(`--orientation lying --shape measured`, 끝 쪽 자리로 옮겨 다시 재고 창 안에서만 내림). 다음 회차는 앞 회차에서 캔을 찾은 자세(세움/누움)부터 찾는다.
2. 다가가 .42 m에서 다시 재고(같은 자리 3장), 집고, 들어서 사진을 찍고, **그 자리에 내려놓고** 정면 자세로 돌아온다.
3. 뒤로 무작위 **.25~.50 m**(캔이 차체 중심 앞 약 .46~.71 m가 됨 — 찾기 거리 .35~.90 안), 제자리 회전 무작위 **±30~180°**.
4. 1로 돌아가 정한 회차만큼 반복한다.
- 모든 바퀴 동작에 **근접 물체 정지(--guard)**가 켜져 있다: 바퀴가 도는 중 라이다 .45 m 안에 처음 보는 것이 2 scan 잇달아 보이면 멈추고, 1초 동안 비면 계속, **2분(사용자 12-10)** 안에 안 비키면 정지(종료 4). 근접 물체 정지는 자동 교사에서만 켠다(평소 search_spin에는 없음).
- 뒤로 갈 때는 뒤 띠가 막혔는지 먼저 본다(막히면 종료 5 → 멈춤).

## 멈추는 경우
| 상황 | 동작 |
|---|---|
| 잡기 실패 연속 2번(빈손 9·측정 실패 14·못 찾음 3) | 멈춤(사용자 12-10) |
| 근접 물체가 2분 안에 안 비킴 | search_spin 종료 4 → 자동 교사 멈춤. 바퀴 정지, **launch는 켜진 채, 팔은 정면 자세로 토크 유지**(Pi 전원 끄기는 사용자 답 대기 — 아래 '정할 것') |
| search_spin이 4(센서·전류·막힘), 2(시작 거부), 7, 130(Ctrl+C) 등으로 끝남 | 바로 멈춤 |
| 뒤로 가기가 막힘(5) | 멈춤 |
| 회차 사이 후진·회전이 시간 초과(10) | 멈춤 — "뒤로 가기 종료 코드 10" / "회전 종료 코드 10". 둘레 확인 뒤 다시 시작 |
| 다가가는 중 낮은 장애물이 120 s 안에 안 치워짐(5, blocklowobs) | 멈춤. 사진 `lowobs_*`·RUNLOG `lowobs` 줄 확인 |
| (새 판) 앞으로 못 감 — 후진·회전해도 나아갈 방향 없음, 제자리 회전 막힘 | search_spin 종료 5 → 멈춤. `reports/pick_<run>.json`의 `blocked`와 `console_<run>.log`에 방향(8방위·각도)·감지(라이다 /scan, 어떤 계산·값)·D435 사진 `blockfwd_*`/`blockrot_*` 경로·라이다 그림 `*_scan.png` |
| (새 판) PC가 회차 자료를 안 가져감 | 로봇 정지 상태로 끝없이 기다림(30 s마다 글). PC 3-2를 켜면 이어 감. 그만두려면 STOP 파일(자료는 Pi RAM에 남음) |
| (새 판) 회차 자료 폴더(/dev/shm) 여유 < 300 MB | 회차 시작 전 멈춤 |
| 회전이 막힘(5) | 반대 방향 1번 → 그것도 막히면 회전 없이 다음 회차 |
| ★ 세운 캔을 못 찾음(3) → 누운 캔 집기(`--lying pick` 기본) | 0 = 잡음(held_lying). 9 빈손·14 팔 없이 건너뜀(재기 실패·끝 쪽 자리 길 없음·창 밖·다시 못 찾음)은 **실패로 셈**(연속 2번 멈춤). 둘 다 못 찾으면 3. 그 밖의 코드는 바로 멈춤(끝 사유에 "누운 캔 집기") |
| (옛 동작 `--lying ask`, 설치 전 Pi 판) 세운 캔을 못 찾았는데 누운 캔이 보임 | 화면에 "세워 놓고 엔터 / q"가 나온다 → 세우고 엔터면 계속. `--lying off`면 누운 캔을 안 봄 |
| Pi 디스크 여유 < 1000 MB | 회차 시작 전 멈춤(PC `pull_photos.sh`로 옮긴 뒤 다시) |
| `touch ~/p3_demo_search/auto_teach/STOP` | 지금 동작을 마치고 멈춤(다시 쓰려면 `rm ~/p3_demo_search/auto_teach/STOP`) |
| Ctrl+C·ssh 끊김 | search_spin도 정지 경로(바퀴 정지, 팔 그 자리) → 팔 아래를 받친다 |

## 준비
- 전원 케이블 연결(사용자). 케이블이 회전에 감기지 않게 사용자가 관리한다.
- 바닥: 로봇 둘레 **.6 m 안에 벽·물건 없음**(뒤 포함). 다른 물품은 1 m 밖.
- 콜라 세움 1개를 로봇 **정면 .45~.70 m**(차체 중심 기준)에 둔다.
- ★ 누운 콜라로 시작해도 된다(정면 .45~.70 m). 누운 캔은 .50 m보다 멀면 .45 m까지 다가가 다시 찾는다. 누운 캔 둘레(특히 캔 축 양 끝 쪽)에 낮은 물건이 없게 한다(끝 쪽 자리로 옮겨 감).
- **launch가 필요하다.** auto_teach는 search_spin을 부르기만 하고, search_spin은 집기 launch가 떠 있어야 바퀴·팔·카메라를 쓴다. 순서는 아래 1~3.

## 1. 펴기 (Pi T1, launch 꺼진 상태, 팔은 접힘)
```bash
df -m / | tail -1
```
- 넷째 칸(남은 MB)이 1000 이상이어야 한다.
```bash
bash ~/p3_capture_runtime_v13l/unfold_only.sh
```
- 배터리 조건 없음: 사용자 12-10 밤 "배터리 조건 아예 없애" → unfold_only.sh e16988d5가 smooth ebd87cfe에 `--no-battery-check`를 넘긴다(전압은 `요약:` 줄에 기록만). stopped·hold가 나면 팔을 받쳐서 보고한다(잠금 파일은 없다, smooth 250a0110부터).

## 2. 집기 launch (Pi T1, 켜 둔다, 640×360 — 사용자 12-11 "realsense의 RGB카메라는 무조건 640*360")
```bash
bash ~/p3_demo_search/start_pick_demo_360.sh
```
- D435 컬러 640×360·깊이 424×240@30. 화면 글 `[카메라] 640x360 fx 454.4 배율 0.750`이 보여야 한다. `640x480`이면 Ctrl+C로 끄고 360 launch로 다시 켠다. `start_pick_demo.sh`(480)는 쓰지 않는다.
- (12-10 밤 기록) 360 자동 교사 실물은 191729·205842·205910 세 번 돌았다(fx 454.4). 360 첫 보고 항목은 아래 그대로 둔다. 보고에 넣을 것(Lv3 Q2): 태그 인식 거리(화면 글 `[태그] … 한 변 … px 깊이 … m`), 접근 장면 저장 중 최대 간격(끝 줄 `저장 중 최대 간격 js … scan …`, `episode.json`의 `max_gap_s`), 들기 확인 `depth_valid`(`pick_<run>.json`의 `lift_check`). search_spin은 시작 때 `[카메라] 640x360 fx … 배율 .750`을 찍는다. `camera_info 거부`가 나오면 시작하지 않는다(종료 2).
- Claude가 설치한 뒤 새로 켠 launch여야 Pi 카메라 중계가 빠진다(make_demo_launch 89822576). "subscriber is inactive"가 뜨면 실행하지 않고 보고한다.

## 3. 감시 (PC T3, 켜 둔다)
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml python3 arm_watch.py
```

## 3-2. (새 판) 회차 자료 받기 (PC T4, 켜 둔다)
```bash
python3 ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/auto_teach_pull.py
```
- Pi `/dev/shm/auto_teach/<세션>/ep_NNN/`에 `READY`가 생기면 `~/waffle-mpx-lyrical/artifacts/auto_teach_data/<세션>/ep_NNN/`로 가져와 sha256을 맞춰 본 뒤 **목록에 적힌 파일만** Pi에서 지운다. 끝나면 Pi의 자동 교사가 다음 회차로 간다.
- 받은 기록: 회차 폴더의 `PULLED.json`, 전체 `pull_log.jsonl`. Ctrl+C로 끝낸다(가져가던 회차는 다음에 다시 받음).

## 3-3. (YOLO, 쓸 때만) PC 인식 노드 (PC T5, 켜 둔다)
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/yolo_item/run_node.sh
```
- `yolo_item_node 준비: best 826d588a τ 0.62 CPU 4스레드, ROS_DOMAIN_ID=23`이 나오면 된다. GPU는 안 쓴다(Ollama·LLM과 같이 켜도 됨).
- **꼭 `ROS_DOMAIN_ID=23`인지 본다.** PC `~/.bashrc`가 `ROS_DOMAIN_ID=26`을 내보냈다. 12-11에 사용자 결정으로 23으로 바꿨지만, 그 전에 열어 둔 터미널은 아직 26일 수 있다(`echo $ROS_DOMAIN_ID`로 확인, 26이면 새 탭을 열거나 `source ~/.bashrc`).
  - 옛 run_node.sh(162833cc)는 그 26을 그대로 써서 Pi와 통하지 않았다(12-11 미션 101241·101341 `[YOLO] 시작 확인: 5 s 안에 응답 없음` 종료 2).
  - 고친 run_node.sh(b14da984, YOLO-DOMAIN-FIX)는 셸 값을 무시하고 23을 쓴다. 이때 `[run_node] 셸 ROS_DOMAIN_ID=26는 쓰지 않음 → 23` 경고가 한 줄 나오는 것이 정상이다.
  - 준비 줄이 23이 아니면 Ctrl+C로 끄고 `ROS_DOMAIN_ID=23 bash …/run_node.sh`로 다시 켠다.
- 요청마다 `[YOLO] … 검출 … ms`가 한 줄씩 나온다. 기록은 `artifacts/yolo_link_v1/node_<시각>.jsonl`. Ctrl+C로 끝.
- 이 노드는 결과 글만 보낸다(바퀴·팔 명령 없음). 꺼진 채 `--yolo`로 시작하면 Pi 쪽이 `PC yolo_item_node 응답 없음 … 시작 안 함`(종료 2, 바퀴·팔 0)으로 멈춘다.

## 4. 실행 (Pi T2, launch가 떠 있고 팔이 정면 자세일 때)
```bash
source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && ROS_LOG_DIR=/dev/shm/ros_log python3 auto_teach.py --episodes 10 --item coke250; echo "종료 코드 $?"
```
- **YOLO로 정체 확인하며 돌리기(새 판):** 위 명령 끝 `--item coke250` 뒤에 ` --yolo`를 붙인다(3-3 노드를 먼저 켠다).
  - 화면에 `[YOLO] 시작 확인: 응답 맞음`이 나오고, 찾을 때마다 `[YOLO] 3장 → 통과/뺌: …`이 나온다.
  - 빠진 후보는 그 자리를 건너뛰고 계속 돈다. 사진 `cokeyolo_*.jpg`(보낸 그 장 3장)와 `.json`이 회차 photos/에 남는다.
  - 집기 직전 다시 재기·운반·수거함에는 쓰지 않는다(가까운 장면은 YOLO가 약함).
- `--episodes`는 꼭 적는다(정한 횟수가 없으면 시작 안 함).
- (새 판) 바꿀 수 있는 것 더: `--frames-hz 2`(접근 장면 Hz, 0이면 안 남김, 최대 5), `--guard-learn-episodes 5`(지형 배우는 회차 수, 세션마다 새로 배움), `--no-transfer`(PC 옮기기를 기다리지 않음 — 자료가 RAM에 쌓이고 재부팅 때 사라짐).
- 바꿀 수 있는 것: `--back-min .25 --back-max .50`(m), `--turn-min 30 --turn-max 180`(도), `--guard-wait 120`(s), `--max-consec-fail 2`, `--seed 숫자`(같은 무작위 값 다시).
- 끝나면 `[자동 교사] 끝: <이유>. 잡음 N·실패 M. 기록 <폴더>`가 나오고, 정한 회차를 다 하면 종료 0, 그 밖은 1.

## 5. 끝내기 — 팔을 받치고 끈다 (Lv3 Q3: 자동 접기·Pi 자동 종료 없음)
자동 교사가 끝나면(정한 회차·STOP·멈춤 조건) 팔은 **정면 자세로 힘을 유지**한 채 launch가 켜져 있다. 끌 때는 사람이 한다.

**5-0. launch 끄기 전 — 바퀴 드라이버 v2u 진단(Pi T2, 「VLA 261210 1」 Lv3 조건 2).** 나온 줄을 그대로 「VLA 261210 1」에 보낸다(아무것도 안 나오면 "없음").
```bash
grep -h "WHEEL-WRITE-DIAG" $(ls -t /dev/shm/ros_log/ros2_control_node_*.log ~/.ros/log/ros2_control_node_*.log 2>/dev/null | head -1) | tail -20
```

1. **팔뚝과 손목 아래를 먼저 받친다**(아래 2~4 동안 계속 받친다).
2. Pi T1에서 Ctrl+C로 launch를 끈다(정상 종료).
3. `sudo poweroff`를 한 뒤 초록 LED가 멈출 때까지 기다린다.
4. 받친 채 로봇 전원을 끄고, 팔을 천천히 쉬는 자리로 내려놓는다. Pi 카메라 브래킷에 닿지 않게 본다.
- 팔을 편 채로 받치지 않고 launch나 Pi를 끄지 않는다(12-07 드라이버가 꺼진 뒤 팔 낙하, 0-EP).
- 접기(fold_stop)는 Lv3 FOLD-UNBAN-01로 쓸 수 있다(「VLA 261210 2」 명령서·smooth f58891af 이후 판, 지금 Pi ebd87cfe, 눈 감시·Ctrl+C·arm_watch). fold_stop 뒤에도 위 1~4처럼 받치고 끈다. 자동 Pi 종료는 없다.

## 기록
- (새 판) 회차 자료는 PC `~/waffle-mpx-lyrical/artifacts/auto_teach_data/<세션>/ep_NNN/`: `approach/`(찾은 뒤~들기 판정 2 Hz 컬러·깊이·`frames.jsonl`·`episode.json`), `photos/`(그 회차 기록 사진), `reports/`(pick_<run>.json·console_<run>.log), `row.json`. 세션 폴더 `guard_map.json`(배운 지형 칸)은 Pi `~/p3_demo_search/auto_teach/<세션>/`.
- ★ 누운 캔 회차의 접근 장면은 `ep_NNN/approach_lying/`(episode.json orientation=lying). VLA prereg 자료 읽기(vla_v1_team)는 `approach/`만 본다 — 누운 캔 장면을 학습에 넣을지는 VLA 담당이 따로 정한다. 회차 결과는 episodes.jsonl `tried`([[자세, 코드], …])·`orientation`·`outcome`(held·held_lying·empty_lying·skip_lying·not_found…), summary.json `held_lying`.
- `~/p3_demo_search/auto_teach/<시각>/episodes.jsonl`: 회차마다 무작위 값(back_m·turn_deg), 각 동작의 종료 코드, search_spin 실행 기록 경로(`reports/pick_<run>.json`).
- `session.json`(seed·인자), `auto_teach.log`(이 도구 화면 글), `summary.json`(끝난 이유·횟수).
- 회차마다 사진(start·suspect·found·coke remeasure·grasp·pick·place·after·end, 근접 물체면 guard)과 화면 글(`reports/console_<run>.log`)은 search_spin이 남긴다.
- PC로 가져오기(PC):
```bash
mkdir -p ~/waffle-mpx-lyrical/artifacts/auto_teach && rsync -a pa23@pa23.local:p3_demo_search/auto_teach/ ~/waffle-mpx-lyrical/artifacts/auto_teach/sessions/
```
```bash
rsync -a pa23@pa23.local:p3_demo_search/reports/ ~/waffle-mpx-lyrical/artifacts/auto_teach/reports/
```
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/pull_photos.sh
```

## 한계(알고 쓰기)
- ★ **`--lying pick`이 기본이다.** 누운 집기는 **사실상 coke250만** 된다(누운 포켓볼·초코 넓은 면은 창이 한 점이라 14). **누운 캔 반복 실물은 이번이 처음이다**(그전 Lv3 범위 1회 103100 종료 0). (설치 전 Pi 판 cf9f68e2는 누운 캔 집기가 없다 — 사람이 세움.)
- ★ 누운 흐름은 본 바닥 지도·낮은 장애물 감시(LOWOBS)를 자동으로 켠다. 자동 교사는 `--guard`라 낮은 장애물이 120 s 안에 안 치워지면 종료 5 → 멈춘다.
- 잡음 판정은 참고용이다(그리퍼 A표·들기 뒤 깊이). 실제로 들렸는지는 pick·place 사진으로 확인한다.
- 이 도구가 남기는 것은 search_spin 사진·실행 기록이다. **rosbag 녹화(VLA 학습용 연속 자료)는 따로다**: `dataset_rec_v1/README.md`, 실물 녹화는 Lv3 별도 요청 전.
- 근접 물체 정지는 처음부터 .45 m 안에 서 있던 사람은 '원래 있던 것'으로 본다. 라이다 높이보다 낮은 것은 못 본다.
- 실행 중 배터리 전압은 못 본다(전원 케이블 사용).

## ★ 첫 실물 뒤 보고(Lv3 LYING-TEACH-01 Q2) — 「VLA 261210 2」에 보내기
- 회차별 `tried`·`outcome`(episodes.jsonl), 14 사유 분포(console 로그 `[누운 물품] … → 팔 안 움직이고 끝`).
- 누운 캔 회차: RUNLOG `lying_near`(d_found·shift)·`lying_straight`·여유 mm·들기 전류, `fresh_wait` 줄(있으면). 보기 쉽게: `python3 ~/waffle-mpx-lyrical/lessons/13-react/o4_first_run_report.py <pick_<run>.json>`.
- 끝나면 §5-0 v2u 진단 줄도 함께(→ 「VLA 261210 1」).

## 정할 것(사용자)
- (12-10 밤) 사용자 "팔을 접고 Pi 종료까지 해" → Claude 반대(그때는 접기 금지·fold_stop Pi에 없음·실물 0·끄면 편 팔 낙하 0-EP). 그 뒤 Lv3 FOLD-UNBAN-01로 접기 금지는 해제됐다(smooth f58891af는 「VLA 261210 2」가 AUTO-TEACH-02 설치 뒤 설치). 자동 Pi 종료는 여전히 없다(fold_stop 뒤 j3·j4가 남아 끄면 낙하, Lv3 ③). **Lv3 Q3 동의:** 끝나면 정면 자세 토크 유지, 끌 때는 위 5번(받치고 정상 종료 → 전원 OFF). 자동화는 fold_stop 실물 감시 시험 뒤 별도 요청.
- 근접 물체가 2분 넘게 안 비킬 때 "Pi 종료"를 Pi 전원 끄기(`sudo poweroff`)로 할지. 지금은 바퀴만 멈추고 launch·팔 토크를 그대로 둔다.
  - Claude 의견: 팔이 편 채로 Pi를 끄면 launch가 끝나 감시가 없어진다. 12-07에는 드라이버가 꺼진 뒤 팔이 떨어졌다(0-EP). 끄려면 사람이 팔을 받치는 절차가 필요하다(명령서 §6).
