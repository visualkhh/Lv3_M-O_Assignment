# 여러 물품 미션 v2 실물 명령서 (12-11, 「VLA 261210 4」, Lv3 MISSION-RUN-V2·M3 변경·YOLO 기본 켬 승인)

> **판 줄(12-11):**
> - search_spin **05dfc64d**: Lv3 설치 승인, 쌓인 순서 867247af → 28d14f5c → 4cf28a62 → 01aaf143 → 05dfc64d.
> - 미션 태그 표 **bin_tags_mission.json e59704ee**: 사용자 임시 대응표 30 캔·31 페트·32 팩, 실제 대응 아님.
> - 미션 `mission_run.py` · 시험 75 PASS (SHA는 STATUS 맨 위). **YOLO 기본 켬**(사용자 12-11, Lv3 승인), 끄기는 `--no-yolo`.
> - **카메라 640×360 launch만**(사용자 12-11). --bin 360은 Lv3 확인 대기.
>
> **Pi 설치 끝(12-11 09:09~).** 「VLA 261210 1」이 87349677로 search_spin 05dfc64d를 설치했고, Claude가 미션 태그 표(0번)를 설치했다.
> - Claude가 미션의 실행 직전 검사(`pi_state`)를 읽기 전용으로 돌려 확인했다: Pi 9개 파일 SHA 모두 일치, 공유 bin_tags.json 5ad27081은 그대로.
> - 미션은 시작할 때와 물품마다 Pi의 9개 파일 SHA를 직접 대조한다. 하나라도 다르면 바퀴·팔 0으로 멈춘다.
>
> **`--run`은 위 설치가 끝나고 사용자가 "로봇 사용 가능"이라고 한 뒤에만 쓴다(Lv3 Q1).**

## 터미널
- T1 = Pi: 펴기, launch(BIN_LOOK 명령서 1·2번 그대로)
- T3 = PC: arm_watch(BIN_LOOK 3번 그대로)
- T5 = PC: YOLO 인식 노드(3-3번, 켜 둔다)
- T4 = PC: 미션. PC가 ssh로 Pi search_spin을 한 번에 하나씩 부른다. PC는 /cmd_vel·/robot_task를 내지 않는다.

## 배치 (로봇을 켜기 전)
설치도 `ref/project3_closed_layout.png` 기준이다. 세 지도 A·B·C 세계는 `artifacts/realmap_world_v1`, 처음 보기 자리 계산은 `artifacts/firstbin_view_v1`에 있다.

| 대상 | 조건 |
|---|---|
| 수거함 3개 | 설치도 E1·E2·E3 자리(layout x 2.2, y .5·1.0·1.5), 입구(열린 앞면)가 출발 쪽(−X) |
| 태그 | 30 = 캔, 31 = 페트, 32 = 팩 수거함(**임시 표**). 실제와 다르면 물품이 다른 수거함에 들어간다. 분류 오류일 뿐 안전 문제는 아니다 |
| 로봇 | 출발 ▶ (layout .55, .55), 앞(+X)을 보게 사람이 놓는다 |
| 처음 보기 길 | 출발에서 왼쪽 31°로 .583 m(→ layout 1.05, .85). **이 길과 차체 폭 안에 낮은 물품(누운 물품·세운 초코에몽)을 두지 않는다.** 라이다(.132 m)가 못 보고, 마지막 약 .2 m는 출발 구역 밖이다 |
| 물품 | 세운 물품만. 누운 물품은 아직 받지 않는다(O4 첫 실물 보고 뒤 Lv3가 연다) |

## YOLO는 기본으로 켜져 있다 (사용자 12-11)
- search_spin은 물품을 꼭대기 높이로 거르고, 콜라만 빨강 비율(≥ .08)을 하나 더 본다.
- 이 두 가지로는 다른 물품을 못 거른다. 원주 사진으로 재 보니 세운 초코에몽은 82 %, 라벨 없는 포켓볼은 61 %가 콜라 빨강 기준을 넘는다.
- 그래서 미션은 **`--yolo`를 기본으로 켠다.** 찾기 확인 때 PC YOLO가 다른 물품을 뺀다. 목록에 없는 물품이 바닥에 있어도 된다.
- 더 드는 시간: 찾기 확인 한 번에 사진 3장, PC 추론은 장당 약 13~22 ms, 기다림 상한 2 s. 실물 Wi-Fi 왕복은 첫 실행에서 `[YOLO] … (기다림 … ms)`로 본다.
- PC YOLO 노드(3-3번)가 꺼져 있으면 첫 물품에서 종료 2(바퀴·팔 0)로 멈춘다. 처음 보기 이동은 그전에 끝난다.
- 끄려면 `--no-yolo`. 그때는 높이가 겹치는 물품이 바닥에 함께 있으면 '헷갈림'으로 거절한다(바퀴·팔 0). 세운 물품 2개 이상이면 모두 거절이고, 목록 밖 물품은 못 거른다.

## 0. 미션 태그 표 설치 (PC T4, Pi 켠 뒤, search_spin 설치 다음, 1회) — **12-11 Claude가 함(Pi e59704ee). 다시 하지 않는다**
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/install_mission_tags_to_pi.sh
```
- 마지막 줄이 `설치 끝 — 공유 bin_tags.json은 그대로`이고, Pi SHA 앞자리가 `e59704ee`여야 한다. 다르면 멈추고 보고한다.

## 1~3. 펴기 · launch · 감시
`BIN_LOOK_RUN_COMMANDS_20261210.md` 1번(펴기)·2번(집기 launch)·3번(arm_watch)을 그대로 한다.
- **launch는 640×360 하나만 쓴다:** `bash ~/p3_demo_search/start_pick_demo_360.sh`(사용자 12-11 "realsense의 RGB카메라는 무조건 640*360"). 화면 글 `[카메라] 640x360 fx 454.4`를 확인한다. `start_pick_demo.sh`(480)는 쓰지 않는다.
- 360이라 YOLO 학습 해상도(640×360)와 같다. 480→360 변환 한계(EB-480c 장 수 적음)는 없어진다.
- --bin 360 실물은 아직 0회다. 태그 인식 거리(화면 글 `[태그] … 깊이 … m`)를 보고에 넣는다. 480 최대는 2.13 m였고, 360은 화소가 .75배라 약 1.6 m로 추정한다(아직 안 잼). 처음 보기 자리에서 수거함까지 최대 1.34 m다.

## 3-3. YOLO 인식 노드 (PC T5, 켜 둔다 — 자동 교사 명령서 3-3과 같음)
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/yolo_item/run_node.sh
```
- `yolo_item_node 준비: best 826d588a τ 0.62 CPU 4스레드, ROS_DOMAIN_ID=23`이 나오면 된다. GPU는 쓰지 않는다.
- 이 노드는 결과 글만 보낸다. 바퀴·팔 명령은 없다.

## 4. 미션 (PC T4)
4-1. dry(바퀴·팔 0, 명령과 판정만 본다):
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2 && python3 mission_run.py --items pokeball_soda220_label --first-view
```
- 처음 보기 세 명령(`--turn 31`, `--move 0.583`, `--turn -31`)과 물품 명령이 보여야 한다. 물품 명령 끝에는 `--bin-tags bin_tags_mission.json --yolo`가 붙고, 마지막 줄에 `YOLO 켬(기본)`이 보인다.

4-2. 실행:
```bash
cd ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2 && python3 mission_run.py --items pokeball_soda220_label --first-view --run
```
- 시작하면 `[Pi] Pi SHA 일치, 수거함 대응은 임시 표(…실제 대응 아님)`과 `[YOLO] 켬(기본)`이 보여야 한다. 아니면 그대로 멈춘다.
- 여러 물품은 `--items`에 바닥에 있는 순서대로 쉼표로 적는다. 예: `--items coke250,pokeball_soda220_label,chocoemong190_choco`. 세운 물품만 받는다.
- 미션 태그 표가 임시 표라도 confirmed=true라서 여러 물품을 받는다. 다만 수거함 대응은 실제가 아닐 수 있다.
- 물품 사이에서 묻는다. 확인할 것은 ① 팔이 정면(시작) 자세 ② arm_watch 경고 없음 ③ 넣은 물품이 수거함 안. 계속은 Enter, 정지는 q + Enter.
- 다시 시도하지 않는다. 멈추면 그 자리에서 보고한다.

### 종료 코드 (미션 판정)
| 코드 | 미션 | 뜻 |
|---|---|---|
| 0 | done | 넣음 |
| 3, 8 | skip(다음 물품) | 수거함·물품 못 찾음 / IK 범위 밖 — 팔 안 움직임 |
| 14 세움 | skip | 다시 재기·마지막 이동 실패 — 팔 안 내림 |
| **10** | **정지** | **회전·이동 시간 초과(명령 각·거리 못 채움, 원인 모름)** — 처음 보기 이동 중이어도 멈춤(사용자 12-11 "멈춤 유지") |
| 2, 4, 5, 6, 7, 9, 11, 12, 13, 130 | 정지 | 시작 거부(PC YOLO 노드 꺼짐 포함) · 운반 중 정지(든 채일 수 있음, 팔 아래 받치기) · Blocked · 재관측 실패 · 자세 · 빈손 판정 참고 · 내려놓음 · Ctrl+C |
| 255 | 정지(상태 모름) | ssh 끊김 — 로봇을 눈으로 확인 |

## 5. 기록
- 미션 기록: `artifacts/mission_run_v2/<시각>/mission.jsonl`. 물품마다 Pi 보고서 이름이 들어 있고, 처음 보기 이동의 실제 각·거리(actual_deg·actual_m)도 남는다.
- 사진·보고서: BIN_LOOK 명령서 5번 그대로 한다(폴더 이름만 `mission_run_v2_<날짜>`).

## 6. 끄기
BIN_LOOK 명령서 6번 그대로 한다. 팔을 편 채라서 **받치고 끈다**.

## 7. 보고
- 0번 출력 마지막 두 줄
- 4-2의 `[Pi]` 줄, 물품별 종료 코드, 미션 요약 줄
- 눈으로 본 것: 처음 보기 이동 중 닿은 곳·멈칫, 집기·운반·넣기 장면
- Claude가 읽는 것: mission.jsonl, Pi `pick_<run>.json`·`console_<run>.log`, 사진
