# 미션 v2 — bag 녹화 선택(MISSION-BAG-01) (2026-12-12 저녁, Lv3 조건부 승인·설치)

bag 녹화를 함께 하려면 끝에 `bag`를 붙입니다(안 붙이면 예전과 똑같음):
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh bag
```
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh voice bag
```
- 탭 5 'bag 녹화'가 더 열립니다. launch가 보이면 PC `~/bags/mission_<시각>/`에 녹화를 시작하고, 4번 탭에서 q로 끝내면 저절로 멈춥니다. 먼저 멈추려면 5번 탭에서 Ctrl+C를 누릅니다.
- 녹화하는 것:
  - 손목 컬러(압축)·camera_info, 관절·odom·TF·scan
  - `/robot_task`·팔·그리퍼 명령, YOLO 요청·결과
  - `/mission/event`: 지시 원문, LLM 출력, 미션 명령·종료 코드
- 깊이 영상까지 넣으려면 앞에 `P3_BAG_DEPTH=1 `을 붙입니다. 기본은 뺍니다(Pi 압축 부하).
- 끝나면 같은 폴더에 다음이 모입니다:
  - `bag_info.txt`, `README_bag.txt`(재생 명령)
  - `pi_health.json`: 녹화 앞뒤 Pi CPU·overrun
  - `records/`: talk·mission jsonl, Pi pick·console 보고서
  - 5번 탭에는 주요 토픽 개수를 보여 줍니다. 0개면 ⚠ 표시가 뜹니다.
- **bag 영상은 15 fps**(사용자 12-12 "15fps로 해도 돼, 더 낮게 해도 돼"). 카메라 launch는 30 그대로라 미션 입력은 같습니다. PC `mission_bag_throttle.py`가 골라 `/mission_bag/color/image_raw/compressed`로 다시 낸 것을 녹화합니다. 다른 값은 앞에 `P3_BAG_FPS=10 ` 같이 붙입니다(0.5~30, 30이면 원래 토픽 그대로).
- 첫 bag 회차는 지금 미션 감시 조건 그대로 합니다. 보고: 토픽별 개수(압축 컬러 실재), bag 크기·시간, pi_health, bag 없는 회차 대비 max_gap_s·fresh_wait·종료 코드.
- PC 파일: mission_all **8d190a5e**(앞 0e3d8520 ← 940402f7, 되돌림 `artifacts/mission_bag_v1/installed_backup_mission_all_940402f7.sh`) · mission_event_pub 5c03ba5a · mission_bag_health dd6b82b4 · mission_bag_throttle 1411e748 · test_mission_bag.sh a68c14ce(모의 도메인 78 PASS).
- `artifacts/bin_tags_v1/cand5/mission/mission_all.sh`도 같은 판으로 맞췄습니다(어느 경로로 실행해도 같음).

# 미션 v2 — 한 번에 실행(MISSION-ALL-01)·말 모드(VOICE-MODE-01) (2026-12-11 밤, Lv3 조건부 승인)

**지금은 PC 명령 한 줄이면 됩니다**(아래 "순서" 1~4번을 탭 4개로 대신 엽니다. Pi 판은 아래 절 그대로):

키보드 모드:
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh
```
말 모드(STT, 키보드도 됨):
```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/mission_all.sh voice
```
- 창 하나에 탭이 4개 열립니다.
  - 1 Pi: 펴기를 물은 뒤, 펴기가 **정상 종료일 때만** 360 launch를 켭니다. launch가 이미 켜져 있으면 건너뜁니다.
  - 2 팔 감시, 3 YOLO, 4 대화: launch가 보이면 저절로 시작합니다.
- **첫 실물(이 실행 파일로 처음)은 사람이 팔을 지켜봅니다**(Lv3 (c)).
- 말 모드:
  - "로봇"이라고 부른 뒤 말합니다. 알아들은 글은 '들은 말: …'로 먼저 보입니다. 잘 안 들렸으면 한 번 되묻습니다.
  - **정지어("멈춰")로는 로봇이 멈추지 않습니다. 멈출 때는 Ctrl+C**(음성 정지는 따로 검토 예정).
  - 로봇이 **"그리퍼가 비었나요?"라고 물었을 때는 말로도 답할 수 있습니다**(사용자 12-11 밤). 묻지 않았는데 말로 "그리퍼 비었어"라고 하면 풀지 않습니다 — 그때는 키보드로 입력.
  - 한계: 잘못 들으면 든 채 이동 금지가 풀릴 수 있음(사용자 결정). 자신 없는 말은 한 번 되묻고, 들은 원문은 talk.jsonl에 남습니다.
- 끝낼 때: 팔을 받친 뒤 4번 탭에서 q → 1번 탭 Ctrl+C. 창을 그냥 닫으면 launch도 꺼집니다(팔 토크 꺼짐).
- PC 파일: llm_mission **e32e717a**(6c9a99aa + 물었을 때 말 답, 되돌림 artifacts/voice_mode_v2/llm_mission_6c9a99aa_backup.py)·옛 기록 6c9a99aa(02534695 + --voice)·voice_input a8789478·mission_all 940402f7. 되돌림: `cp -p ~/waffle-mpx-lyrical/artifacts/voice_mode_v1/backup_shared/llm_mission.py ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2/`

## 지금 판(12-12 00:35 설치, MISSION-FIX2-01+NEAR-SEE-01, Lv3 조건부 승인) — 명령은 위 한 줄 그대로
- Pi 임시 폴더 `~/p3_firstview_test_362b9b57`:
  - search_spin **98d913fa**, roam_mem **33da99bd**, lying_pick **27270b8f**.
  - 백업 `backup_fix2_261212003538`. 되돌림: `cp -p ~/p3_firstview_test_362b9b57/backup_fix2_261212003538/*.py ~/p3_firstview_test_362b9b57/`
- PC `mission_run_v2/`:
  - mission_run **a1695546**(승인표 12개 갱신, Pi 일치 확인), llm_mission **131c3dc4**.
  - 되돌림 `artifacts/bin_tags_v1/backup_shared_mission_fix2/`.
- 들어간 것:
  - 수거함 태그 앞면 쪽 자리, 회전 막힘이면 기다림.
  - 누운 물품: 짝수 바퀴 낮은 보기, 다시 잡기 자리 보기, 치수표 확인.
  - 끝 그리퍼 기록, 처음 보기 +.40, 전진 부호.
  - **NEAR-SEE-01**(사용자 "J1으로 차체 바로 근처에 대상이 남아있음을 확인하면 볼수 있으며 depth가 나오는 거리의 위치로 이동하여 재시도"):
    - 누운 물품을 끝 쪽에서 못 재면 낮은 보기 → J1 보기(j1 0·+15·−15)로 남아 있나 확인합니다.
    - 너무 가까우면(.39 m 아래) 본 빈 칸으로 .42 m까지 물러서 다시 잽니다. 회전은 없습니다.
    - **.42 / .39는 Claude 제안값**입니다.
- **첫 실물 NEAR-SEE 1회는 사람이 팔을 지켜봅니다**(Lv3). 끝 쪽 자리가 가까우면 J1 보기 자세가 Pi 브래킷 쪽 FCL 계산 밖일 수 있습니다.
- 첫 실물 보고(Lv3):
  - 낮은 보기 사진(`lyingnear`), RUNLOG `near_see`의 width_max·found·link1_d·back.
  - J1 보기의 link1_d·base(차체 위치).
  - 넣기 결과·종료 코드.

---

# 미션 v2 — MISSION-FIX-ALL-01 세 물품 미션 (2026-12-11 21:40 설치, Lv3 승인)

**현재 판(이 절이 우선, 아래 '처음 보기 이동 1회' 절은 앞 판 기록):** Pi 임시 폴더 `~/p3_firstview_test_362b9b57` — search_spin **37c65740**·roam_mem **02b82460**·lying_pick **44f381d7**(백업 backup_fixall_261211214001), 나머지 9파일 그대로, 12개 모두 미션 승인표와 일치. 운영 `~/p3_demo_search`(48d45f2a)·공유 pi/는 그대로.
PC: `lessons/13-react/mission_run_v2/` mission_run **84302949**·llm_mission 02534695(승인값 = 위 설치본).

이번 판에 들어간 것: 처음 보기 무조건·우회(NEAR-ALT·SIDE-STEP)·처음 보기 자리 태그 조사(두 개 보면 셋째 추론 — 힌트만, 넣기는 그 자리 태그 확인)·태그 쪽 가기·막은 쓰레기 옆에 치우기·누운 물품 경유 두 직선/물러서 다시 재기·잡기 실패 뒤 다시 잡기 최대 2번(빈손이면 낮은 자세에서 그리퍼 엶)·기억 파일 = 대화+launch·화면 로그 한국어 문장.

순서(각 줄을 그 터미널에서 따로):
1. Pi: 팔 펴기 `bash ~/p3_capture_runtime_v13l/unfold_only.sh` → 정상 끝나면 `bash ~/p3_demo_search/start_pick_demo_360.sh`(켜 둠)
2. PC: 팔 감시(아래 2절 명령 그대로)
3. PC: YOLO `ROS_DOMAIN_ID=23 bash ~/waffle-mpx-lyrical/lessons/13-react/yolo_item/run_node.sh`
4. PC: `cd ~/waffle-mpx-lyrical/lessons/13-react/mission_run_v2 && python3 llm_mission.py`
   - 출발 ▶에 있으면 y. 그다음 세 물품을 말함(예: "콜라 세워져 있고, 초코에몽 누워 있고, 포켓볼 라벨 있는 거 누워 있어 다 치워"). 모르는 건 로봇이 되물음.
   - 처음 보기 자리로 먼저 가서 태그를 조사한 뒤 미션 시작.
   - 이상하면 Ctrl+C. 끝나면 q.

**감시(Lv3):**
- **막은 쓰레기 치우기(set_aside)의 첫 든 채 회전은 사람이 눈으로 감시한다** — 회전 원 .29 m가 든 물품·팔 끝까지 덮는지 실측하지 않았다. 닿을 것 같으면 Ctrl+C.
- 다시 잡기 전에는 팔이 잡은 낮은 자세로 내려가 그리퍼를 연다(정상 동작).
- Claude 제안값(측정 근거 없음, 실물 보고 고침): 근접 높이 상한 .03, 태그 조사 25°·2 s, 수거함 앞 .90/.70/1.10, 치우기 90°·.05, 칸 간격, 경유 +.03/.08, 물러서기 .06.

첫 실물 보고(Lv3): 종료 코드, tag_survey(본 태그·inferred), bin_tag_go, set_aside(rot_seen_free), lying_straight via, lying_back(물러선 거리·그 뒤 물품 점 수), regrasp_open·grasp_retry, mem_file.
되돌림: Pi `cp -p ~/p3_firstview_test_362b9b57/backup_fixall_261211214001/*.py ~/p3_firstview_test_362b9b57/` + mission_run 승인표 되돌림.

---

# 미션 v2 — 처음 보기 우회 임시 실행 명령 (2026-12-11)

**현재: 임시 업로드·최종 재검토 완료. 기존 launch·감시 준비 후 사용자 감시하에 처음 보기 이동 1회만 실행 가능.**
실제 승인 turn `01a2648f-4d06-7ed1-b9d3-c0d268897088`. 물품 집기·운반 미션/반복 시험/운영본 교체는 승인 범위 밖이다.
최신 승인·조건은 `ref/ToClaude.md`, 원문 검토는 `artifacts/firstview_detour_v1/CODEX_RECHECK3_RESPONSE.md`에서 확인한다.

## 이번에 쓰는 파일

- Pi 임시 실행기: `~/p3_firstview_test_362b9b57/search_spin.py` (**362b9b57**).
- Pi 원래 실행기: `~/p3_demo_search/search_spin.py` (**48d45f2a 유지**). 원래 launch·드라이버·팔·영점은 그대로다.
- PC 임시 코드: `artifacts/firstview_detour_v1/runtime/lessons/13-react/mission_run_v2/`.
- PC 실행 래퍼: `artifacts/firstview_detour_v1/run_reviewed_test.sh`. 승인 manifest와 파일 SHA가 안 맞으면 시작하지 않는다.
- 원래 `lessons/13-react/mission_run_v2/llm_mission.py`를 직접 시작하면 이번 임시 수정본을 쓰는 것이 아니다.

이번 경로는 **카메라로 본 바닥 격자 안 A* 우회**다. Nav2를 추가한 판은 아니다. 쓰레기 후보(.20m 이하·폭 .22m 이하)는 탐색 힌트이며, 이동 중에는 장애물로 유지한다.

## 배치와 기대 동작

- 출발은 설치도 `ref/project3_closed_layout.png`의 ▶ 자리·+X 방향이다. 미션/대화 시작 질문에 실제로 그곳에 있을 때만 y라고 답한다.
- 출발 기준을 못 읽거나 현재 위치가 출발과 다르면 기억/goto/처음 보기 상대 이동을 제한한다. launch 원점이 ▶라고 가정하지 않는다. 시작 때 확인한 launch ID가 바뀌면 거부한다. 실제 ▶ 위치에서 대화를 새로 시작해 다시 확인한다.
- 수거함 아래→위: E1 캔 태그30, E2 페트 태그31, E3 종이팩 태그32. 열린 면과 태그 면을 경기장 안쪽에서 볼 수 있어야 한다.
- 바닥 T1/T2/T3는 물품 종류가 고정된 수거함이 아니다. 실제 놓은 물품과 자세를 LLM에게 말한다. 권장/기존 사용자 배치는 T1 페트·T2 초코·T3 콜라였다.
- 처음 보기 길이 막히면 본 바닥 안에서 목표→반경 .30m 후보28곳→좌우45° 둘러보기 후 재계획 순서다. 미관측 칸을 빈칸으로 만들지 않는다. 실제로 길을 확인하지 못하면 계속 기다릴 수 있다.
- 17:54 모의 장면의 ‘목표 옆14cm로49cm 길’은 옛 미관측 원 승격 가정의 결과다. **새 판의 성공 보장이 아니다.**

## 터미널과 실행 순서 — 처음 보기 이동 1회

명령은 각 줄을 해당 터미널에서 따로 실행한다. 다른 search_spin/미션/자동 교사와 동시에 실행하지 않는다. 이미 켜진 launch/YOLO/arm_watch는 중복으로 띄우지 않는다.

### 1. Pi 터미널: 기존 launch 준비

팔이 접혀 안정적으로 기대어 있고 launch가 꺼져 있을 때만 기존 펴기 절차를 쓴다. 이미 펴져 있으면 펴기 명령을 반복하지 않는다. 펴기 상세/정지 대응은 `BIN_LOOK_RUN_COMMANDS_20261210.md` 1절을 따른다.

```bash
bash ~/p3_capture_runtime_v13l/unfold_only.sh
```

펴기가 정상 종료하고 시작 자세가 준비됐으면 원래 640×360 launch를 켜 둔다.

```bash
bash ~/p3_demo_search/start_pick_demo_360.sh
```

이번 작업에서 launch를 새로 설치하거나 생성하지 않았다. 새 임시 search_spin은 이 launch의 기존 Pi 위임 실행기를 사용한다.

### 2. PC 터미널: 팔 감시

```bash
cd ~/waffle-mpx-lyrical/lessons/13-react && source ../../tools/lyrical_env.bash && ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml python3 arm_watch.py
```

arm_watch는 시작 자세와 비교하므로 명령에 따른 보기/집기 자세 변화에도 경보할 수 있다. 통신 끊김·과전류 또는 의도하지 않은 움직임과 구분해서 확인한다. 전압 토픽이 없으면 저전압을 감시했다고 간주하지 않는다.

### 3. PC 터미널: YOLO

```bash
ROS_DOMAIN_ID=23 bash ~/waffle-mpx-lyrical/lessons/13-react/yolo_item/run_node.sh
```

준비 문구와 도메인23을 확인하고 켜 둔다. YOLO가 없으면 물품 미션은 시작 거부한다.

### 4. Claude가 보는 PC 터미널: 이번 임시 LLM 실행본

```bash
cd ~/waffle-mpx-lyrical && bash artifacts/firstview_detour_v1/run_reviewed_test.sh
```

- `임시 실행본은 아직 검토 중`이면 실행하지 말고 승인 안내를 기다린다. manifest를 직접 바꾸지 않는다.
- 처음 ‘로봇이 출발 ▶에 있나요?’에 실제 상태대로 답한다. 처음 보는 이동을 시험하려면 ▶에서 시작한다.
- 입력은 **`처음 보기 자리로 가`** 한 요청만 한다. 물품/집기/운반/다른 이동 요청을 입력하지 않는다.
- 동작 중 이상하면 Ctrl+C. 정상 완료·막힘·오류·시간초과·중단 중 어떤 결과든 행동이 끝나면 **q**로 종료한다.
- 실패해도 이번 1회는 종료다. 자동 재시도하거나 계속 이동을 지시하지 않는다. 결과를 본 뒤 별도로 판단한다. 래퍼가 명령 종류나 횟수를 강제하지 않으므로 사용자가 이 한정 범위를 지킨다.

## 결과를 볼 위치

PC(runtime artifacts는 기존 artifacts를 가리킴):

- `~/waffle-mpx-lyrical/artifacts/llm_mission/<시각>/talk.jsonl`
- `~/waffle-mpx-lyrical/artifacts/mission_run_v2/<시각>/mission.jsonl`

Pi(기존 경로 유지):

- `~/p3_demo_search/reports/console_<run>.log`, `pick_<run>.json`
- `~/p3_demo_search/photos/CURRENT`가 가리키는 촬영 폴더

Claude가 볼 항목: start_odom·first_view_disabled, lowobs_trash, lowobs_detour(tries/looked/start_rot_cells=0/goal_off_m/plan_spent_s/budget_exhausted), move_look_timeout, move_detour·move_detour_blocked, 종료 코드, 실제 이동·방향, 센서·팔·SLIP 기록과 정상/대체자리 도착 여부. 길 없음/예산 소진/새 낮은 장애물 정지는 성공으로 적지 않는다.

PC로 사진 가져오는 기존 도구는 그대로다. 이 도구는 확인 후 Pi 원본을 지우므로 실행 뒤에는 PC 보존 경로를 본다.

```bash
bash ~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/pull_photos.sh
```

주요 종료: 0 동작 완료(물품 summary는 별도 확인), 3 찾지 못해 skip, 5 안전 거부, 10 회전/이동 미달·시간초과, 15 SLIP 의심 정지, 130 중단, 255 연결 상태 불명. 든 채일 수 있는 종료면 원래 팔 지지/복구 절차를 따른다. 팔을 편 채 launch를 무작정 끄지 않는다.

## 되돌림과 이전 명령서

운영 코드를 바꾸지 않았으므로 임시 PC 래퍼를 끝내면 운영본 교체를 되돌릴 작업은 없다. 임시 폴더를 실행 중 지우거나 기존 런치를 재생성하지 않는다. 이전 명령서 전체는 `artifacts/firstview_detour_v1/codex_v2/MISSION_COMMANDS_before_codex_*.md`에 보관했다. 기존 모터/드라이버 변경은 이 작업 범위 밖이다.
