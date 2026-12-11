# ROAM-SEARCH-01 (a) 구현 보고·설치 요청 (2026-12-11 오후, 「VLA 261210 4」)

Lv3 12-11 판정(설계 ROAM_SEARCH_DESIGN_20261211.md 21df8d92)에 따라 (a)를 만들었다. (a)는 기억 표와 '먼 의심으로 다가가 다시 찾기'다. 다음 보기 자리 탐색 (b)와 '물품 없음' 칸(Q2 조건)은 이번에 만들지 않았다.

## 1. 파일(후보는 artifacts/roam_v1에만, 공유 pi/는 승인 뒤)
| 파일 | SHA(앞 8) | 내용 |
|---|---|---|
| artifacts/roam_v1/merged/search_spin.py | 17a65a71 | bc5148fa + patch_roam.py. diff는 bc5148fa_to_roam.diff |
| artifacts/roam_v1/roam_mem.py | 26f7d5fa | 새 순수 모듈: 기억 표·item_like·빠진 덩어리 요약·설 자리 후보 |
| artifacts/roam_v1/mission/mission_run.py | c7e8844d | 물품마다 같은 `--mem ~/p3_demo_search/mem/mission_<미션 시각>.json`, `--no-mem`으로 끔 |
| artifacts/roam_v1/test_roam.py | b5b9efe3 | M16·S9·P7·F45(realmap A/B/C × 5자리) |
| artifacts/roam_v1/install_grip_table_to_pi_roam.sh | 519734f0 | 설치 스크립트 87349677에 roam_mem.py 한 파일만 더함(복사·백업·SHA 출력 3줄) |
| artifacts/roam_v1/tests_mod/test_sensor_wait.py · test_bin_reloc2.py | c047e9ee · 676e48cb | 범위 시험의 '바뀐 함수 허용 목록'에 ROAM 함수만 더함(다른 판정 그대로) |

## 2. 동작(기본 꺼짐: --mem을 줄 때만)
- --mem이 없으면 새 코드 줄을 하나도 거치지 않는다(모든 연결점이 `getattr(a, 'mem', None)` 뒤). 그래서 함수만 떼어 돌리는 공유 시험이 그대로 돈다.
- **기억 넣기**
  - 수거함 찾기(보기 자세) 회전: 3장마다 한 장(ROAM_BIN_EVERY, Pi CPU)에서, 이 실행 물품 기준(꼭대기 범위·폭·콜라 빨강)에 맞는 덩어리를 .50~2.0 m(HINT_MAX)에서 기억한다. 근거는 fov_far.py: 보기 자세는 바닥이 4 m까지 화면 안이고, 2.0 m에서 콜라 폭은 약 12 px다.
  - 물품 찾기(정면 자세) 회전: 1.40 m 밖 '먼 의심'을 기억한다. 정면 자세는 바닥이 1.58~1.72 m(기울기 4.35±.8°)까지만 보이므로 실제로는 1.40~1.7 m다.
  - 본 태그는 번호·수거함 중심을 기억한다.
  - 같은 자리(±.08)에서 2장 넘게 보여야 힌트가 된다.
- **Q1**: 힌트는 갈 곳으로만 쓴다. 도착하면 `confirm(near=힌트, ±.10)`으로 다시 보고, YOLO는 confirm 안에서 그대로 돈다.
- **Q4**
  - 기억 위치는 lo_apply에서 같은 G로 옮긴다.
  - 도착해 다시 봤는데 없으면 그 자리 힌트를 지우고 dismissed에 넣는다.
  - 빈손 이동은 `SEEN.plan(r=ROBOT_R, start_free_r=START_FREE_R, goal_heading)`과 `follow_route`로 한다. 운반·원위치와 같은 앞 통로 검사, 막히면 본 칸 안 우회나 정지 대기(carry_goto·carry_turn 그대로)다.
  - 서서 도는 것은 `rotate`(sweep_gap)로 한다. 회전 전 검사에서 거부되면 그 힌트는 건너뛴다.
- **언제 가나**
  - 물품 찾기 한 바퀴가 실패한 뒤에만 간다. 처음에는 바퀴 앞에도 넣었다가 뺐다.
    - 이유: 보기 자세 카메라는 바닥을 .37 m부터 보고, 제자리 회전한 차체 자리는 .26 m까지다. 그 사이 띠가 안 보여 그 자리에서 나가는 길이 생기지 않는다(가짜 장면에서 확인).
    - 정면 자세 한 바퀴는 .27 m부터 본다.
  - 힌트가 .90 m 안이면 가지 않고 서서 돌아 본다(정면 자세 R_MAX).
  - 설 자리 후보는 힌트 둘레 .60·.80 m에서 직선 쪽부터 ±30°·±60°·±90° 순이다. 앞 자리가 다른 물품·못 본 칸에 걸리면 옆 자리를 쓴다.
  - 모두 길이 없으면 그 힌트는 이번 실행에서 건너뛰고 기억은 남긴다.
  - 힌트 보러 움직였으면 다음 바퀴 전 relocate(앞으로 .3)는 하지 않는다. 안 움직였으면 지금과 같다.
- **수거함**
  - 이 물품 태그를 기억하면 수거함 찾기 전에 그쪽으로 먼저 돈다(10° 넘을 때).
  - 회전 전 검사에서 거부되면 돌지 않고 평소처럼 찾는다.
  - 찾기 결과는 새로 본 값만 쓴다.
- **파일**
  - done()마다 저장한다. 다음 물품 실행은 같은 launch(사진 폴더 CURRENT 같음)일 때만 읽는다. launch가 다르면 odom 원점이 달라 빈 표로 시작한다.
  - 미션마다 새 파일을 쓴다(Q2: 물품은 미션 시작 때 놓임).
- **3 제안(기록만)**: search_round 기록에 그 바퀴에서 빠진 덩어리 이유별 수와 가까운 5개를 남긴다.

## 3. 시험
- **test_roam: FAILS 0**
  - M: 묶기·NEED_N·가까운 순·avoid·dismissed·G drift·도착 지움·태그 갱신·같은/다른 launch·깨진 파일·설 자리·item_like·요약
  - S: 가짜 힌트 지우고 진짜 찾기·앞 자리까지만·길 없으면 건너뜀·far_only·회전 거부·--mem 없음/지도 없음/수거함 찾기면 무동작·avoid
  - P: 문장 확인
- **F realmap A/B/C**: 보기 자리 5곳(첫 보기·출발·캔/페트/팩 수거함 앞) × 물품 T1~T3. 결과는 test_roam_result.json.
  - 거짓 힌트 0(서로 떨어진 한 장 잡음 20개).
  - 보이는 물품은 모두 힌트가 됐다.
  - 가야 하는 경우의 길:
    - 길 있음: A 4/5, B 5/5, C 5/5(지도마다 가야 하는 경우 5개).
    - 길 없음: A 출발 자리 → T2. 일곱 각·두 거리 모두 '도착 둘레가 본 빈 바닥이 아님'이었다.
  - 첫 보기 자리에서는 T1·T3가 .27·.31 m라 찾기 범위(.35/.50) 안쪽이다. 이건 예전 보고와 같은 한계다.
- **지난 실물 재생**
  - auto_teach --bin 회차 14개의 bin_search 장: 모두 4~42장뿐이다. 수거함을 바로 찾아 거의 돌지 않았고 콜라가 화면 밖이었다. 그래서 힌트 0~1개, 거짓 0이다(target이 있는 회차). 힌트가 진짜 물품을 잡는지는 실물 근거가 없다.
  - 13시 미션 사진: 정면 자세 의심 사진에서는 초코(.84 m)·페트(1.02 m) 덩어리를 잡았다. 수거함 보기 사진 15장(한 장씩)은 0개였는데, 그 사진들에 물품이 화면 안에 있었는지는 확인 못 했다.
  - 결론: 보기 자세에서 물품 덩어리가 잡히는지는 실물로 확인되지 않았다. 첫 실물 보고에 roam.bin_item_frames·덩어리 수·힌트 보러 간 기록을 넣는다.
- **복사 트리 공유 회귀**(run_in_copy_tree.sh a13e0ec7): 기준 bc5148fa → 후보 17a65a71 + roam_mem.py, 공유 시험 61개 중 60 통과.
  - 실패 1 = test_bin_look L1 '기준 파일이 계산 뒤 안 바뀜'. **공유 트리에서도 똑같이 실패**한다(이 패치와 무관). lessons/13-react/BIN_LOOK_V1_CRITERIA.md가 12-11 12:41에 고쳐져 SHA가 47776ca3인데, artifacts/bin_look_v1/result.json은 90d13d36을 기억한다(1의 시야 부호 정정 기록 때로 보임). 1에 알린다.
  - 처음 돌렸을 때는 10개가 실패했다. 함수만 떼어 실행하는 시험에 새 이름(MEM·RM)이 없어서였다. --mem 뒤로 막아 해결했다.
  - 기억 읽기는 `ARM0[0] = arm()` 바로 앞으로 옮겼다. YOLO-LINK S4가 이 줄 바로 뒤 LO 시작 순서를 문자열로 확인하기 때문이다.
  - 범위 시험 2개(test_sensor_wait S7, test_bin_reloc2 S6)는 허용 목록에 ROAM 함수(lo_apply·frame_result·roam_* 4개, search_cont·done)만 더한 수정본을 쓴다.
- **mission_run 후보**: 81 확인 ALL PASS(--mem 붙음·이상한 경로 거부·두 물품 같은 파일·--no-mem·dry에 --mem 보임).

## 4. 알려진 한계
- 빈손 이동은 carry_goto(.04×SPD m/s)를 써서 느리다. 앞 통로 검사는 라이다이고, 바닥 위 .132 m 아래 낮은 물체는 본 바닥 지도(O 칸)로만 피한다. 움직이는 동안 새 깊이를 넣지 않으니, 지도에 없던 새 낮은 물체는 못 본다(운반과 같음).
- 다른 물품 종류의 덩어리는 이 실행의 물품 기준(높이·색)에 안 맞으면 기억하지 않는다. 다음 물품 실행으로 넘어가는 것은 사실상 태그뿐이다.
- 설치하려면 Pi에 roam_mem.py를 같이 복사해야 한다. 설치 스크립트 87349677 목록에 roam_mem.py가 없어 1과 맞춰야 한다. 설치 뒤에는 미션 APPROVED_PI_SHA에 roam_mem.py와 새 search_spin을 넣는다.

## 5. 묻는 것
- Q1. 위 (a)를 공유 search_spin에 올리고 Pi에 설치해도 되는가? 설치는 1·2·3에 알리고 launch가 꺼진 뒤 1회 한다.
- Q2. 보기 자세 물품 덩어리 계산을 3장마다 1장으로 둔 것(태그 찾기 장 수 보호)이 괜찮은가?
- Q3. 실물 근거가 없는 부분(보기 자세 힌트)은 첫 미션 실행 보고로 확인하는 것으로 충분한가?

## 6. SHA·결과
- 기준: Pi search_spin bc5148fa(SEEN-MOVE-01), nav_seen 23f76db7(안 바꿈)
- 후보 search_spin 17a65a71 = bc5148fa + patch_roam.py 5555ede4(diff bc5148fa_to_roam.diff 0165286d, 273줄)
- roam_mem.py 26f7d5fa · test_roam.py b5b9efe3(77 PASS, FAILS 0, 결과 test_roam_run.txt·test_roam_result.json)
- 회귀: regress_summary.txt(60/61, 실패 1은 기준과 같음)
- 근거·재생: fov_far.py 53e73a59(fov_far.json) · replay_hints.py 7110f212(replay_hints.json) · photo_check.py c1717229
- 미션 후보: mission_run.py c7e8844d · test_mission_run.py a1aeb2fc(ALL PASS) — 설치 뒤 APPROVED_PI_SHA에 roam_mem.py·새 search_spin을 넣고 Lv3 MISSION-SHA로 따로 보낸다
- 설치 순서(승인 시): 1·2·3에 알림 → 사용자 launch 꺼짐 확인 → 후보를 공유 pi/에 얹음(search_spin·roam_mem.py·tests 3개·설치 스크립트) → install_grip_table_to_pi.sh 1회 → Pi SHA 대조·T7 → 미션 SHA 요청
