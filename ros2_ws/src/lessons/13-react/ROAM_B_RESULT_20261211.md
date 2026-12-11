# ROAM-SEARCH-02 구현 결과 — Lv3 설치 판정 요청 (12-11 오후, 「VLA 261211 4 - 미션」)

요청서 ROAM_B_REQUEST_20261211.md(4dd259e4)의 Q1~Q6 조건부 승인을 따라 만든 후보다. 모두 `--mem`일 때만 동작한다(미션이 넘김). `--mem`이 없으면 1c6bc567과 동작이 같다. 실물·Pi 변경은 0이다.

## 1. 기준과 후보

| 파일 | SHA | 비고 |
|---|---|---|
| 기준 search_spin | 1c6bc567 | 17a65a71(ROAM (a)) + SEARCH-DIR-01(2 설치) |
| 후보 search_spin | **cd7f7f76** | `artifacts/roam_v2/merged_search_spin.py` = `patch_roam2.py`(ec85e097) + `roam2_funcs.py.txt`(f5df452c) |
| roam_mem.py v2 | **152ad4f8** | v1 API를 그대로 두고 확장. v1 파일(17a65a71이 쓴 것)도 읽음 |
| mission_run.py 후보 | **0caadf40** | `artifacts/roam_v2/mission/`. 승인 중인 024bd51e에 `--mem-kinds`(미션 물품 전부)·승인값 2줄 추가. 시험 3f1a236c ALL PASS |
| 시험 test_roam2.py | 1e463ad1 | 새 시험. 카메라 자료 cam_fixture.json c728a896(FK r6 + 공장 K, 만든 도구 cam_fixture.py 83ee00a5) |
| 공유 시험 수정본 | tests_mod/ | test_roam 1d987aa2(S를 roam_visit+roam_approach로)·test_bin_reloc2 b182d7e7·test_sensor_wait c8b02ad6(허용 함수에 새 5개). 원본은 shared_backup/ |

## 2. 바뀐 동작(search_spin)

1. **다가가며 확인**(Q1·Q2, roam_visit → roam_approach)
   - 힌트 앞 설 자리까지 본 바닥 A* 길을 STEP .30씩 간다. 멈출 때마다 힌트 쪽으로 서서 새 깊이 한 장을 본 바닥 지도·물품 없음 칸에 넣고(roam_seen_now) 확인한다.
   - 확인 방법은 거리로 나눈다.
     - 1.40 m 밖: 확인하지 않고 다가간다.
     - .85~1.40 m: 보기 자세(cut_look, FAR-LOOK과 같음)로 확인한다.
     - 그 안: 정면 자세 confirm으로 확인한다.
   - 집기 판단은 늘 그 자리에서 다시 본 값이다(confirm·YOLO).
   - 거리 ≤ **D_NOT .80**에서 확인이 안 될 때는 화면 안 여부로 나눈다. 판정에 쓰는 원기둥은 이 실행 물품(반지름 + 힌트 오차 .10)이다.
     - 기울기 4.35±.8° 세 값 모두에서 원기둥 전체가 화면 안이면 **'확인 결과 대상 아님'**이다. RUNLOG에 `roam_not_target`, 사진 `roamnot`을 남긴다.
     - 화면 밖이거나 투명(nolabel), 또는 길이 끊기면 '판정 못 함'이다. 기억은 두고 이번 실행에서만 건너뛴다.
   - v1과 다른 점(Claude 판단, 확인 요청): 대상 아님이어도 덩어리를 **지우지 않는다**. 그 물품 종류만 `not_for`에 넣는다. Q3 "모든 종류 기억"이라 다른 물품일 수 있기 때문이다.
2. **모든 종류 기억**(Q3)
   - 넣을 때(roam_collect·roam_bin_items)는 `--mem-kinds` 미션 물품 꼭대기 범위의 합집합을 쓴다. 색으로 빼지 않고 빨강 비율을 잰다.
   - 쓸 때(hints crit)는 이 실행 물품 꼭대기 범위로 거르고, 콜라만 잰 빨강 ≥ .08로 거른다.
   - 이 실행 물품 후보는 1.40 안이면 기억하지 않는다(회전 찾기가 바로 확인). 다른 종류는 1.40 안도 기억한다.
3. **물품 없음 칸**(Q4, roam_mark, frame_result에서)
   - 칸 E: 깊이 점이 모두 |h| ≤ .015인 칸.
   - 칸 J: 바닥이 아닌 점이 있는 칸.
   - 둘 다 base에서 .35~.90 고리 안이고, 가장 큰 미션 물품 원기둥을 그 칸에 세웠을 때 ±.8° 모두 화면 안인 장에서만 표시한다.
   - 운반 중에는 표시하지 않는다. Pi CPU를 위해 .5 s·5 cm·8°가 넘을 때만 표시하고, 시간은 `roam.v2.chk_ms`로 기록한다. LO 보정 G를 같이 받는다.
4. **다음 보기 자리**(Q5·Q6, roam_explore, Nav2 안 씀)
   - 힌트가 없으면 경기장 안에서 아직 E·J가 아닌 칸을 가장 많이 보는 자리로 간다.
     - 경기장: 설치도 외곽을 "launch 원점 = 출발 ▶"으로 옮기고 .10 줄인 것. 라이다 벽과 .10 넘게 다르면 그쪽 띠를 뺀다.
     - 후보 자리: .25 격자 중 본 바닥이고 회전 원 .29가 빈 곳. 라이다 벽 뒤 칸은 빼고 센다.
   - 점수는 새 칸 ÷ (길 + .30)이다. 상위 4곳만 A* 길을 계산한다.
   - 새 칸이 **GAIN_MIN 4**보다 적으면 가지 않는다. 실행마다 **--roam-views 4**번까지 간다.
   - search_cont는 `a.rounds + roam_views` 바퀴를 돈다. 탐색이 못 움직이면 기본 바퀴 안에서는 relocate를 그대로 하고, 기본 바퀴가 끝났으면 멈춘다.

Claude 제안값(사용자 결정): D_NOT .80, STEP .30, N_VIEW 4, GAIN_MIN 4.

## 3. 시험

- test_roam2 **FAILS 0**.
  - R1~R27 순수 계산: 합집합, 화면 안(정면 세운 콜라 전체 .30~.92 m), 누운 초코 칸은 E가 아님, 경기장·라이다 옆벽, v1 파일 읽기.
  - A1~A13 가짜 로봇에서 실제 후보 함수:
    - 1.6 m 힌트에 STEP으로 다가가 찾음.
    - 빨강 통과 초코를 .60 m·화면 안에서 대상 아님으로 판정(기억 둠, 콜라만 뺌).
    - 화면 밖·투명은 판정 못 함.
    - 높이·빨강이 안 맞는 덩어리는 힌트가 안 됨.
    - 벽 뒤 힌트는 길 없음.
    - 운반 중에는 칸 표시 없음.
    - 탐색 자리 이동, 상한 지킴.
- **W realmap A·B·C × 2배치(T 구역 / 먼 쪽) × 미션 3물품 = 18실행**: 광선 깊이(4 px) + 실제 nav_seen.SeenFloor + 후보 함수.

  | 배치 | 찾음 | 거짓 '대상 아님' | 누운 물품 칸이 E | 닿음 | 메모 |
  |---|---|---|---|---|---|
  | T 구역 | 9/9 | 0 | 0 | 0 | 포켓볼은 힌트로(1.06 m 보기 자세) |
  | 먼 쪽 | 9/9 | 0 | 0 | 0 | 대상 아님 7건은 모두 다른 물품 자리. C 초코는 보기 자리 1번 뒤 찾음 |

  - 한계 ①: confirm·cut_look은 가짜(물품 종류와 화면 안 여부만 봄)다. 실제 깊이 잡음·YOLO는 시험하지 않았다.
  - 한계 ②: 보기 자리 이동은 18실행 중 1번만 쓰였다. 주로 A12 단위 시험에서 확인했다.
  - 한계 ③: roam_seen_now·roam_mark의 Pi CPU 시간은 실물에서 기록해 보고한다.
- **복사 트리 회귀 63개 전부 통과**: 기준 1c6bc567 → 후보 cd7f7f76, 공유 tests 전부 + test_roam2 + 수정본 3개, T7 포함. 로그 `artifacts/roam_v2/regress.log`.
- 미션 후보 test_mission_run 3f1a236c ALL PASS: `--mem-kinds` 형식 검사, `--mem` 없으면 안 붙음.

## 4. 알려진 한계·Claude 판단

- 경기장은 **사람이 출발 ▶에 놓고 launch했다**고 가정한다(odom 원점). 라이다 옆벽 확인이 .10 넘게 다르면 그쪽은 탐색하지 않는다. 회전 오차가 커서 네 벽 모두 다르면 탐색이 줄어든다.
- 투명 nolabel은 '대상 아님'을 판정하지 않는다(깊이가 비어 화면 안이어도 증거가 없음).
- 빨강 비율은 기억할 때 컬러 영상이 있을 때만 잰다. 없으면 빨강으로 거르지 않고, 도착 뒤 confirm·YOLO가 판정한다.

## 5. 설치(승인 시)

순서는 3의 J1과 먼저 승인된 쪽이 먼저다. 나중 쪽은 앞 판 위에 다시 얹어 새 SHA와 복사 트리 결과만 보낸다.

1. 공유 pi/에 search_spin cd7f7f76과 roam_mem 152ad4f8을 넣는다. 공유 tests에 test_roam2와 수정본 3개를 넣고 T7 INSTALLED를 갱신한다.
2. launch가 꺼진 상태에서 설치 스크립트 f1fd0b1a를 1회 실행하고 Pi SHA를 대조한다.
3. lessons mission_run_v2에 mission_run 0caadf40과 시험 3f1a236c를 넣는다.
4. MISSION-SHA를 다시 요청하고, 명령서 §7 첫 실물 보고 항목에 v2를 추가한다.

첫 실물 보고 항목:
- `roam.v2`(views, not_target, undecided, chk_calls·chk_ms)
- 힌트 방문 상태
- 대상 아님 사진
- 경기장 옆벽 판정(sides·excl)

## 6. Lv3 판정 뒤 반영 (12-11 오후)

- Lv3는 판정 1~4를 승인했다. 판정 1에는 덧붙인 조건이 있다: 같은 덩어리를 **모든 미션 종류**가 not_for로 가지면 지운다.
  - 반영 내용: roam_mem `Mem.prune_not(names)`를 추가했다. roam_visit에서 '대상 아님' 판정 뒤에 부른다(`rec['pruned']`). 시험은 R8b다.
  - 바뀐 SHA:
    - roam_mem 152ad4f8 → d8a6e0d0, roam2_funcs → 8ace0266, test_roam2 → f5aba5a1.
    - 1c6bc567 위 후보 cd7f7f76 → ea7d44d2. 이것은 시험용이고, 설치는 J1 위에 다시 얹은 판으로 한다.
- 공유 시험 수정은 이제 통째로 덮지 않는다. `tests_mod/apply_mods.py`가 지금 공유 tests에 새 함수 이름 5개만 넣는다. 그래서 3의 J1이 넣는 `pick_lying`이 그대로 남는다. test_roam은 ROAM (a) 판과 바이트가 같을 때만 바꾸고, 다르면 멈춘다.
- J1 흉내 트리(공유 1c6bc567 + 3의 patch_j1·lying_j1·J1 시험 사본) 위에 ROAM-02를 얹어 전체 회귀를 미리 돌렸다. 결과 65개 실패 0(J1 7bf135f7 위 후보 d18e124a). 실제 설치는 3이 알려 주는 SHA 위에서 다시 한다.
