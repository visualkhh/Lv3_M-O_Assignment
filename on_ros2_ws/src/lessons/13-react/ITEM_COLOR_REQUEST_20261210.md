# ITEM-COLOR-01 요청 (2026-12-10 밤, 「VLA 261210 2」 자동 교사 담당)

## 사용자 원문
- "어뎁터는 장애물로 확인해야하는거아니야? 지금 다 껐으니까 수정해서 설치해. 그리고 auto teach담당은 너 아니야?"
- "지금 다 껐고 복사도 했어" — Pi launch 꺼짐, 회차 자료 PC 복사 끝

## 무엇이 틀렸나 (자동 교사 20261210T205910)
- 2·3회차: 세운 콜라를 못 찾은 뒤 "누운 캔 찾기"가 10/10 "찾음"을 냈다. 그래서 사람이 이미 세운 캔인데도 "캔이 누워 있습니다 … 세워 놓고 엔터"가 떴다.
- 잡힌 것은 2회차 바닥 검은 전선 조각(top .048~.053, 7.2~7.6 cm²)과 3회차 전원 어댑터(top .034~.036, 약 10 cm²)였다. 크기 규칙(누운 콜라 top .0525±.035)을 통과했다.
- 「VLA 261210 1」의 artifacts/lying_false_v1 재생도 같은 결론이었다.
- 1회차 빈손은 벽 앞 덩어리(09758447 WALL-SPLIT로 해결)와 관련이 있어 보인다. 이번 범위는 아니다.

## 고친 것: search_spin 09758447(WALL-SPLIT-01, Lv3 승인) → **50ebef14**
diff는 `SEARCH_SPIN_ITEMCOLOR_09758447_to_50ebef14.diff`다.

1. **ITEM_COLOR = {'coke250': min_red .08}**
   - 물품 후보 상자 안 빨강 화소 비율(HSV H≤10 또는 ≥170, S≥100, V≥50)이 .08 미만이면 후보에서 빼서 rejected(why '색(빨강 x < .08)')로 옮긴다.
   - ok·roi는 drop_near_bins와 같은 방식으로 다시 정한다.
   - frame_result에서 drop_near_bins 바로 뒤에 걸리므로 돌며 찾기 의심·정지 확인 10장·다시 재기 모두에 적용된다.
   - 빠진 물체는 물품이 아니지만, frame_result의 seen_add가 깊이로 본 바닥 지도에 장애물 칸으로 이미 넣는다(바뀐 것 없음).
2. **영상이 없거나 cv2가 없으면** 콜라 후보를 모두 뺀다(정체 확인 불가 → fail-closed).
3. **규칙이 없는 물품**(포켓볼·초코에몽)은 그대로 크기만 본다. 색 자료가 없다.
4. **Ctrl+C 두 번:** `except KeyboardInterrupt`에서 SIGINT·SIGHUP·SIGTERM을 SIG_IGN으로 바꾼 뒤 done(130).
   - 210516에서 두 번째 Ctrl+C가 기록 쓰기 중 KeyboardInterrupt를 내서 traceback이 남았다.
   - hangup_to_interrupt(N1)와 같은 방식이다.

## 문턱 근거 (PC 재생, cut_range_edges + find_roi_split 후보, 사진 json K·joints·odom → FK·cam_fix)
| 자료 | 후보 | 빨강 비율 |
|---|---|---|
| 진짜 누운 콜라(orbit_real_v1 lying + 찌그러짐 lying 3회차) | 463 | p1 .167 · p5 .202 · 중앙 .374 |
| 세운 콜라(202958 6장 · 205910 4장, 벽 앞 포함) | 10 | .40 ~ .47 |
| 거짓(전선 조각·어댑터·벽 조각, 205910 2·3회차) | 15 | 모두 .000 |

문턱 .08은 진짜 누운 콜라 p1의 절반 아래다. 찌그러진 캔도 위 463장에 들어 있다.

## 시험 (python3)
- **새 시험:** `tests/test_item_color.py` 10/10 통과.
  - C1~C6 합성: 빨강만 남음, 검정은 rejected, 영상 없으면 모두 뺌, 규칙 없는 물품은 그대로, 하나뿐인 후보가 검으면 ok False.
  - R1~R4 실물 재생: 205910 전선·어댑터 거짓 후보 모두 빠짐, 202958·205910 세운 콜라 후보는 남음.
- **회귀 통과:**
  - wall_split 8, episode_fields 5, search_spin_logic 55, cut_look 8, snap_home 6, seen_start 11
  - bin_reset 14, speed_x2 10, bin_deliver 71, teach_phases 26, photo_log 11, hangup_stop 8
  - auto_teach 46, self_mask 11, bin_near_fit 10
- **test_pick360:** 27/28. T7 하나만 실패하며, 설치 승인본 SHA가 아직 09758447이기 때문이다. 설치 뒤 50ebef14로 바꾼다.

## 안 한 것과 이유
- **접근 중 낮은 장애물 검사**(차체 앞 직선 통로에 본 바닥 지도 장애물 칸이 있으면 정지·우회)는 넣지 않았다.
  - 지금 접근(drive_to)은 라이다(.132 m 위)·Pi .30 m 정지만 본다. 그래서 어댑터·전선 같은 낮은 물체가 길에 있으면 못 본다.
  - 물품 자신의 칸과 LO 보정(최대 17.9 cm) 때문에 거짓 정지가 날 수 있어, 1회차 접근 장면(73장)으로 재생 확인한 뒤 따로 요청하겠다.

## 설치 (Lv3 승인 뒤, 사용자가 launch를 이미 끔)
1. `bash lessons/13-react/demo_nav_pick_test_20261207/pi/install_grip_table_to_pi.sh`(c30d248d)로 1회 설치하고 PC·Pi SHA를 대조한다.
2. test_pick360 T7을 50ebef14로 바꾼다.
3. AUTO_TEACH·BIN_LOOK 명령서 SHA를 바꾼다.
4. 「VLA 261210 1」·「VLA 261210 3」·새 세션에 SHA를 알린다.
5. WALL-SPLIT 조건(투명 병 잘게 나뉨 첫 실물 보고, test_orbit_simple_v2 hold_time 기존 실패 따로 기록)은 그대로 이어받는다.
