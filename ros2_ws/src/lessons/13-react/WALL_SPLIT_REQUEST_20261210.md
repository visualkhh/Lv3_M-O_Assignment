# WALL-SPLIT-01 + 기록 필드(VLA-V1-TEAM-V3-01 Q3) — 「VLA 261210 1」, 12-10 밤

## 1. WALL-SPLIT-01: 벽 앞 콜라 못 찾음
분석은 「VLA 261210 2」가 했고, 사용자 지시로 수정을 넘겨받았다.

**실패 (run 202958, search_spin 79a45a38 판):**
- 콜라는 파란 칸막이 바로 앞에 있었다.
- 의심 4번, 확인 4번 모두 "같은 자리 0장"이었다.
- 원인: orbit_auto_roi `label`은 화면 4-이웃으로만 잇고 깊이 차를 보지 않는다. 그래서 콜라(.5~.65 m)와 뒤 벽 아래 띠(1.0~1.2 m)가 한 덩어리(폭 .74~.99)로 묶여 거부됐다.
- 기존 `cut_range_edges`(이웃 수평 거리 차 > .06 경계를 지움)로는 끊지 못했다. 깊이가 섞인 가장자리 화소가 다리를 놓았다.

**수정 (search_spin 4dc5b195 → 09758447):**
- `label_split`을 추가했다. 이웃 화소(2 px 솎음) 깊이 차가 < `ITEM_DEPTH_TOL` .03 m일 때만 잇는다.
- `find_roi_split`은 물품 찾기(frame_result의 물품 쪽)에서만 OAR.label을 잠깐 바꿔 끼우고, 끝나면 되돌린다.
- 수거함 찾기는 태그로만 하므로 find_roi를 부르지 않는다. 그래서 수거함 쪽은 바뀌지 않는다.
- **orbit_auto_roi.py는 그대로(1d2875a6)다.** 처음에는 이 파일에 옵션을 넣었다. 그러자 원주·찌그러짐 도구의 SHA 고정 시험 2개(test_crushed_index_v3_360 t01, capture360 t9)가 깨져서, 수정을 search_spin 안으로 옮겼다. 결과는 같다.

**재생 (저장된 물품 사진 509장)** — artifacts/wall_split_v1/replay_wall_split.py a62642d1, 출력 replay_out_v2.txt 78cc78ab:
- 사진 출처: 데모 사진, 자동 교사 접근 장면(search·remeasure·found·drive), 202958 실패 사진.
- 계산은 search_spin과 같게 했다: FK+odom+cam_fix+cut_range_edges, 물품 높이 ±.035.

| 결과 | 장 수 | 내용 |
|---|---|---|
| 둘 다 찾음 | 99 | 위치 차 최대 .019 m, .02 넘음 0 |
| **새것만** | **32** | 모두 콜라(꼭대기 .130~.138, 폭 .044~.082). 202958 6장, 190911·194610·202247 접근 장면 |
| 예전만 | 1 | cokefound_2612101358. 콜라 없이 **수거함만** 찍힌 사진에서 예전 방식이 수거함 왼벽(폭 .161)을 물품으로 잘못 잡았다. 새것은 "후보 2개"로 거부한다(fail-closed). |
| 둘 다 못 찾음 | 377 | 대부분 물품이 화면에 없는 회전 장면 |

- 202958 나머지 2장(383° 의심, 032 탈락)은 두 방식 모두 0장이다. 콜라가 아닌 다른 물체로 보이는데, 확인하지는 못했다.
- 한계: 이 자료에는 콜라 세움과 초코에몽 세움만 있다. **투명 페트·포켓볼·누운 물품은 재생 자료가 없다.** 투명 병은 깊이가 고르지 않아 조각이 더 잘게 나뉘고, MIN_PX 미만 조각은 버려진다. 그래서 투명 병 찾기가 나빠질 수 있다. 투명 페트 실물 집기는 0-HP 권고대로 보류 중이다.
- 시간(PC): 한 장 .03~.05 s.

## 2. episode.json 기록 필드 (Lv3 VLA-V1-TEAM-V3-01 Q3 승인, 「VLA 261210 3」 요청, 기록만)
- `speed`: SPD(SPEED-X2 배율)를 episode.json 맨 위에 넣는다.
- carry 단계 `teacher_kind`:
  - `search_spin_seen`: 본 바닥 A* 길.
  - `search_spin_retrace`: 지나온 길 되짚기.
  - 요청은 retrace 하나였지만 지금은 두 길이 다 쓰여서 둘로 나눴다.
- carry 단계 `route_odom`: 계획한 순간의 경유점 [[x,y],…]. 마지막이 정렬점이다.
- 우회로 길이 바뀌면 `route_changes`에 [{i: 장 번호, route_odom}]를 덧붙인다.
- `labels`에 설명 두 줄을 넣었다.
- 동작 변경은 없다.

## 시험
- 새로 만든 시험:
  - test_wall_split 2f114ff7 **8/8**: W1 orbit_auto_roi 1d2875a6 그대로·search_spin만 켬, W2 단위, W3 202958 실물 2장, W4 수거함만 사진 거부, W5 label 되돌림
  - test_episode_fields a04fa151 **5/5**
- 시험 틀 3곳(teach_phases·approach_guardmap에 SPD, bin_deliver에 af_route 주입)을 맞췄다.
- 회귀 통과:
  - teach_phases, approach_guardmap, bin_deliver, bin_reset 14/14, auto_teach, photo_log, search_spin_logic, carry_detour, speed_x2, bin_near_fit, bin_look
  - hangup_stop, llm_pick_cmd, guard, block_reloc, pick_measure_b1, cut_look, seen_start, self_mask, nav_seen
  - crushed_index_v3_360 11/11, capture360 11/11
- test_pick360은 T7(설치본 4dc5b195) 1건만 실패한다. 설치 전이라 예상된 결과다.
- test_orbit_simple_v2 test_hold_time 1건은 이번 변경과 무관하게 이미 실패하던 것이다. arm_watch 시간 알림을 끈 aa2b2f18 뒤 문구 기대값이 남아 있다.

## 판단 요청
- Q1: 물품 찾기 덩어리 잇기를 깊이 차 .03으로 끊는 것. 투명 병 재생 자료가 없는 한계를 기록해 둔다.
- Q2: 기록 필드 3개(+route_changes). teacher_kind는 두 값이다.
- Q3: 설치. 사용자가 지금 자동 교사를 돌리고 있다(4dc5b195). 사용자가 launch를 끈 뒤 c30d248d로 1회 설치하고 SHA를 대조한다. T7을 갱신하고, 명령서 SHA를 맞추고, 「VLA 261210 2」·「VLA 261210 3」에 알린다.
