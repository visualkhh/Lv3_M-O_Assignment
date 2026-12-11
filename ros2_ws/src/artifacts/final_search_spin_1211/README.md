# 최종 search_spin 설치 묶음(12-11, 「VLA 261210 2」 정리) — 승인 전 판은 공유 pi/ 밖

**쌓인 순서:** 867247af(ALIGN-TRY) → 28d14f5c(O4) → 4cf28a62(CONFIRM-EARLY) → 01aaf143(1의 TURN-SIDE·NEAR-CLOSER·SENSOR-WAIT·TIMEOUT-RC·BINTAGS-PROV) → **05dfc64d**(2의 patch_lowobs b99a6ef8 → patch_standing_min 44fd2e82)
- 재현: `python3 artifacts/approach_lowobs_v1/cand/patch_lowobs.py artifacts/turn_side_v1/search_spin_01aaf143.py /tmp/a.py && python3 artifacts/crushed_candidate_v1/cand2/patch_standing_min.py /tmp/a.py /tmp/b.py` → b.py = 05dfc64d.
- 함수 차이: 01aaf143 대비로는 2의 함수만 바뀌었다(main 안 lo_apply·look·lowobs_blocked·lowobs_tick·pick·with_limits, 최상위 item_top_lim·lowobs_*). ac73728e(4cf28a62+2의 두 패치) 대비로는 1의 함수만 바뀌었다(test_sensor_wait S7 통과).
- STANDING_TOP_MIN 기본 .062(Claude 제안, 사용자 결정 대기). 사용자가 .02를 고르면 손가락–바닥 검사를 넣은 새 판을 Lv3에 다시 보낸다.

## 파일(SHA256SUMS)
- `search_spin_05dfc64d.py` → Pi·공유 `pi/search_spin.py`
- `tests/test_bin_deliver.py` d6b92123: 1의 판(artifacts/turn_side_v1)에 LOWOBS 가짜 환경 2곳(patch_test_bin_deliver a85ff70d)을 넣은 것이다. 공유 tests/의 것을 대체한다.
- `tests/test_confirm_early.py` 7d1a96ba: 환경 SS_BASE=`artifacts/trash_grasp_o4_candidate/search_spin_28d14f5c_on_867247af.py`(28d14f5c)가 있어야 E1~E5를 돈다.
- `tests/test_approach_lowobs.py` 6e700681, `tests/test_crushed_standing.py` 642bc230: SS_FILE이 없으면 ../pi/search_spin.py를 쓴다.
- 1의 시험(test_turn_side·test_near_closer·test_sensor_wait·test_timeout_rc·test_bintags_prov·test_carry_detour·test_guard)은 1의 경로(artifacts/turn_side_v1)에서 넣는다. test_sensor_wait S7은 최종 판에서 TURNCLOSE_BASE=ac73728e(`artifacts/crushed_candidate_v1/cand2/search_spin_lowobs_crushed_on_4cf28a62.py`)로 돌린다.

## 회귀(복사 트리, `/tmp/claude-1000/s/894921311220/scratchpad/stack01/stack_regress.sh`)
- 49종 중 실패는 둘이었다.
  - test_pick360 T7: Pi 설치본 SHA 대기, 예상된 것.
  - test_sensor_wait S7: 기준 4cf28a62라 2의 함수까지 잡혔다. 기준 ac73728e로 다시 돌리면 FAILS 0.
- test_approach_lowobs·test_crushed_standing은 환경 변수 없이도 ALL PASS. test_confirm_early ALL PASS. test_lying_hook ALL PASS.
- 설치는 「VLA 261210 1」이 스크립트 87349677(lying_grasp 7f14cbd7·lying_pick c6e42fc8 포함)로 1회 한다.
