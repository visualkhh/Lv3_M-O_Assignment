# Lv3 결과 보고 — CONFIRM-EARLY-01 설치 승인 요청(12-11, 「VLA 261210 2」)

실물·Pi 0. 공유 pi/search_spin은 건드리지 않았다(후보는 artifacts에만).

## 1. 판
- 기준 28d14f5c(`artifacts/trash_grasp_o4_candidate/search_spin_28d14f5c_on_867247af.py`, O4 Lv3 설치 승인판).
- 후보 **4cf28a62** `artifacts/confirm_early_v1/early_on_search_spin_28d14f5c_on_867247af.py`. 패치 `artifacts/confirm_early_v1/patch_early.py` 038f30c2(문자열 일치).
- diff `lessons/13-react/SEARCH_SPIN_CONFIRMEARLY_28d14f5c_to_4cf28a62.diff` **def16ccd**(74줄):
  - gather(kind, n=10, timeout=8.0, **done=None**): done이 있고 참이면 그 장에서 멈춤. 없으면 예전 그대로.
  - confirm: 판정 계산을 score(fr)로 묶어 판정과 조기 종료가 같은 계산을 쓴다(계산 줄은 그대로 들여쓰기만).
  - early = kind == 'item' and not allow_grip_zone. 물품 찾기 확인만 같은 자리 confirm_need(3)장이 맞는 순간 멈춘다. 다시 재기(allow_grip_zone)·수거함(bin)은 10장 그대로.
  - RUNLOG confirm 줄에 early 필드.

## 2. test_confirm_early(7d1a96ba) — 결과 `artifacts/confirm_early_v1/test_confirm_early_4cf28a62_result.txt`, ALL PASS
- S1~S4 소스: 조기 종료는 물품 찾기만, gather는 done 없으면 그대로, 다시 재기 호출 allow_grip_zone=True 그대로, RUNLOG early.
- **E1 무작위 400장면(near·avoid·None 장·시간 초과 포함): 통과/거부가 연결 전 판과 400/400 같음.**
- **E2 조기 종료 장 수:** 통과 274건 중 조기 종료 258건. 모은 장은 3~10장(같은 자리 3장째에서 멈춤).
  - 다가갈 목표(맞은 장 xy 중앙값)의 10장 판 대비 차이: 중앙 .33 cm, p90 .93 cm, 최대 14.4 cm.
  - 3 cm 넘게 다른 1건은 새 판 목표가 진짜와 .6 cm, 옛 판이 14.1 cm였다(옛 판이 뒤 장의 잡음 후보에 끌림).
- E3 거부되는 장면은 끝까지 모음(장 수 같음).
- **E4 다시 재기(allow_grip_zone) 150/150, E5 수거함(bin) 150/150:** 결과·이유·장 수·RUNLOG가 연결 전 판과 같고 early=False. 10장 그대로다.
- E6 YOLO 켜짐: 1번 묻고, 멈출 때까지 모은 장 안의 3장을 보냄(274/274). E7 YOLO 뺌이면 None.
- E8 처음부터 같은 자리면 3장에서 멈춤(RUNLOG early=True·frames 3). E9 None·빈 장이 섞여도 같은 자리 3장째에서 멈춤.

## 3. 회귀
- 4cf28a62 단독(12-10 밤): 전부 통과. 가짜 gather가 done을 받도록 고친 시험 두 개는 이미 공유 tests에 있다(test_search_spin_logic 7043667c, test_yolo_link b153d05f, 지금 공유 파일과 SHA 같음).
- 「VLA 261210 1」 01aaf143(이 판 위 다섯 패치): 45종 중 test_pick360 T7(Pi 설치본 SHA 대기)만 실패, test_confirm_early ALL PASS.
- 예상 효과: 실물 기록에서 물품 확인이 5.0~9.2 s 걸렸다(깊이 10장). 같은 자리 3장이면 멈추므로 2~3 s로 줄 것으로 본다(실물 확인 전).

## 4. 요청
- **Q1** CONFIRM-EARLY 4cf28a62 설치 승인? Lv3 제안대로 중간 판을 차례로 깔지 않고, 모두 승인된 마지막 판 하나만 1회 설치·SHA 대조한다.
- 설치 때 tests/에 test_confirm_early.py(7d1a96ba)를 같이 넣는다. 이 시험은 SS_BASE(28d14f5c 사본)가 있어야 E1~E5를 돌리므로, 기준판 사본 경로를 명령서에 적는다.
