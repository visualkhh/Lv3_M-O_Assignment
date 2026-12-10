# CRUSHED-E3-360 결과 (12-10, 1회 실행)

- prereg f357fd2f · code f22728e7 · test e68620c1 · new_features 92150a9c · results 47fc4e2c
- 주 조건: rev(사용자 검토 상자) · box_only · 종류(type). Lv3 CRUSHED-E3-360 조건부 승인(E1~E4·Q1~Q3) 반영.

## 표 주의(E4)
- 12-10 바퀴는 12-07·12-09와 같은 바닥이다(사용자 확인). 환경 독립 검증이 아니다.
- coke250_crushed3 standing은 sensor_stale로 멈춘 바퀴다(I2 예외 승인, partial=true, 489°).
- 학습 실물 12바퀴와 crushed1은 640×480을 .75 축소+회색 띠로 바꾼 것이고, 12-10 바퀴는 처음 쓰는 실제 640×360이다.
- 그리퍼 벌림이 날마다 다르다: 12-07 −.0048(닫힘), 12-09 +.0145(열림), 12-10 약 +.0044.
- 모양 수: 캔 3개(crushed1 눕힘 / crushed2 세움·눕힘 / crushed3 세움), 팩(초코) 2개(crushed1 눕힘·세움 / crushed2 세움·눕힘). 페트는 찌그러짐 없음.
- 팩은 새 모양이 1개라 "모양을 더 넣으면 나아지나"를 잴 수 없다(M2가 더하는 것은 캔 모양뿐).
- 주 조건은 사용자 검토 상자(box_only)다 — 운영 경로(자동 상자) 성능을 말하는 결과가 아니다(Lv3 Q2).
- M1은 기존 E3 조건(분할 5a374255, 18°×2 묶음·간격)을 그대로 따른다(이전 E3를 M1로 흡수, Lv3 Q3).
- crushed1 val 49장은 모델마다 1회 측정하고 전부 보고한다. val로 모델·알파를 고르지 않는다(알파는 각 모델 학습 행 안 묶음 CV, Lv3 E1).

## 결론(규칙 결과 그대로)
- can: enough — 다른 모양을 넣으면 새 모양 정확도가 모두 0.95 이상 — 추가 촬영 불필요(같은 바닥·이 모양 범위)
- pack: enough — 새 모양 정확도가 모두 0.95 이상 — 추가 촬영 불필요(같은 바닥·이 모양 범위)

## 판정(주 조건 rev box_only type)
- can: **enough** — 다른 모양을 넣으면 새 모양 정확도가 모두 0.95 이상 — 추가 촬영 불필요(같은 바닥·이 모양 범위)
  - coke250|crushed2: M1 0.998 / M2 0.998 / M2p 0.865 / M2c(기술) 1.0
  - coke250|crushed3: M1 0.915 / M2 1.0 / M2p 0.713 / M2c(기술) 0.93
- pack: **enough** — 새 모양 정확도가 모두 0.95 이상 — 추가 촬영 불필요(같은 바닥·이 모양 범위)
  - chocoemong190_choco|crushed2: M1 1.0 / M2 None / M2p 1.0 / M2c(기술) 1.0

## M0(지금 모델) 검증 — 12-10 바퀴, 종류
- auto_type_box_only: M0 0.769 / M1 0.981
- auto_type_main: M0 0.881 / M1 0.992
- rev_type_box_only: M0 0.768 / M1 0.987
- rev_type_main: M0 0.879 / M1 0.994

## 바퀴별(주 조건) M0 / M1
- chocoemong190_choco_crushed2_lying_multi_20261210-112625: n 204 M0 0.985 M1 1.0
- chocoemong190_choco_crushed2_standing_multi_20261210-111613: n 204 M0 1.0 M1 1.0
- coke250_crushed2_lying_multi_20261210-103606: n 207 M0 0.42 M1 1.0
- coke250_crushed2_standing_multi_20261210-102500: n 211 M0 0.716 M1 0.995
- coke250_crushed3_standing_multi_20261210-110256: n 142 M0 0.704 M1 0.915

## item·pose (rev box_only)
- item: M0 0.757 / M1 0.979
- pose: M0 0.725 / M1 0.812

## crushed1 val 49 (모든 모델, 보고만)
- rev_type_box_only: M0 0.673, M1 1.0, M3 1.0, M2_chocoemong190_choco_crushed2 1.0, M2c_chocoemong190_choco_crushed2 1.0, M2p_chocoemong190_choco_crushed2 1.0, M2_coke250_crushed2 1.0, M2c_coke250_crushed2 1.0, M2p_coke250_crushed2 0.996, M2_coke250_crushed3 1.0, M2c_coke250_crushed3 1.0, M2p_coke250_crushed3 0.996
- rev_type_main: M0 0.755, M1 1.0, M3 1.0, M2_chocoemong190_choco_crushed2 1.0, M2c_chocoemong190_choco_crushed2 1.0, M2p_chocoemong190_choco_crushed2 1.0, M2_coke250_crushed2 1.0, M2c_coke250_crushed2 1.0, M2p_coke250_crushed2 1.0, M2_coke250_crushed3 1.0, M2c_coke250_crushed3 1.0, M2p_coke250_crushed3 1.0

## 실물 LOFO(type)
- rev: mean {'M0': 1.0, 'M1': 0.992, 'M3': 0.991} drop_M1 0.008 drop_M3 0.009 flag []
- auto: mean {'M0': 0.998, 'M1': 0.992, 'M3': 0.994} drop_M1 0.006 drop_M3 0.004 flag []

