# YOLO-ITEM-01 결과 (평가 1회)

- 채택: **예** (A1~A6 모두 만족해야 채택, 아니면 사용자 결정대로 M3)
- τ = 0.62 (검증 자료로만, EB 보기 전 고정)
- 자료 나누기: 학습 6682 / 검증 782 (검증 10.5%), EB 222장은 평가 전용
- 라벨 출처: Claude 육안(사용자 검토 아님) — eb_sheets/ 접촉 시트 14장, unsure 제외 2장(EB-480c)

| 기준 | 값 | 통과 |
|---|---|---|
| A1 EB-360 코크 재현율 ≥ .90 (present 15) | 1.000 | True |
| A2 EB-360 top_cut 재현율 ≥ .80 (top_cut 15) | 1.000 | True |
| A3 EB-360 absent 검출 ≤ .05 (absent 44) | 0.000 | True |
| A4 EB-360 다른 클래스 검출 ≤ .05 | 0.000 | True |
| A5 원주·찌그러짐 val 클래스별 재현율 ≥ .90 | coke250 1.000, pokeball_soda220_label 1.000, pokeball_soda220_nolabel 0.977, chocoemong190_choco 1.000, chocoemong190_matcha 1.000 | True |
| A6 PC 추론 ≤ 30 ms | 4.8 ms (p95 5.4) | True |

## EB-480c (480→360 변환, 보고만)
- present 143 · 재현율 0.266 · top_cut — · absent 검출 0.000 · 다른 클래스 0.000
- 라벨별: whole 44장 0.705, top_cut 0장 —, side_cut 99장 0.071
- 단계별: search 4장 1.000, approach 22장 1.000, precise 36장 0.278, carry 58장 0.000, ? 20장 0.100, drop 3장 0.000

## 검증 혼동표 (원주·찌그러짐 val, IoU≥.5)
- chocoemong190_choco → chocoemong190_choco 160
- coke250 → coke250 128
- pokeball_soda220_label → pokeball_soda220_label 59
- pokeball_soda220_nolabel → pokeball_soda220_nolabel 43, 놓침 1
- chocoemong190_matcha → chocoemong190_matcha 91
