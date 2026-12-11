# 정정 — run1 축소 진단(scale_0.7 / 0.5 / 0.3) 무효 (2026-12-08, Lv3 L3-54 Q4 승인)

report.json의 `diagnostics.scale_*` 결과는 **무효**다. 계산되지 않았다.
- 원인: 배치 오차 결과를 ±10 mm·±10° 값(placements() 27조합)에서만 계산해 plan.json에 저장했다. 축소 진단은 ±7·±5·±3 값으로 이 자료를 걸렀으므로 일치하는 배치가 명목(0,0,0)뿐이었다.
- 그 결과 scale_*의 pass_ 값(전부 False)은 전류·패드 겹침 실패만 반영하며, 축소 배치 오차에 대한 기하 판정이 아니다.
- 유효한 진단: `axis_r_only` / `axis_lat_only` / `axis_yaw_only`(±10 값 그대로, 나머지 축 0).
- report.json·plan.json은 SHA를 기록했으므로 고치지 않는다. 축소 오차가 필요하면 새 폴더·새 prereg로 그 값을 직접 계산한다(L3-54 Q3: Q2(b′) 결과 전에는 만들지 않음).
