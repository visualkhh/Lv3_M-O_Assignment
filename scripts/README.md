# scripts

## calc_metrics.py

회차 CSV에서 발제문 지표를 계산한다.

```bash
python3 scripts/calc_metrics.py docs/tests/rounds_example.csv
```

- 전체 공정(`type=full`) 회차 전부를 분모에 넣는다.
- `result=success` + `autonomous_success=1` + `manual_intervention=0`만 자율 성공으로 센다.
- 단위 시험(`type=unit`)은 전체 공정 성공률에서 제외하고, VLM 유형별 판단 정확도로 따로 집계한다.
- 배치 오차는 성공 회차 기준 평균·최소·최대를 mm로 출력한다.

출력은 JSON과 사람이 읽는 요약 두 가지다. 계산식은 `docs/test-plan.md` §10과 같다.

## test_calc_metrics.py

```bash
python3 -m pytest scripts/test_calc_metrics.py
```
