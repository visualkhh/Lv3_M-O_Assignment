# 온창범 모델 결과 모음 (이슈 #6 벤치마크용)

[05_vla_benchmark.md](../../05_vla_benchmark.md) §2-2 · §2-4에 쓴 숫자의 원본 위치다. 숫자는 각 RESULTS 파일에서 그대로 옮겼다. 2026-12-13 온창범 정리.

- 근거 종류: **오프라인** = 실물 기록으로 PC에서 계산, **실물** = 로봇이 실제로 움직인 결과. 아래 VLA는 모두 오프라인이고 실물 shadow · 실행은 0회다.
- 교사 · 라벨은 `search_spin` 계산값이다. "교사를 얼마나 따라 하나"이지 실제 성공률이 아니다.
- 경로는 저장소 루트 기준이다. `SRC` = `ros2_ws/src`, `L` = `ros2_ws/src/lessons/13-react`.

## VLA

| 판 | 날짜 | 코드 (SHA256 앞 8자리) | 사전 등록 | 결과 | 한 줄 |
|---|---|---|---|---|---|
| V0 다가가기 + 그리퍼 | 12-10 | `L/vla_v0_approach.py` ad61053b | `SRC/artifacts/vla_v0/prereg.json` | [`SRC/artifacts/vla_v0/RESULTS.md`](../../../ros2_ws/src/artifacts/vla_v0/RESULTS.md) | wz 방향만 근거, vx · 그리퍼 폭은 기준선 수준 |
| 탐색판 | 12-11 | `L/vla_v1_team_explore.py` 6e96946d | `SRC/artifacts/vla_v1_team_explore_20261211/prereg.json` | [`RESULTS.md`](../../../ros2_ws/src/artifacts/vla_v1_team_explore_20261211/RESULTS.md) | 사전 기준 최소 회차 미달, 탐색용 |
| 잡기 v6 | 12-12 | `L/vla_grasp_v6.py` 1421aeee, 시험 `L/test_vla_grasp_v6.py` 6ef90d4e | `SRC/artifacts/vla_grasp_v6/prereg.json`, 문서 `L/VLA_GRASP_V6_PREREG_20261212.md` | [`RESULTS.md`](../../../ros2_ws/src/artifacts/vla_grasp_v6/RESULTS.md) | 세 지표 모두 기준선 못 넘음 |
| 잡기 v7 | 12-13 | `L/vla_grasp_v7.py` 3e774879, 시험 `L/test_vla_grasp_v7.py` | `SRC/artifacts/vla_grasp_v7/prereg.json`, 문서 `L/VLA_GRASP_V7_PREREG_20261213.md` | [`RESULTS.md`](../../../ros2_ws/src/artifacts/vla_grasp_v7/RESULTS.md) | 위치 p90 .061 m, 사전 기준 .010 m 불합격 |
| v5 | 12-13 | `L/vla_v1_team_v5.py` b2f2b1fe | `SRC/artifacts/vla_v1_team_v5/prereg.json`(6f6b41b4) | [`RESULTS.md`](../../../ros2_ws/src/artifacts/vla_v1_team_v5/RESULTS.md)(4d38a063), `results.json`(4417b481) | 찾기 · 큰 접근 기준선 못 넘음, 수거함 찾기 · 운반 자료 부족 → **학습 시도 멈춤**(12-13 사용자 결정) |
| v4 | 12-11 | — | `SRC/artifacts/vla_v1_team_v4/prereg.json` | — | 사전 등록만, v5로 대체 |

- 특징 · 라벨 · 예측 파일(`feats.npy`, `labels.jsonl`, `frames.jsonl` 등)은 크기 때문에 올리지 않았다. 해시는 각 RESULTS.md에 있다.
- v6 · v7의 holdout은 같은 6회차다. v7은 그 holdout의 두 번째 사용이라 독립 검증이 아니다(RESULTS에 명시).
- v5 holdout 6회차 중 2회차(20261211T230059 ep_007 · ep_008)는 v6 · v7 holdout과 겹친다. v5 RESULTS에는 '처음 쓴다'고 적혀 있으나 Lv3 확인으로 정정한다(독립 검증 아님).
- 다섯 판 모두 기준선 또는 계산을 넘지 못해 2026-12-13 학습 시도를 멈췄다(사용자 결정). 로봇은 계산 규칙 + YOLO 확인 + LLM 명령으로 움직인다.

## VLA 아닌 모델 (참고)

| 모델 | 근거 종류 | 결과 파일 |
|---|---|---|
| YOLO-ITEM-01 (`yolo11n`) | 실물 사진 오프라인 평가 1회 | `SRC/artifacts/yolo_item_v1/RESULTS.md` |
| 원주 인식 기준선 v2 | 실물 원주 사진 오프라인 | `SRC/artifacts/orbit_train_v1/ridge_v2/RESULTS.md` |
| 찌그러짐 판정 M0 · M1 | 실물 찌그러짐 사진 오프라인 | `SRC/artifacts/crushed_eval_v2_360/RESULTS.md`, `SRC/artifacts/crushed_e3_360/RESULTS.md` |
| LLM 지시 해석 (gemma4:e4b · qwen2.5:1.5b) | PC 오프라인 24건 | `SRC/artifacts/llm_light_v1/20261207_091517/SUMMARY.md` |

## 다시 돌리기

```bash
cd ros2_ws/src/lessons/13-react
python3 test_vla_grasp_v6.py
python3 test_vla_grasp_v7.py
```

- 원래 작업 폴더(자동 교사 원본 있음)에서는 v6 16개 · v7 12개 모두 통과했다.
- 이 저장소만 clone한 상태에서는 순수 함수 시험만 통과하고(v6 G1 ~ G15, v7 V1 ~ V7), 실제 회차를 읽는 시험(v6 G16, v7 V8부터)은 원본이 없어 멈춘다. GPU는 필요 없다.

학습 자체를 다시 하려면 자동 교사 회차 원본(로봇 23 Pi에서 옮긴 `pick_demos`)과 SmolVLM2-500M 가중치가 필요하다. 이 두 가지는 저장소에 없다.
