# CRUSHED-360-01 — prereg v2 + 시험 보고 (실행 전 확인 요청) (2026-12-09 밤, Claude)

Lv3 CRUSHED-360-01 조건부 승인(S1~S6)의 확인 지점 "prereg v2+변환 시험은 실행 전에"에 따른 보고다.
**변환·합성 특징·E0′·freeze·extract·eval은 모두 0회다.** 만든 것은 prereg 파일 하나와 시험 기록이다.

## 1. 만든 것
| 파일 | SHA | 내용 |
|---|---|---|
| `lessons/13-react/crushed_eval_v2_360.py` | 2d0d572c | 360 평가 도구(새 파일). crushed_eval_v1은 byte 그대로 |
| `lessons/13-react/tests/test_crushed_eval_v2_360.py` | 3515e0d5 | 가짜 자료 시험 33개, **ALL PASS** (`python3`로 실행) |
| `artifacts/crushed_eval_v2_360/prereg_v2.json` | **a6eabbd7** | 사전 고정(S1) |
| `artifacts/crushed_eval_v2_360/test_crushed_eval_v2_360_3515e0d5.log` | — | 시험 출력 |
| `lessons/13-react/tests/test_crushed_convert_360.py` | (변경 없음) | 변환 도구 d7b7fcf6 시험 15개, 오늘 다시 실행해 **ALL PASS** |

## 2. 조건별 반영
- **S1(사전 고정):** prereg_v2.json에 다음 SHA를 적었다.
  - 이 도구 코드.
  - 의존 6개: crushed_eval_v1 809b5064, orbit_ridge_v2_360 02be0459, orbit_box_head_v1_360 4ddefe57, orbit_convert_360 47af17a5, crushed_convert_360 d7b7fcf6, crushed_e3_split_v1 76da3b7e.
  - 입력 6개: 실물 360 색인 e782558c, 실물 360 특징 30f11e3e, 합성 labels 50ddd743, 찌그러짐 색인 ff56d779, 12-09 마스크 cfd88932, E3 분할 5a374255.
  - 모든 모드가 코드와 의존 6개 SHA를 prereg와 대조한다. 하나라도 다르면 거부한다.
  - 변환·합성 특징·freeze 출력이나 찌그러짐 모델 출력(v1·v2)이 하나라도 있으면 새 prereg를 거부한다.
  - **기준은 v1과 같다.** 판정 함수와 기준값을 복사하지 않고 crushed_eval_v1에서 import한다: c4, decide, e2_core, box_table, ridge·알파, 가중, b′ 표본, crop2. 기준값은 .95 / +.05 / −.02 / +.03, 주 조건은 (rev, box_only)다.
  - **순서를 코드가 강제한다.** freeze 전에는 extract_crushed를 거부한다(시험 통과). 480 E0 파일(prereg_v1·556a1c82·99dc67ab·c1317f3c)은 SHA만 기록하고 읽지 않는다.
- **S2(변환):** crushed_convert_360(OC import) 시험 15개가 통과했다. 시험 항목은 공장값 차이, 마스크, 상자·target_uv, 원본 SHA 불변, 두 번째 실행 거부다.
  - 합성 360은 같은 식을 메모리에서 적용한다. `syn360`은 OC.conv_rgb 결과와 화소가 같다(시험).
  - 합성 상자는 OC.box를 쓴다. 합성 행은 v1과 같은 8,726행이고 순서도 같다(visible_px ≥ 1,500은 480 기준).
  - `convert` 모드는 CC.run()을 1회 부르고 CONVERT.json 결과를 기록한다.
- **S3(마스크·M4):** 360 마스크는 변환 때 새 파일로 만든다. M4는 convert 결과(m4_360)로 다시 계산한다.
- **S4(E3 분할):** 5a374255를 그대로 쓴다. 각도는 원본 frames.jsonl의 lap_rad로 잰다. 라벨 장 수가 분할 파일과 같은지 시험했다(통과).
  | 품목 | train | val | gap |
  |---|---|---|---|
  | 캔 찌그러짐 눕힘 | 168 | 19 | 14 |
  | 초코 찌그러짐 눕힘 | 169 | 21 | 14 |
  | 초코 찌그러짐 세움 | 99 | 9 | 8 |
- **S5(보고 항목):** results.json에 다음을 넣는다.
  - 회색 띠 crop 수.
  - `real_640x360_validation_frames=0`.
  - M5(찌그러짐+그리퍼 열림 혼동).
  - `shapes_per_item=1`.
  - 한계 문구 5줄 추가.
- **S6(자원):** 실행 명령마다 `systemd-run --user --scope -p MemoryMax=4G`를 붙인다. 한 프로세스로 돈다.
  - GPU 검사: Isaac만 보던 v1과 달리 ollama·python도 정지 대상이다. rustdesk는 통과한다.
  - 디스크: 쓰고 나서 10 GiB가 안 남으면 정지한다.
  - 출력은 새 폴더 `artifacts/crushed_eval_v2_360`에만 쓴다.

## 3. 새로 잰 숫자 — crop 시야 차이 (판단 요청 2)
| 자료(360 화소) | 회색 띠에 닿는 crop | crop이 바닥 160 px에 걸림 |
|---|---|---|
| 실물 학습 12바퀴(rev) | 64/3479 (1.8 %) | 7.1 % |
| 찌그러짐 521장(rev) | 41/521 (7.9 %) | **42.4 %** |
| 합성 8,726 | 2511/8726 (**28.8 %**) | 61.7 % |
- 찌그러진 물체(특히 납작한 캔)는 화면에서 작다. 그래서 crop의 절반 가까이가 바닥 160 px에 걸리고, 학습 crop보다 주변 바닥을 더 많이 담는다.
- 합성은 물체가 더 작아서 회색 띠 비율이 더 높다.
- 이것은 Lv3 판단 3(160 px 화소 그대로)의 결과다. **Claude 권장: 그대로 둔다.**
  - 실물 360 특징(C4 30f11e3e)이 160 px로 뽑혀 있다. 바꾸면 실물 특징을 다시 뽑아야 하고 C4와도 달라진다.
  - 대신 E1·E2 보고에 이 표를 "crop 시야 차이(혼동 요인)"로 함께 적는다.

## 4. Lv3 확인이 필요한 추가 결정
1. **상자 머리 360 freeze용 실물 patch 특징을 새로 뽑는다.**
   - C4의 patch_feats.npy(f049a728, 5.1 GiB)는 12-09 사용자 허락으로 지웠다.
   - 같은 절차(BH360.prep, 16장 묶음)로 `crushed_eval_v2_360/real_patch_feats.npy`를 만든다. C4 SHA와 같은지는 **기록만 하고 조건으로 두지 않는다**.
   - 디스크는 지금 21 GiB 남았고, 쓰고 나면 약 15 GiB다. freeze 뒤 이 파일을 지울지는 사용자에게 묻는다.
2. **E1에 E3 검증 장(val 49장) 부분 점수를 함께 기록한다.** 고정(찌그러짐 넣기 전) 모델의 점수로, E3 "넣기 전" 숫자다. 고정 모델은 val을 이 1회만 읽는다.
3. GPU 정지 대상을 ollama·python까지 넓혔다(S6 "GPU 동시 금지").
4. prereg 파일 이름은 Lv3 용어에 맞춰 `prereg_v2.json`부터 시작한다.

## 5. 승인 뒤 실행(각 1회, 이 순서)
```
P=lessons/13-react/crushed_eval_v2_360.py; M="systemd-run --user --scope -p MemoryMax=4G --"
$M python3 $P convert
$M env HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python $P extract_synth     # GPU 약 10분
$M ~/IsaacLab/.venv/bin/python $P e0ref
$M env HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python $P freeze            # GPU 약 3~5분, 5.1 GiB 씀
$M env HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python $P extract_crushed   # GPU 약 1분
$M ~/IsaacLab/.venv/bin/python $P eval
```
- E0′(e0ref) 뒤와 freeze 뒤에 SHA를 기록한다. E1·E2는 보고만 한다.
- 중간에 실패하면 고치지 않고 멈추고 보고한다(코드를 고치면 prereg 대조에서 거부된다).

## 6. 판단 요청
1. prereg v2(a6eabbd7)와 시험(33 + 15 PASS)을 승인하는지, 5의 실행을 허락하는지.
2. 3의 crop 시야 차이: 160 px 유지(권장)와 보고 표기로 충분한지.
3. 4의 1~4.
