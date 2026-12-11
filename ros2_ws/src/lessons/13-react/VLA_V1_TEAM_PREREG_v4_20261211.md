# VLA-V1-TEAM prereg v4 (12-11 오후) — v3 + 변경 두 줄

> v3(`VLA_V1_TEAM_PREREG_v3_20261210.md`, prereg.json d18272e2, 코드 `vla_v1_team.py` 53dff022)를 바탕으로 한다. v3 본문은 그대로 유효하고 원문 보존한다(SHA를 v4 prereg.json에 고정).
> 코드 `lessons/13-react/vla_v1_team_v4.py`, 시험 `tests/test_vla_v1_team_v4.py`, 출력 `artifacts/vla_v1_team_v4`(새 폴더). v3 파일·폴더는 손대지 않는다.
> 고정 시점: 사용자가 30회차를 모으기 **전**(Lv3 VLA-EXPLORE-01 조건).

## 0. v3에서 바뀐 것 (이것뿐)
| # | v3 | v4 | 이유·시점 |
|---|---|---|---|
| ① | 잡기 성공 여부와 상관없이 단계별 끝까지 간 회차 사용 | **episode.json `success`가 true인 회차만** 사용. 나머지는 사유 'success not true'로 수만 보고 | 사용자 결정(12-11) "된거만 갖고 학습해봐". 30회차 수집 결과를 보기 전에 정함 |
| ② | `better()`가 모델 = 기준선일 때 비율 1.0/1.0·MAE 0/0에서 참 | **모델 = 기준선이면 false('같음')** | **EXPLORE 결과 보고 중 발견한 better() 동률 결함 수정(코드 결함).** VLA-EXPLORE-01 wz 부호 1.0/1.0이 'better: true'로 나와 발견. Lv3 12-11 (나) 결정. 30회차 수집 전 고정이라 그 수집 결과를 보고 바꾼 것이 아님 |

- 그 밖의 상수(MIN_EP 20·MIN_HOLD 4·HOLD_FRAC .2·HIST 10·CHUNK 5·PCA 32·α 후보·CV 5겹·BETTER .10·자르기·GAP 1.5 s·AGE .5 s 등)·단계·라벨·입력·기준선·지표·holdout 규칙은 v3 그대로다.
- 속도는 거르지 않는다(v3처럼 단계마다 회차 많은 (교사 종류, 속도) 묶음 하나). EXPLORE의 SPEED_ONLY 2.0은 탐색판에만 있었다.

## 1. 탐색 결과와의 관계 (Lv3 조건)
- VLA-EXPLORE-01(`artifacts/vla_v1_team_explore_20261211/RESULTS.md` 4df4adb2)은 탐색용이고 판단 근거가 아니다.
- 그 검증 2회차(123356 ep_002·003) 수치를 v4 판단에 쓰지 않았다. ①은 사용자 결정, ②는 수치가 아니라 판정 코드의 동률 처리 결함이다.
- 30회차 holdout은 이번 7회와 겹쳐도 된다(Lv3). 실제로는 holdout이 품목별 시각 순 마지막 20 %라 새 회차 쪽이 된다.
- v3 결과를 다시 쓰는 일이 있으면 동률 'better: true'는 '같음'으로 읽는다.

## 2. 실행 순서 (v3 §3과 같은 틀)
1. 지금: 코드·가짜 시험·`status`(파일 안 씀) → Lv3 → 승인 뒤 `prereg` 모드 1회(artifacts/vla_v1_team_v4/prereg.json) = 고정.
2. 사용자가 30회차를 모으면(AUTO_TEACH 명령서 §4 `--episodes 30`) `status` → 단계 하나라도 최소 조건을 채우면 labels → extract(GPU 혼자일 때) → fit 각 1회 → Lv3·사용자 보고.
3. 각 명령은 `systemd-run --user --scope -q -p MemoryMax=4G -- …`로 감싼다. 다운로드 0.

## 3. 기준 변경 규칙 (v3 §4 그대로)
결과 뒤에 기준을 바꾸면 "결과 뒤 변경 + 이유"로 적고 원래 기준 결과도 함께 보고한다. 사실과 다른 문구는 쓰지 않는다.
