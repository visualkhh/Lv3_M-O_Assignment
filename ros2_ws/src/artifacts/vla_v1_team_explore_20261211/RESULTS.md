# VLA-EXPLORE-01 결과 — **탐색용·판단 근거 아님** (12-11 오후, 「VLA 261211 2 - 교사학습」)

- 사용자 원문: "된거만 갖고 학습해봐", "시험삼아 돌리고 30회차 모아서 다시 줄게".
- Lv3 승인: VLA-EXPLORE-01(Q1 속도 2.0만, Q2 (a) 원본 holdout 규칙, Q3 각 1회).
- prereg v3 최소(20+4)에 못 미친다. 오프라인 교사(search_spin 계산) 모방만이고, 실제 VLA 주행 결과가 아니다.
- 코드 `lessons/13-react/vla_v1_team_explore.py` 6e96946d(원본 53dff022과 다른 점: 새 폴더, MIN 3·1, success true만, 속도 2.0만, 문구).
- 실행: prereg → labels → extract(GPU 계산 작업 0·Ollama 적재 모델 0 확인 뒤, 11 s, 최대 1333 MiB, 다운로드 0) → fit, 각 1회·모두 종료 0, systemd-run MemoryMax=4G.

## 자료
- 7회차(속도 2.0, 잡기 성공, coke250 세움): run_1210/ep_222416, run_1211/ep_093356·094234·094956, 20261211T123356/ep_001~003.
- 123356 ep_004·005(바퀴가 어댑터 선을 밟은 회차)는 success false라 빠졌다.
- route_changes가 있는 회차 **0**, 장 **0**.
- 검증으로 뗀 것: 회차 **2/7(28.6 %)** = 123356 ep_002·003.
  - 행: search 18/93(19.4 %), approach 30/123(24.4 %). 평가한 두 단계 합 48/216(22.2 %).
- bin_search(4회차·54행)·carry(3회차·165행)는 검증 회차가 0이라 **fit하지 않았다**(MIN_HOLD 1). drive 자료 없음.
- 라벨 점검(cmd vs odom 중앙값 차): approach |Δvx| .0017·|Δwz| .021, search·bin_search 0(odom 라벨).

## step1 결과(검증 2회차)
| 단계 | 지표 | 모델 | b1 평균 | b2 교사 필드 | 10 % 이상 나음 |
|---|---|---|---|---|---|
| search | vx MAE | .0067 | .0086 | .0086(b2 안 씀=b1) | 예(22 %) |
| search | \|Δwz\| p90 | .231 | .219 | .219 | 아니오(더 나쁨) |
| search | wz 부호(10행) | 1.0 | 1.0 | 1.0 | 같음 ※ |
| search | done ±1 | 0(2회 모두 안 냄) | 0 | 0 | 아니오 |
| approach | vx MAE | .0309 | .0442 | .0334 | 아니오(b2 대비 7.5 %) |
| approach | \|Δwz\| p90 | .155 | .158 | .188 | 아니오 |
| approach | wz 부호(12행) | 1.0 | 1.0 | 1.0 | 같음 ※ |
| approach | done ±1 | 0(2회 모두 안 냄) | 0 | **1.0** | 아니오 |

- ※ 코드의 `better()`는 비율 지표에서 모델·기준선이 둘 다 1.0이면 `(1−1) ≤ .9×(1−1)`이 참이라 `better: true`를 낸다. 실제로는 **같음**이다. v3 코드(53dff022)에도 같은 경계 특성이 있다(Lv3 판단 요청).
- 모델 done은 두 단계 모두 끝 장을 한 번도 내지 않았다(.5 문턱, 끝 장 라벨이 드묾). approach는 거리 입력을 쓰는 b2가 2회 모두 ±1 안에 맞혔다.
- 청크 2~5단계 approach: 모델 |Δwz| p90이 step3 .046·step4 .028로 b1·b2보다 낮다. vx는 b2가 낮다. 2회차라 참고만 된다.
- 안전 참고: 검증 행 중 라이다 앞 ±20° < .30 m인 행 0(모델·교사 vx>0 모두 0).

## 결과 파일 SHA256(앞 8자리)
prereg.json f91e82c5 · labels.jsonl 71442534 · frames.jsonl 2dd631d5 · label_summary.json e2f5b272 · feats.npy 0c91eb02 · extract.json f181ca49 · results.json acbaeadd · holdout_preds.npz 647760c9

## 이 결과로 하지 않는 것
- prereg v4 상수를 바꾸지 않는다('v3 + 성공 회차만' 한 가지). 바꾸면 '결과 뒤 변경'으로 기록한다(Lv3).
- 이번 검증 2회의 수치를 v4 판단에 쓰지 않는다(Lv3).

## Lv3 판단(12-11, better() 동률)
- (나) 채택: prereg v4에 'EXPLORE 결과 보고 중 발견한 better() 동률 결함 수정(코드 결함)'을 ①성공 회차만과 함께 넣는다(30회차 수집 전 고정).
- 이 결과 파일(results.json)과 v3 코드 결과를 다시 쓰는 일이 있으면, 모델 = 기준선인 'better: true'는 **'같음'으로 읽는다**.
