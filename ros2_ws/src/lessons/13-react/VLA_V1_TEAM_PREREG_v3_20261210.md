# VLA-V1-TEAM prereg v3 (12-10 밤 늦게) — MODE-SPLIT-01 반영판

> v2 초안(`VLA_V1_TEAM_PREREG_DRAFT_v2_20261210.md`)을 대체한다. v1(0a07bf33, Lv3 범위 승인)·v2는 원문 보존.
> 근거: Lv3 MODE-SPLIT-01 승인(`MODE_SPLIT_DESIGN_20261210.md` 8fdeecc2). 코드 `lessons/13-react/vla_v1_team.py`, 시험 `tests/test_vla_v1_team.py`.
> 모델은 지금 방식 유지(사용자 "네 추천대로"): SmolVLM2-500M-Video-Instruct(rev 4cde9d20) 고정 특징 + ridge 머리. SmolVLA 아님.

## 0. v2에서 바뀐 것 (모두 모델 결과를 보기 전, 자료 구조만 보고 정함)
| # | v2 | v3 | 이유 |
|---|---|---|---|
| 1 | 단계 4개(search·approach·bin_search·carry) | **drive 추가**(수거함 쪽 길 주행) | MODE-SPLIT §2·§5 |
| 2 | 입력에 경로 정보 없음(teacher는 평가만) | **경로 입력 13칸**(carry·drive만, 나머지 0): 다음 경유점 3개 × (있음, 거리, sin 방위, cos 방위) + 남은 길 | MODE-SPLIT §4: Nav2 경로는 실행 때 계산이 주는 값이라 입력이 된다. 물품 쪽 목표(approach 방위·거리)는 실행 때 VLA가 모르는 값이라 여전히 입력 아님 |
| 3 | 라벨 = cmd(모든 단계) | **search·bin_search는 다음 장까지 odom 차분**, 나머지는 cmd | 찾기 교사는 짧게 돌고 멈춘 뒤 장을 남겨 기록 장의 cmd가 0이다. 실제 3회차 찾기 장 27개 중 cmd wz 0이 27, 그 사이 odom 회전 있는 것 18(시험 `real_read_only`) |
| 4 | 10장 묶음 안 이웃 간격 > 1.0 s면 **묶음 버림** | 간격 > **1.5 s**면 그 앞은 **끊고**, 끊긴 뒤 첫 장으로 앞 칸을 **채움**(채운 비율 입력 1칸) | 찾기 장 간격이 1.0~1.05 s라 v2 규칙이면 찾기 묶음이 거의 다 버려지고, approach는 확인 10장(GATHER, 7.3 s 공백) 바로 뒤에 시작해 첫 9장이 모두 버려진다 |
| 5 | 교사 하나 가정 | 단계마다 **(교사 종류, 속도 배율) 묶음** 중 끝까지 간 회차가 가장 많은 묶음 하나만 학습(같으면 nav2_rpp, 그다음 speed 큰 쪽). 모든 묶음 수 보고 | SPEED-X2(20:33 Pi 설치) 전 회차는 speed 1, 뒤는 2 — 교사 속도가 다르다. carry·drive 교사는 실물 Nav2 전엔 search_spin 되짚기, 뒤엔 Nav2 RPP |
| 6 | b2 "교사 규칙 근사"(말로만) | b2 = 교사 필드(방위·거리·남은 길·있음) ridge(α 1). 교사 필드가 없는 찾기 단계는 b2 = b1 | approach에선 실행 때 모르는 값을 쓰는 유리한 기준선. carry·drive에선 같은 정보가 입력에도 있음 |
| 7 | 원주 5품목 가상 라벨(V0)로 item 보강 | **이 prereg에선 안 씀** | V0 행은 한 장뿐이라 10장 이력·깊이 요약·경로가 없다. 섞으면 입력 분포가 갈라진다. 품목 고르기는 다음 prereg에서 따로(Lv3 Q3) |
| 8 | 자르기 vx [0,.08], wz ±.20 | 단계별 **min(학습 라벨 \|최대\|, Pi 상한 .16/.40)** | SPEED-X2로 교사 상한이 바뀜 |

## 1. 자료
- 원천: PC `artifacts/auto_teach_data/<세션>/ep_*/approach/`(episode.json·frames.jsonl·frames/*.jpg·_depth.png). teach_v 2만, 나머지는 수만.
- 단계: phases 표의 ok·start_i·end_i. 장 2개 미만 단계·실패 단계·속도 모름(기록·argv·시각 셋 다 없음) 회차는 수만 보고.
- 행으로 쓰는 장: 그 단계 장이고 컬러·깊이 나이 ≤ .5 s, 파일 있음. 이력 장은 파일만 있으면 됨.
- 라벨(한 장): §0-3. 청크 N=5 = 장 i..i+4의 (vx, wz, phase_done), 단계 끝을 넘으면 (0, 0, True).
- 장마다 깊이 요약: 깊이(mm) 8열×6행 칸의 유효 값 중앙값(m), 없으면 0. 640×480 자료는 4:3 화면 그대로 칸을 나눔(360 원천이 생기면 16:9 — 원천별 수 보고).
- 컬러는 640×480이면 BOX .75 축소 + 회색(114) 띠로 640×360(orbit_convert_360 규칙), 640×360은 그대로.
- **기록 형식 보강 요청(「VLA 261210 1」 search_spin, 다음 수정 때):** episode.json에 `speed`, carry 단계 표에 `teacher_kind`·`route_odom`(경유점 목록). 없으면 코드가 지금처럼 argv·시각·현재 경유점 하나로 정하고 그 사실을 수로 보고한다.

## 2. 분할·모델·판정 (v1·v2와 같은 틀)
- 회차 단위. item별 회차 시각 순 마지막 20 %(올림)가 holdout — 모든 단계에 같은 회차. holdout은 1회만 본다.
- 최소 자료(단계별, 고른 묶음 안): 끝까지 간 회차 ≥ 20 그리고 holdout ≥ 4. 못 채운 단계는 fit 안 함("자료 부족").
- 입력 397 = 이력 10장 × PCA32(학습 행이 쓰는 장으로만 맞춤) + 깊이 48 + 관절 5(논리각 4 + 그리퍼) + item 5 + phase 5 + 경로 13 + 채운 비율 1. Pi 카메라 칸 없음(present=false).
- 출력 15 = 청크 5 × (vx, wz, done). 단계마다 따로 ridge, α는 출력마다 학습 안 회차 5겹 CV. done = 점수 > .5.
- 기준선: b1 단계별 학습 평균 상수, b2 §0-6.
- 지표(holdout, 1단계가 주 지표, 2~5단계는 보고만): vx MAE, |Δwz| p90, wz 부호 일치(|교사 wz| > .02), done(회차마다 첫 done 예측 장 − 실제 끝 장, |차| ≤ 1 비율·일찍 끝낸 회차·끝내 안 낸 회차).
- 판정: 출력마다 b1·b2 중 나은 쪽보다 10 % 이상 좋으면 "기준선보다 낫다"(비율 지표는 틀린 비율로 비교). 전부 적는다.
- 안전 참고(판정 안 씀): holdout 장 중 라이다 앞 ±20° 최소 < .30 m인데 예측 vx > 0인 장 수, 같은 조건의 교사 수.
- 결과 문구는 '교사(search_spin 계산) 모방 정도'만.

## 3. 실행 순서 (각각 따로 Lv3)
1. 지금: 코드·가짜 시험(59 통과)·`status`(자료 수만 셈, 파일 안 씀). prereg 모드는 이 문서 승인 뒤 1회.
2. 자료가 한 단계라도 최소 조건을 채우면 labels → extract(GPU, YOLO 학습·평가 끝난 뒤, 다른 GPU 작업 없을 때) → fit 각 1회 → 보고.
3. 그림자 실물 ≥ 30회(search_spin이 움직이고 VLA는 예측만 기록, `ShadowRecorder` 발행 0) → 실행 단계 요청(PC 실행기 → Pi /robot_task twist, base_motion_gate 경유, 넘겨받는 쪽이 시작 조건 다시 확인 — MODE-SPLIT §2).
- 지금 자료(12-10 밤): search 3·approach 3·bin_search 3·carry 2·drive 0 회차(모두 speed 1) → 어느 단계도 fit 못 함. SPEED-X2 뒤 회차는 speed 2 묶음으로 따로 쌓인다.

## 4. 기준 변경 규칙 (v1 §0 그대로)
결과 뒤에 기준을 바꾸면 "결과 뒤 변경 + 이유"로 적고 원래 기준 결과도 함께 보고한다. 사실과 다른 문구는 쓰지 않는다.
