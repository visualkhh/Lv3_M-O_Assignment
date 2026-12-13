# VLA-GRASP-V6 prereg (12-12) — 잡기(precise) 장면만 교사 모방

사용자 12-12: "잡기에만 학습 쓰면되지. 그럼 19회나 20회나 그게그거니까 진행해봐. 혹시 지금 하고 나중에 추가학습할수없는거야? 그럼하지말고"
→ 추가 학습 가능(백본 고정·머리 ridge, 자료 늘면 새 폴더로 다시 맞춤) → 진행.

## 범위
- v5(vla_v1_team_v5.py, prereg 6f6b41b4)는 그대로. v5는 MODE-SPLIT대로 precise를 배우지 않는다. v6은 precise만 따로 배우는 **별도 오프라인 시험**이다.
- 로봇 명령 0, Pi 변경 0, 운영 경로 연결 0. 결과는 '교사(search_spin 계산) 모방이 되는가'만 말하고 실물 잡기 근거가 아니다.

## 자료(status 12-12, labels 전)
- artifacts/auto_teach_data/*/ep_*/approach*/ 중 episode.json success true + phases precise ok: **29회차**
  - standing|normal 20(자동 교사 12-11 낮 12 + --bin run_1210 5·run_1211 3), standing|j1_place 8(230059 1~8), lying|normal 1
- 이 PC 로봇 r23만(영점 v5 robot_roots 규칙).
- J1 놓기 회차는 놓은 각도 ±25° 때문에 잡는 팔 j1 목표가 0이 아님 → 잡기 학습에서 다양성에 쓰임(사용자 "잡기에만").

## 잡기 경계(Lv3 GRASP-V6-01 Q2)
- 회차 precise 구간에 J1 놓기 장이 섞이면 뺀다(두 규칙 중 이른 쪽): 놓기 표시(라벨 '놓'·stage j1_put)가 있으면 그 직전 장까지, 그리고 '5/들기' 뒤 j1 목표가 들기 목표와 .001 넘게 바뀌거나 다른 라벨이 오기 직전 장까지(들기 포함). 이력도 그 경계 안 장만.
- 실제 자료 확인(12-12): 29회차 모두 precise 구간이 '5/들기'에서 끝나고(기록 마지막 장 = end_i) 놓기 표시 0 → 잘리는 장 0 예상(label_summary grasp_cut에 기록).
- J1 회차 j1 목표 +.10~+.23·−.30은 놓기가 아니라 **잡는 방향**(앞 회차가 ±25°로 놓은 콜라를 직진으로 다시 다가가 잡음, '3/물품 위'부터 들기까지 같은 j1). 보통 회차도 잡는 j1 목표 −.031~+.025로 0이 아님 → "보통 회차 j1 목표 0" 시험 대신 "들기 j1 = 물품 위 j1·놓기 표시 0" 시험(G16).
- j1_mode 입력 칸은 남김. 보통/J1 구분 결과는 기술 통계만.

## 라벨·입력
- 장마다 청크 5장 × (vx, wz, 팔 목표 j1..j4 논리각 = arm_goal.arm, phase_done). 그리퍼는 닫기 명령이 frames에 라벨로 없어 배우지 않음.
- 입력 377 = 이력 10장 × SmolVLM2(4cde9d20) 이미지 특징 PCA32 + 깊이 8×6 + 현재 관절 5 + 세움/누움 2 + J1 모드 1 + 채움 비율 1.
- 컬러·깊이 나이 > .5 s 장은 행으로 안 씀(v5 frame_ok 그대로), 이력 규칙 v5 history 그대로.

## holdout(labels 때 1회 고정)
- 칸 = 세움/누움 | 보통/J1. 칸마다 t_start 순 마지막 20 %(올림), 칸 회차 < 2면 holdout 없음.
- 지금 기준: standing|normal 4(154648 ep2·3·5·6), standing|j1_place 2(230059 ep7·8), lying 0 → **6회차**.
- 최소 조건: 회차 ≥ 20, holdout ≥ 4(v5와 같음). 못 채우면 fit 안 함.

## 기준선·지표·판정(holdout 1회)
- b1 학습 평균, b2 지금 팔 목표 그대로·바퀴 멈춤, b3 교사 필드(방위·거리) ridge α 1.
- 지표: step1 팔 목표 MAE(rad, 4관절 평균), '물품 위' 목표 오차(열기 장 청크 안 stage3 칸 예측 vs 실제), step1 vx MAE.
- 판정: 각 지표가 기준선 중 나은 쪽보다 10 % 이상 낮으면 '낫다'(동률 false). done·칸별 값은 기술 통계(판정 아님).
- b3는 search_spin이 잰 방위·거리 = 계산이 쓰는 정보 그 자체라 강한 기준선. 모델이 b3를 못 넘으면 "이미지만으로 계산을 대신 못 함"으로 보고.

## 추가 학습 규칙
- 자료가 늘면 OUT_TAG(예 `_b`)로 새 폴더에 prereg→labels→extract→fit 다시. 이번 holdout.json 회차는 다음 판에서도 holdout(labels가 자동으로 합침).
- 결과를 본 뒤 상수·지표를 바꾸면 새 판으로 고정하고 그렇다고 기록한다.

## 결과 문구 고정(Lv3)
- holdout 6/29회차. 일부(230059 ep7·8, 154648 ep2·3·5·6)는 학습 회차와 같은 실행·같은 물품·같은 장소 → 일반화 근거로 약함.
- '계산(search_spin precise) 모방이 되는가'만 말함, 실물 잡기 근거 아님.

## 실행(각 1회, MemoryMax 4G)
status → prereg → labels → extract(GPU, 다른 GPU 작업 없을 때) → fit. 시험 test_vla_grasp_v6.py 16 PASS.
