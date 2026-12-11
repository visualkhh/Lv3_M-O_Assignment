# J1-ENTRY-01 — 누운 물품 J1 자리 직선 진입·search_spin 연결 (「VLA 261211 3」, 2026-12-11)

Lv3 J1-DIAG-01 조건부 승인(구현)의 후속. 「VLA 261210 3」 초안 e1046224의 설계 결함(J1 자리 차체–물품 .2055 m는 지금 go_spot으로 못 감)을
두 단계 진입으로 고치고 search_spin 17a65a71(ROAM (a), 지금 Pi·공유 pi/ 판)에 `--lying-j1`(기본 꺼짐)로 연결했다. **실물 0, Pi 0, 공유 pi/ 0.**

## 1. 파일(전부 artifacts/lying_j1_v1, 공유 경로 밖)
| 파일 | SHA | 내용 |
|---|---|---|
| lying_j1.py | 1f1b716b | 계획기·진입 제어(ROS 모름). 초안 e1046224 대체 |
| merged/search_spin.py | c3a7fe1b | 17a65a71 + patch_j1(diff 17a65a71_to_j1.diff 65f2c80f, ±190줄) |
| patch_j1.py | b7ebf581 | 바꿀 글이 정확히 1번씩 있을 때만 얹음. `patch_j1.py <기준> <출력>`으로 다른 기준(예: 4의 ROAM-SEARCH-02)에 다시 얹기 |
| tests/test_lying_j1.py | ce22a684 | 계획기 가짜 시험 P1~P15(29 PASS) |
| tests/test_lying_j1_hook.py | 32524486 | search_spin pick_lying 연결 가짜 시험 J0~J10(35 PASS) |
| tests_mod/test_lying_hook.py | 62471935 | 공유 시험 사본: 가짜 인자에 `lying_j1=False` 1줄 |
| tests_mod/test_bin_reloc2.py | 1ee20411 | 공유 시험 사본: S6 바뀐 함수 허용 목록에 `pick_lying` 1줄 |
| install_grip_table_to_pi_j1.sh | f1b7c7d0 | f1fd0b1a + lying_j1.py(복사·백업·import 확인·SHA 출력) |
| run_in_copy_tree.sh | fd091a35 | 복사 트리 회귀(공유 경로 안 바꿈) |
| regress_summary.txt | 4271a461 | 63개 전부 exit 0 |

## 2. 설계
**두 단계 진입**(C3 entry_ok와 같은 가정을 실물에서 그대로):
1. J1 자리 후보: 물품 축 연장선 위 joint1(물품 중심에서 X_EQ_GOAL − .012 = .2855), 차체 heading = 축 방향 + θ, 팔 j1 = −θ.
   θ 0, ±5, ±10, ±15 순, 끝은 로봇에서 가까운 쪽 먼저.
2. 서 있는 자리에서 새 라이다(fresh_wait 뒤, LIDAR-CLUSTER 뺀 점, 차체 자신 FOOT+.01 뺌)로 `plan_entry`:
   - 자리 자체: 차체–잰 물품 외곽 ≥ .03, 차체–라이다 ≥ --sweep-margin(.05), 팔(정면 j1 0→−θ 원호·보기·잡기 세 자세 + GRASP_PAD)–라이다 ≥ .05.
   - 진입: 방향 ψ = h + 0, ±5° … ±180°, 길이 L .15/.30/.45/.60(방향마다 가장 짧은 것 하나), 직선 표본 .02 m·자리 회전 3°마다
     차체–물품 .03·차체/팔–라이다 .05·앞 라이다(±20° 3번째) ≥ .33. E(출발점)는 물품 중심에서 ≥ .315(go_spot 직선 규칙).
3. E까지는 **기존 go_spot 규칙 그대로**(본 바닥 길 → 없으면 빈손 직선 .315·.60·쓸기 .03). 바뀐 것은 물품 중심·축을 따로 받고 도착 방향을 ψ로 맞추는 것뿐
   (인자 안 주면 지금과 byte 같은 식 — 기존 O4 시험 그대로 통과).
4. E에서 **새 라이다로 같은 ψ를 다시 확인** → 직진(`drive_entry`): 바퀴는 send(Pi /robot_task)만, 직선 따라가기(앞보기 .10),
   멈춤 = 도착(남은 ≤ .005) / 옆 > .03 / 앞 라이다 < .33 / 30 s / 2 s 정체. 멈추면 들어온 길 역순(회전 h→ψ, 간 만큼 후진 — forward_back 뒤 띠 검사,
   끝까지 못 가면 '못 빠져나옴'으로 그 자리 정지·14).
5. 낮은 장애물 띠(LOWOBS, 켜져 있을 때): 물품 외곽 + .04 안 칸은 물품 자신으로 빼고 남은 칸이 있으면 **정지·그 자리 대기(우회 안 함 — 검사한 직선 밖으로 안 나감)**.
   대기 한도는 WAIT-POLICY 그대로(--guard면 --guard-wait 뒤 Blocked 5, 아니면 무한). 기록은 lowobs(label '누운 물품 J1 자리 직선 진입', detour false).
6. 자리에서 ψ→h 회전 → 팔 정면(j1) → 보기(j1) → 보기 자세로 **새로 잼**(meas_source fresh). 닫는 방향 기준점 = joint1(초안은 차체 중심 — 결함 고침:
   θ 15°에서 5.7° 어긋나 콜라 폭 +.013로 잼).
7. 잡기면 search_spin 집기 목표: 좌우 보정 dy를 j1만큼 돌림, `LJ.contract`(창 .29~.305·|j1| ≤ 25) 밖이면 거부, O2 창·dz는 j1 0 등가 거리(C2의 x)로,
   IK는 진짜 (gx, gy)로(φ .9 고정, IK j1 = 계약 j1 기록). 그 뒤는 지금 O4와 같은 grasp_tail(F4 두 단계 내리기·손가락–바닥 여유).
   못 잡으면(계약 밖·IK 없음·잰 뒤 이동 초과) 팔 보기 → 정면(j1) → 정면(j1 0) 역순 뒤 자리에서 빠져나와 14/8.
8. 잡기 아니면 팔 역순 → 빠져나옴 → 새로 잰 중심·축으로 자리 다시 잡기(RESPOT 1번).

**Lv3 조건 대응**: 기본 꺼짐·--bin과 같이 쓰면 시작 거부·--shape measured --orientation lying 필요(ap.error) / 지금 흐름이 `spot_fail`일 때만 /
RUNLOG `lying_j1`(stage near_t0·theta±N, tries·plan·go·recheck·entry·arrive·meas) / θ마다 fresh / 바퀴가 움직일 때 j1 0(J9·P15 시험) /
팔 시작 자세가 정면이 아니면(B) J1 안 함(C2는 정면에서만 계산).

## 3. Claude 제안값(사용자 결정 아님 — 사용자에게 알림)
THETAS ±5·±10·±15 단계, RESPOT_MAX 1, X_EQ_GOAL .2975(창 가운데), GRASP_PAD .015, ENTRY_CROSS_MAX .03, LOWOBS_ITEM_PAD .04,
**GO_E_SPREAD .10(새)**: E까지 go_spot을 시도한 E에서 .10 안의 다른 E는 건너뜀 — 시도 횟수 상한은 없음. 근거: 5° 이웃 방향 E는 .013 m 차라 결과가 같고,
본 바닥 A*가 길을 못 찾으면 Pi에서 칸 전체(최대 6만 칸)를 훑음. 가짜 J5: 진입 방법 178가지 → go_spot 22번.
dy를 j1만큼 돌림(dy는 j1 0에서 잰 팔 수직 방향 보정이라는 해석).

## 4. 시험 결과(가짜, 로봇·ROS 0)
- P1~P15 29 PASS: 빈 바닥 ψ = h·L .15 / 자리 뒤 벽·물품 너머 벽·자리 위 벽·팔 끝 점·자리 회전 쓸기 거부 / 고른 진입 촘촘한 재검사(.005 m·1°) 여유 통과 /
  직선 따라가기 옆 .012·3° 출발 → 도착 / 앞 .30 → 후진 / 물품 칸만이면 안 멈춤 / 대기 한도 / θ 0 막힘 → θ ≠ 0 잡기(joint1 기준 폭 .0546 vs 차체 중심 .064) /
  축 6° 틀림 → 다시 자리 → 잡기(γ 6.64 → .82°) / 바퀴 움직일 때 j1 0.
- J0~J10 35 PASS(merged pick_lying 그대로): 켜도 지금 흐름 성공이면 J1 분기 0 / 계약 ±26° 거부·±25 통과·x_eq .2775·.31 거부 /
  θ 0 J1 → grasp_tail(IK j1 = 계약 j1) / 꺼짐 = 지금과 같음 / θ 0 막힘 → θ −10 잡기(j1 +9.45°, x_eq .300), dy 돌림 /
  계약 밖 → 팔 역순·후진 / E 못 감 → 팔 0 / 시작 B → 안 함 / 낮은 장애물 정지·비면 계속 / --guard 한도 → Blocked / 바퀴 움직일 때 j1 0 / 정적 검사.
- 복사 트리 회귀(17a65a71 공유 tests 전부 + J1 2개 + tests_mod 2개): **63개 전부 exit 0**. pyflakes 정의 안 된 이름 0.

## 5. 새로 안 것·한계
- **처음 재기 옆 오차 → γ**: 가짜 J1에서 .62 m 옆에서 처음 잰 중심이 축 옆으로 1.5 cm 틀려 θ 0 자리에서도 j1 2.92°(= γ), 폭 .0599로 .060 경계에서 잡음.
  옆 오차 / .2855 = γ라 약 1.6 cm 넘으면 그 자리에선 '집기 아님' → RESPOT(새로 잰 중심으로) 1번이 받아냄(P14). 실물에서 처음 재기 옆 오차 크기가 J1 성공에 직접 걸림.
- J1은 콜라·초코 좁은 면만 됨: choco_lying_wide(.315)·pokeball_lying(.32) O2 창은 J1 창 .29~.305 밖 → grasp_params가 거부(14). C2 FCL은 .29~.305만 계산.
- 회전(E에서 ψ 맞추기, 자리에서 ψ→h) 중 낮은 물체는 못 봄(지금 O4 회전과 같은 한계). 진입 검사는 지금 라이다에 보이는 높은 것만, 라이다 그림자 뒤는 모름.
- E까지 본 바닥 길 가는 동안은 기존 go_spot과 같음(J1이 새로 더한 검사 없음).

## 6. 묻는 것
- Q1 위 설계·제안값으로 J1-ENTRY-01 구현 승인?
- Q2 설치 순서: 「VLA 261211 4 - 미션」이 같은 17a65a71 위에 ROAM-SEARCH-02(roam_visit·search_cont 끝·frame_result)를 만드는 중. J1이 바꾸는 곳(인자·main 인자 검사·pick_lying·go_spot·go_spot_straight)과 겹치지 않음.
  제안: 먼저 승인되는 쪽을 먼저 설치하고, 나중 쪽은 그 판 위에 `patch_j1.py <기준> <출력>`(또는 4의 patch)로 다시 얹어 새 SHA·복사 트리 회귀만 보내면 재검토 없이 설치 — 이렇게 해도 되나?
- Q3 설치 묶음 = search_spin(새 SHA) + lying_j1.py 1f1b716b + 설치 스크립트 f1b7c7d0 + 공유 tests에 J1 시험 2개·tests_mod 2개. 첫 실물은 조건대로 ① 보기 자세 바닥 각 실측(팔만, 바퀴 0) → ② --lying-j1 켜고 누운 콜라 1개.

## 7. Lv3 조건부 승인 반영(12-11 15시 40분)
- 조건 1: `LOWOBS['on']`(= not --no-lowobs)이 꺼져 있으면 J1 진입 안 함(14, RUNLOG lying_j1 why). 시험 J11.
- 조건 2: J1 E 길찾기마다 RUNLOG `lying_j1_plan`(ms·ok·why·E). 지금 흐름(h_end 없음)은 시간 재기도 안 함(그대로). 시험 J12.
  - 최악 실측(astar_bench.py 8f3cda73: 6×6 m 본 바닥 5.76만 칸, 도착이 장애물 고리 안 → 길 없음): **PC 3.4~3.6 s, Pi 28.3~28.8 s(Pi가 비어 있을 때 계산만 1회, nav_seen 23f76db7)** → Pi/PC ≈ 8.2.
  - 가짜 J5(E 하나도 못 감): go_spot 22번 → 전부 최악이면 Pi 약 10분. 그동안 주 루프가 spin을 못 해 scan·js 콜백이 굶음(CPU-GUARD와 같은 꼴). 실물 본 바닥은 보통 이보다 작음(관측한 만큼).
  - **제안만(구현 안 함, 사용자·Lv3 판단)**: J1 E 길찾기에만 `max_cells`(nav_seen plan 인자) 예산, 예: 6000칸 ≈ Pi 3 s. 지금 흐름의 끝 쪽 자리 길찾기도 같은 최악을 가짐(J1 전부터 있던 것).
- 조건 3: 제안값은 사용자에게 알림(이 세션 보고).
- Q2: 공유 pi/가 SEARCH-DIR 1c6bc567로 바뀌어 그 위에 다시 얹음 → **search_spin 5f6e77db**(patch_j1 3857ef21, diff 1c6bc567_to_j1.diff 25663a6e), lying_j1 1f1b716b 그대로,
  test_lying_j1_hook 8bfb2d1b(37 PASS), 복사 트리 회귀 **64개(test_search_dir 포함) 실패 0**(regress_summary baa8c32d).
