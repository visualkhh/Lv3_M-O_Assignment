# LIDAR-CLUSTER-01 — 가는 라이다 점은 장애물로 안 봄 + 정렬점 재고정 기록 (「VLA 261210 1」, 12-11)

사용자 지시(12-11):
- "라이다의 어느정도 군집이 생겨야 장애물로 인식하게 하자 너무 얇은건 인식하지않게."
- '재고정 실패 → near 모드' 안은 "문제가 있어 보이지 않아? 괜찮아보이면 지금 진행해."
  - Claude 판단: 문제가 있어 진행하지 않았다(§4).

## 1. 왜
- 094957: 운반 회전 −132°가 두 번 멈췄다. 멈춘 점은 차체 뒤 모서리 바로 밖의 라이다 점 1개였다.
  - 사진 찍을 때는 1개, 두 번째는 0개였다. 가는 물체(전선?)나 잡음으로 보인다.
  - 이렇게 끊어 돈 동안 odom 오차가 쌓였고, 정렬점 재고정 한계를 넘었다(종료 13).
- 라이다 각 간격: Pi /scan angle_increment .01567 rad(0.9°, 약 400점/바퀴). 12-11 읽기만 했다.

## 2. 고친 것 (설치 후보 search_spin **38f15d72** = 3의 O4-STRAIGHT 승인판 edec92a1 + patch_lidarcluster 1b946658)
- 같은 패치를 6bdd5f61 위에 얹으면 d03d397f이다(4의 요청: 미션 → 3 edec92a1 설치 → 1 설치). 패치가 건드리는 줄은 3의 패치와 겹치지 않는다.
- `lidar_cluster_keep(x, y)` 추가: 각도 순서로 이웃 점과 .03 m 안으로 이어진 덩어리가 3점 이상이어야 남긴다. 한 바퀴 끝과 처음도 잇는다.
  - 3점 덩어리 = 폭 ≥ 2·r·.0157 → .3 m에서 9 mm, .5 m에서 1.6 cm.
  - Pi 정지 판단(±20° 안 3번째 가까운 점)과 같은 3점 기준이다.
- `scan_xy()` 기본이 덩어리 거름이 된다. 이것을 쓰는 곳:
  - 회전 궤적 검사 sweep_gap: 회전 시작 전과 회전 중.
  - 막혔을 때 후진·회전 계획(relocate)과 운반 우회(carry detour).
  - 뒤 띠(rear_gap).
- **예외(모든 점 그대로):**
  - 운반 중 앞 통로 corridor_hits. 12-09 시험에서 든 물품이 앞을 가려 봉 가장자리만 보인 일이 있어서다. **사용자 결정(12-11): "지금처럼 점 1개도"** — 덩어리 기준을 쓰지 않는다.
  - 기록 그림 scan_snapshot: 모든 점을 저장하고, 뺀 점은 `thin`에 따로 넣고 주황으로 그린다.
- 기록:
  - RUNLOG 끝에 thin_lidar(calls·dropped·max_dropped).
  - 정렬점 재고정 재생 기록(Lv3 12-11 찬성): ref_capture → `binref_<run>.json`, bin_reloc → `binreloc_<run>.json`(정합 입력 점·odom·결과).
  - 정렬점 사진(binalign) 옆에 scan 그림 binalign_<run>_scan.png/json을 둔다(기록만, 실패해도 동작은 계속).
- 그대로인 것: Pi 쪽 정지, 깊이 카메라 낮은 장애물, 본 바닥 지도, 회전 여유(--sweep-margin), 정렬점 재고정 한계(Q4 .20 m·10°).

## 3. 시험
- test_lidar_cluster 210b0064(P2 설명 정정 전 8fad6aba):
  - C1~C7 단위.
  - P1~P5 물리: 2 cm 봉 .3 m 5점·.5 m 3점은 남김, 3 mm 전선 .25 m 1점은 뺌, 벽 1.0·1.5 m는 남김. 한계 기록: 2 m 벽은 점 간격 3.1 cm라 뺌. 장애물 검사는 모두 1.5 m 안 점만 쓴다.
  - R1 094957 막힘 점 1개 → 뺌. R2 092512 사람(15점) → 남김.
  - S1~S4 소스(거른 점/모든 점 쓰는 곳, 기록).
  - 저장된 막힘 scan 5건 중 판정이 바뀐 것은 094957 #1 하나다. 12-10 2건과 094957 #2는 사진 때 그 자리에 점이 없어 판정할 수 없다.
- test_held_lift(6bdd5f61 그대로)와 test_no_undefined 통과.
- 복사 트리 전체 회귀: lidar_cluster_v1/run_in_copy_tree_edec.sh ccd27db3(edec92a1 → lidarcluster, 3의 test_o4_straight 공유용 사본 포함) → §5.
  - 시험 사본 수정(공유 tests에는 설치 때 넣음):
    - test_sensor_wait 2349f912: S7 허용 함수에 scan_xy·scan_snapshot·corridor_hits·ref_capture·bin_reloc·scan_rec·done(LIDAR-CLUSTER)과 pick_lying(3의 O4-STRAIGHT go_spot) 추가.
    - test_bin_deliver 4bc331e5: 가짜 scan_xy가 raw 인자를 받게 하고, 꺼낼 함수에 scan_rec를 추가.
    - test_block_reloc ae692ffe: 가짜 scan_xy raw 인자, 모듈 함수 lidar_cluster_keep·상수를 꺼내게 함.
    - 가짜 scan_xy를 쓰는 기존 시험은 거르기를 거치지 않는다(가짜가 점을 그대로 줌). 거르기는 test_lidar_cluster가 따로 본다.
  - 첫 회귀(4ff90a34)에서 실패 4건이 나왔고 모두 위 수정으로 풀렸다: bin_deliver(scan_rec 없음), block_reloc(가짜 인자), near_closer(binalign 줄을 찾는 시험 → 원래 줄을 그대로 둠), sensor_wait S7(done).
- diff: artifacts/lidar_cluster_v1/lidarcluster_edec92a1_to_38f15d72.diff(bbbc0bfe). 6bdd5f61 기준은 lidarcluster_6bdd5f61_to_d03d397f.diff(103c6781).

## 4. '재고정 실패 → near 모드' 안을 하지 않은 이유(사용자에게 알림)
- near 모드(bin_near·near_closer)도 수거함 중심 창이 RELOC_MAX_D .20 m다. 094957은 .228 m 어긋나 같이 실패했을 것이다.
- near 회전 창 ±16°는 Q4의 10°보다 넓다.
- 그래서 경로만 늘고 094957 꼴은 못 막는다. 원인은 odom 회전 오차다.
  - LO 기록(094239·094957)에서 odom/ICP 회전 비 중앙값은 약 1.05(.96~1.3)였다.
  - 실패 29/51 중 rms .012~.020(기준 .012 약간 위)이 21건, 짝 < .85가 7건이었다.
  - 거부된 정합도 회전 비가 성공한 정합과 비슷했다. 그러니 기준을 조금 넘긴 맞는 정합일 수 있지만, 아직 근거가 모자라다.
  - 이 원인 확인과 대책(회전 속도·ICP 기준 등)은 근거를 모아 따로 요청한다. 이번 판은 재생 기록만 넣었다.

## 5. 복사 트리 회귀 결과(edec92a1 위 38f15d72)
- 52개 중 51개가 exit 0이었다. test_sensor_wait S7은 3의 pick_lying 변경이 허용 목록에 없어서 실패했다. 목록에 추가(2349f912)한 뒤 다시 돌려 PASS다. 그래서 52/52 통과다.
- T7 = 38f15d72(사본 트리). test_lidar_cluster R1·R2는 실물 재생 PASS, test_held_lift R1은 실물 13회 PASS, test_o4_straight는 ALL PASS다.
- SKIP 2건(이 패치와 무관한 파일 조건): test_pick360 T5(ROS launch 없음), test_approach_lowobs R1·R2(auto_teach_data 또는 replay_cand.py 없음).
- 계산량: lidar_cluster_keep는 점 약 400개를 파이썬 반복 1번으로 본다(PC에서 1번 .05 ms, Pi는 그 10배쯤으로 봐도 1 ms 안쪽, 회전 중 .3 s마다). Pi CPU 포화 전례(12-10)를 생각해 첫 실물에서 RUNLOG thin_lidar·LO 정합 시간을 같이 본다.
- 6bdd5f61 위 d03d397f의 첫 회귀(4ff90a34)에서 나온 실패 4건은 §3대로 고쳤다. 그 판의 두 번째 회귀는 edec92a1로 바꾸느라 중간에 멈췄다.

## 6. 질문
- Q1: 덩어리 기준(3점·.03 m, scan_xy 기본)과 예외(기록 그림은 모든 점)를 승인하나? corridor_hits를 점 1개도 세는 것은 사용자 결정이다(위 §2).
- Q2: 정렬점 재생 기록(binref/binreloc JSON·binalign scan 그림)을 승인하나?
- Q3 설치:
  - 순서는 미션 --run(6bdd5f61) → 3이 edec92a1 설치 → 3 누운 콜라 1회(승인판 그대로 첫 직선 실물) → 1이 38f15d72 설치(87349677, search_spin.py만 교체). 4와 3이 동의했다.
  - 시점은 미션·사용자·3 O4 실행이 끝난 뒤, 2·3·4에 미리 알리고 search_spin.py만 교체한다.
  - 공유 tests/에는 test_lidar_cluster·test_sensor_wait·test_bin_deliver·test_block_reloc 사본을 넣는다.

## 7. Lv3 회신(12-11) — Q1~Q3 조건부 승인
- 직접 확인한 것: 요청서 c7240a45, 후보 38f15d72, patch 1b946658, diff bbbc0bfe, pyflakes 0, test_lidar_cluster FAILS 0. corridor_hits·기록·front는 raw다.
- 조건 1: 회전(sweep_gap)·후진(rear_gap)에서 안 보이는 폭을 사용자에게 숫자로 알린다. 봉 지름을 받아 적고, 모르면 명령서 '알려진 문제'에 적는다. 기준을 바꿀지는 사용자가 정한다.
- 조건 2: 첫 실물 몇 회는 RUNLOG thin_lidar를 보고한다. 뺀 점이 실제 물체였으면 바로 알린다.
- Q2 재생 기록 승인. Q3 설치 순서와 tests 사본 4개 승인: 3의 누운 콜라 1회 뒤 87349677로 1회, T7·명령서 grep 정정, 4에 미션 승인값을 알린다.
- Claude 정정(둥근 봉, 빔 정렬 40가지 계산):

| 라이다에서 | 항상 못 봄 | 정렬 따라 | 항상 봄 |
|---|---|---|---|
| .2 m | < 6 mm | 6~9 mm | ≥ 9 mm |
| .3 m | < 9 mm | 9~14 mm | ≥ 14 mm |
| .5 m | < 16 mm | 16~24 mm(2 cm 50%) | ≥ 24 mm |
| 1 m | < 31 mm | 31~47 mm | ≥ 47 mm |

  - 회전 궤적에 걸리는 점은 대체로 .3 m 안, 뒤 띠는 .4 m까지다. test P2(2 cm .5 m)는 정렬 하나만 본 것이다.
- 사용자 답(12-11, 조건 1): "봉? 동적장애물은 크기 정해져있지않아. 내가 말한 봉은 그냥 길다란 무언가로 막을수있다는거지 얇은 의미는 아녔어"
  - 크기가 정해지지 않았으므로 위 표를 명령서 '알려진 문제'에 그대로 적는다(설치 때 BIN_LOOK 명령서). 기준 변경 요청은 없다.
- 미션 102105(6bdd5f61) 수거함 뒤 물품 찾기 회전 +163° 막힘 종료 5:
  - 막힌 점은 base (−.148, −.224), 라이다 기준 −122°·.264 m였다.
  - 막힘 직후 저장 scan(솎지 않음)에서 그 방향 다음 점은 1.1 m 배경이고, 막힌 점에서 가장 가까운 점은 .224 m였다. 그 순간에만 있던 점이다.
  - 그 순간 점 개수는 기록에 없다. 그래서 덩어리 기준이면 빠졌을지는 단정할 수 없다(1~2점이면 빠지고, 사람 다리면 남는다).
  - 101537은 전원이 꺼져 Pi 기록이 0바이트다(fsync 없음, 4가 알림).

