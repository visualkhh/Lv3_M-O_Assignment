# grasp_try_plan_v1 — prereg 전 기계 점검 기록 (2026-12-08)
prereg 고정 전에 코드가 도는지만 확인했다(판정 집계 안 함): 후보 0번 build·full_check 1회(촬영 자세)·contact_predict 1회·item_check 1회·eval_sample 1회, 후보 5번 eval_sample 1회·stop_pose_job 1회(시간 측정).
본 값: 후보 0(50y f.85 phi.1 r.31) 잡기 자세 finger_item_v2 .003(패드 뿌리 56 mm vs 50 mm), 접촉 예측 w_c .050.
이 점검 뒤 고친 것: (1) 배치 오차별 결과를 최악값 1개가 아니라 전부 저장(축소 진단을 바르게 다시 판정하려고), (2) 접촉 단면을 물품 전체 투영 대신 패드 높이 3단면으로, (3) 배치 변형끼리 팔 블록 공유(속도). 판정 규칙·기준값은 바꾸지 않았다.
