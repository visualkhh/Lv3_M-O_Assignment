#!/usr/bin/env bash
# 실물 로봇에서 학생 v9 시험 (PC에서 실행). 점검·실행·결과 기록은 tools/real_v8.sh와 같고, 기본값만 다릅니다:
#   - 체크포인트 p3-student-v9.pt (기록 폴더 learning_runs/v9-real-<시각>/)
#   - 정밀 도킹 없음(NODOCK=1): v9는 물품 10~25 cm 앞에서 출발해 직접 주행해 들어가도록 학습됨
#     물품 중심을 범퍼 앞면에서 세운 것 25~40 cm, 누운 것 22~37 cm(축이 로봇을 향하게), 좌우 ±3 cm 안에 둠
#   - 팔은 v9 보기 자세(LOOK)로 가고 Enter를 기다린 뒤 VLA 30 s (20 s였을 때 실물은 17 s에야 내려가기 시작해 닫기 전에 끝남)
#   - [코드] 느린 주행 보정: 카펫에서 10 mm/s 아래 명령엔 차체가 안 움직여(시뮬은 움직임) VLA가 도착 직전 9 s를 멈춰 있었음.
#     VLA가 같은 방향으로 느리게 요청하는데 차체가 0.4 s 멈춰 있고 요청 이동이 3 mm 이상 밀렸으면 그만큼만
#     최소 속도(12 mm/s, 0.03 rad/s)로 한 번 밀어 줌(관성 포함). 3 mm/s 같은 아주 느린 요청은 약 1 s마다 짧게 밀림.
#     요청 반대 방향·감속 중에는 손대지 않음(첫 판은 odom 지연을 덜 간 것으로 보고 후진·전진을 번갈아 보내 움칫거렸음).
#     끄기: ros_student --base-min-speed 0 0
# 사용법:
#   DRY=1 INSTRUCTION="세워진 캔을 집어 들어 올려" tools/real_v9.sh   예측만 기록 (차체·팔 집기 동작 없음)
#   INSTRUCTION="세워진 캔을 집어 들어 올려" tools/real_v9.sh         실제 실행 (비상정지는 손에)
export CKPT=${CKPT:-$HOME/waffle_mpx/learning_runs/p3-student-v9.pt}
export NODOCK=${NODOCK:-1}
# 울타리(12-07 19:25 BaseFence, 미션과 같은 값): 손 배치는 물품이 도킹 자세보다 10-25 cm 앞이므로 전진 25 + 10 cm,
# 회전 ±20도, 한도에서 10 s 안 내리면 멈춤. 순찰 18:46에 v9가 캔을 밀며 49 cm, -50도 기어갔다. 끄기: STUDENT_ARGS=
export STUDENT_ARGS=${STUDENT_ARGS---max-forward .35 --max-turn 20 --no-descent-stop 10}
exec "$(dirname "$0")/real_v8.sh" "$@"
