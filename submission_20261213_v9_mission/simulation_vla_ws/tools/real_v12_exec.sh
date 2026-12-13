#!/usr/bin/env bash
# 학생 v12 단독 실물 시험(팔과 차체에 명령을 보냄). 물품은 손으로 놓는다. 미션, v12 시뮬 시험과 같은 울타리:
# 전진 한도 = 인계 거리 + 0.10 m, 회전 한도 20도, 한도에서 팔을 안 내리고 10 s 서 있으면 멈춤.
# ROS 환경(ROS_DOMAIN_ID=51, fastdds peer)은 미리 맞춰 둔다(tools/real_combo.sh 참고).
#   tools/real_v12_exec.sh "지시문" 인계거리_m [ros_student 추가 인자]
#   인계거리_m: 도킹 자세보다 얼마나 덜 와서 시작하는지(눕힘 .05, 세움 .20)
# 팔이 보기 자세로 간 뒤 Enter로 시작(60 s), Ctrl-C로 멈춤.
# 원래 12-11 실물 시험 때 /tmp 스크래치패드의 v12_exec.sh로 돌렸다. 기록은 ~/waffle_mpx/real_runs/v12-exec-*.
cd "$(dirname "$0")/.." || exit 1
INSTR=${1:?지시문}
SHORT=${2:?인계 거리 m (눕힘 .05, 세움 .20)}
T=$HOME/waffle_mpx/real_runs/v12-exec-$(date +%H%M%S)
FWD=$(python3 -c "print(f'{$SHORT + .10:.3f}')")
echo "trace: $T  (max forward $FWD m)"
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True \
PYTHONPATH=$PYTHONPATH:/usr/lib/python3/dist-packages:$HOME/waffle_mpx/.learning-deps HF_HUB_OFFLINE=1 \
  ~/IsaacLab-course/.venv/bin/python learning/ros_student.py --policy ~/waffle_mpx/learning_runs/p3-student-v12.pt \
  --compressed --instruction "$INSTR" --device cuda --execute --wait-enter --trace "$T" \
  --max-forward "$FWD" --max-turn 20 --no-descent-stop 10 "${@:3}"
