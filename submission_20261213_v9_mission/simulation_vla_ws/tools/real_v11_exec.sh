#!/usr/bin/env bash
# 학생 v11 단독 실물 시험(팔과 차체에 명령을 보냄). 물품은 손으로 놓는다. 준비 자세 뒤 Enter로 시작, Ctrl-C로 멈춤.
# ROS 환경(ROS_DOMAIN_ID=51, fastdds peer)은 미리 맞춰 둔다(tools/real_combo.sh 참고).
#   tools/real_v11_exec.sh "지시문" [초, 기본 30] [ros_student 추가 인자]
#   tools/real_v11_exec.sh "세워진 페트병을 집어 들어 올려" 60     (12-10 /tmp v11_pet.sh)
# 원래 12-10 실물 시험 때 /tmp 스크래치패드의 v11_exec.sh로 돌렸다. 기록은 ~/waffle_mpx/real_runs/v11-exec-*.
cd "$(dirname "$0")/.." || exit 1
T=$HOME/waffle_mpx/real_runs/v11-exec-$(date +%H%M%S)
echo "trace: $T"
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True \
PYTHONPATH=$PYTHONPATH:/usr/lib/python3/dist-packages:$HOME/waffle_mpx/.learning-deps HF_HUB_OFFLINE=1 \
  ~/IsaacLab-course/.venv/bin/python learning/ros_student.py --policy ~/waffle_mpx/learning_runs/p3-student-v11.pt \
  --compressed --instruction "${1:-빨간 캔을 집어}" --device cuda --execute --wait-enter --duration "${2:-30}" --trace "$T" "${@:3}"
