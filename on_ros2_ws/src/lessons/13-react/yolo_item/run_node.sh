#!/usr/bin/env bash
# YOLO-LINK-01 PC 노드 실행(실물 도메인 23, 모의는 YOLO_DOMAIN=78 bash run_node.sh). GPU 안 씀(CPU).
# YOLO-DOMAIN-FIX(12-11): PC ~/.bashrc가 ROS_DOMAIN_ID=26을 내보내 노드가 26으로 떴다(미션 101241·101341 종료 2).
#   이제 ROS_DOMAIN_ID는 보지 않고 YOLO_DOMAIN(없으면 23)만 쓴다.
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/../../../tools/lyrical_env.bash" >/dev/null
if [ -n "${ROS_DOMAIN_ID:-}" ] && [ "${ROS_DOMAIN_ID}" != "${YOLO_DOMAIN:-23}" ]; then
  echo "[run_node] 셸 ROS_DOMAIN_ID=${ROS_DOMAIN_ID}는 쓰지 않음 → ${YOLO_DOMAIN:-23} (모의는 YOLO_DOMAIN=78)" >&2
fi
export ROS_DOMAIN_ID="${YOLO_DOMAIN:-23}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$HOME/.config/cyclonedds/cyclonedds_rx.xml}"
export YOLO_OFFLINE=1 CUDA_VISIBLE_DEVICES=
exec systemd-run --user --scope -p MemoryMax=4G --quiet -- "$HOME/yolo-venv/bin/python" "$HERE/yolo_item_node.py" "$@"
