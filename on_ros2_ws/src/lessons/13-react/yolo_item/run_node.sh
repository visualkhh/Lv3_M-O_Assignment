#!/usr/bin/env bash
# YOLO-LINK-01 PC 노드 실행(실물 도메인 23, 모의는 ROS_DOMAIN_ID=78 bash run_node.sh). GPU 안 씀(CPU).
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/../../../tools/lyrical_env.bash" >/dev/null
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-23}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$HOME/.config/cyclonedds/cyclonedds_rx.xml}"
export YOLO_OFFLINE=1 CUDA_VISIBLE_DEVICES=
exec systemd-run --user --scope -p MemoryMax=4G --quiet -- "$HOME/yolo-venv/bin/python" "$HERE/yolo_item_node.py" "$@"
