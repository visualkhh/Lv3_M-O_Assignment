#!/usr/bin/env bash
# PC(내 컴퓨터)에서: 명령서 AUTO_TEACH_COMMANDS_TEAM.md 3-0·3-3·3-4·3-5를 한 번에.
#   팔 감시(arm_watch) · 회차 자료 받기(auto_teach_pull) · YOLO 물품 확인 노드를 함께 켜고, Ctrl+C 한 번에 셋 다 끔.
#   bash lessons-pc-auto-teach.sh            # 다른 로봇이면: P3_PI=pa23@pa23.local ROBOT_DOMAIN=23 bash ...
set -eo pipefail
export R="$(cd "$(dirname "$0")" && pwd)/src"
export P3_PI="${P3_PI:-pak@pak.local}" ROBOT_DOMAIN="${ROBOT_DOMAIN:-25}" PYTHONUNBUFFERED=1
RX="file://$R/tools/cyclonedds_rx.xml"
stop() { echo "멈춤: $*"; exit 1; }

need=16777216; have=$(sysctl -n net.core.rmem_max)
[ "$have" -ge "$need" ] || stop "net.core.rmem_max=$have < $need (cyclonedds_rx.xml이 16 MB 받기 버퍼를 요구). 한 번만:
  echo 'net.core.rmem_max=$need' | sudo tee /etc/sysctl.d/60-cyclonedds.conf && sudo sysctl --system"
[ -x "$HOME/yolo-venv/bin/python" ] || stop "~/yolo-venv 없음 (명령서 §1)"
ssh -o BatchMode=yes -o ConnectTimeout=5 "$P3_PI" true || stop "$P3_PI ssh 키 로그인 안 됨"

source "$R/tools/lyrical_env.bash" >/dev/null 2>&1 || true
echo "== 3-0 도메인 $ROBOT_DOMAIN 노드 (내 로봇 것만 보여야 함. launch 전이면 비어도 됨. 다른 로봇 노드가 보이면 Ctrl+C)"
ROS_DOMAIN_ID=$ROBOT_DOMAIN timeout 15 ros2 node list || true

trap 'trap - INT TERM EXIT; kill 0' INT TERM EXIT
run() { local tag=$1; shift; ( "$@" 2>&1 | sed -u "s/^/[$tag] /" ) & }
cd "$R/lessons/13-react"
run 팔감시 env ROS_DOMAIN_ID="$ROBOT_DOMAIN" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="$RX" python3 arm_watch.py
run 자료받기 python3 demo_nav_pick_test_20261207/pi/auto_teach_pull.py
run YOLO env YOLO_DOMAIN="$ROBOT_DOMAIN" CYCLONEDDS_URI="$RX" bash yolo_item/run_node.sh
echo "== 켬: 팔감시 · 자료받기($P3_PI) · YOLO(도메인 $ROBOT_DOMAIN). 끝내려면 Ctrl+C"
wait
