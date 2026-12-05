#!/usr/bin/env bash
# Docker 안에서 더미 로봇 + 시나리오로 전체 상태 전이를 시험한다.
# 사용:
#   SIM_SCENE=normal    SIM_EXPECTED=true  bash sim_smoke.sh
#   SIM_SCENE=ambiguous SIM_EXPECTED=false bash sim_smoke.sh
set -eo pipefail

source /opt/ros/lyrical/setup.bash
cd /workspace/ros2_ws
source install/setup.bash

SCENE="${SIM_SCENE:-normal}"
ITEM="${SIM_ITEM:-can}"
EXPECTED="${SIM_EXPECTED:-true}"
LOG="/tmp/sim_${SCENE}_${ITEM}.log"

echo "== SIM scene=${SCENE} item=${ITEM} expected=${EXPECTED} =="
ros2 launch project3_sim sim.launch.py scene:="${SCENE}" item:="${ITEM}" auto_start:=true \
  >"${LOG}" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  kill -INT "${LAUNCH_PID}" 2>/dev/null || true
  sleep 2
  kill -KILL "${LAUNCH_PID}" 2>/dev/null || true
  wait "${LAUNCH_PID}" 2>/dev/null || true
}
trap cleanup EXIT

if ! timeout 45 ros2 topic echo /project3/sim_result std_msgs/msg/Bool --once \
    >/tmp/sim_result.yaml; then
  echo "FAIL: sim_result not received"
  tail -120 "${LOG}"
  exit 1
fi
cat /tmp/sim_result.yaml

if ! grep -q "data: ${EXPECTED}" /tmp/sim_result.yaml; then
  echo "FAIL: expected data: ${EXPECTED}"
  timeout 10 ros2 topic echo /project3/sim_result_detail std_msgs/msg/String --once \
    >/tmp/sim_detail.yaml || true
  cat /tmp/sim_detail.yaml 2>/dev/null || true
  tail -120 "${LOG}"
  exit 1
fi

timeout 10 ros2 topic echo /project3/sim_result_detail std_msgs/msg/String --once \
  >/tmp/sim_detail.yaml || true
cat /tmp/sim_detail.yaml 2>/dev/null || true

echo "SIM OK scene=${SCENE}"
