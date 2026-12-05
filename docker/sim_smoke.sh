#!/usr/bin/env bash
# Docker 안에서 더미 로봇 + 시나리오로 전체 상태 전이를 시험한다.
# 사용:
#   SIM_SCENE=normal    SIM_EXPECTED=true  bash sim_smoke.sh
#   SIM_SCENE=ambiguous SIM_EXPECTED=false bash sim_smoke.sh
#   USE_REAL_AI=true SIM_ITEMS=all bash sim_smoke.sh  # r4 + VLA HTTP 전체 미션
#   SIM_VIEWER=false  # 뷰어 서비스와 중복 실행 피할 때
set -eo pipefail

source /opt/ros/lyrical/setup.bash
cd /workspace/ros2_ws
source install/setup.bash

SCENE="${SIM_SCENE:-normal}"
ITEM="${SIM_ITEM:-can}"
EXPECTED="${SIM_EXPECTED:-true}"
USE_REAL_AI="${USE_REAL_AI:-false}"
DETECTOR_URL="${DETECTOR_URL:-http://host.docker.internal:8770/detect}"
VLA_URL="${VLA_URL:-http://host.docker.internal:8765/act}"
TIMEOUT="${SIM_TIMEOUT:-45}"
START_DELAY="${SIM_START_DELAY:-0}"
ITEMS="${SIM_ITEMS:-}"
VIEWER="${SIM_VIEWER:-true}"
LOG="/tmp/sim_${SCENE}_${ITEM}.log"

ARGS=(scene:="${SCENE}" item:="${ITEM}" auto_start:=true
      start_delay_s:="${START_DELAY}" viewer:="${VIEWER}")
if [ "${USE_REAL_AI}" = "true" ] || [ "${USE_REAL_AI}" = "1" ]; then
  echo "== REAL AI: detector=${DETECTOR_URL} vla=${VLA_URL} =="
  ITEMS="${ITEMS:-all}"
  TIMEOUT="${SIM_TIMEOUT:-240}"
  ARGS+=(use_real_ai:=true publish_vla:=false place_from_vla:=true
         detector_url:="${DETECTOR_URL}" vla_url:="${VLA_URL}")
elif [ -n "${ITEMS}" ]; then
  TIMEOUT="${SIM_TIMEOUT:-180}"
fi
if [ -n "${ITEMS}" ]; then
  ARGS+=(items:="${ITEMS}")
fi

echo "== SIM scene=${SCENE} item=${ITEM} expected=${EXPECTED} real_ai=${USE_REAL_AI} =="
ros2 launch project3_sim sim.launch.py "${ARGS[@]}" >"${LOG}" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  kill -INT "${LAUNCH_PID}" 2>/dev/null || true
  sleep 2
  kill -KILL "${LAUNCH_PID}" 2>/dev/null || true
  wait "${LAUNCH_PID}" 2>/dev/null || true
}
trap cleanup EXIT

if ! timeout "${TIMEOUT}" ros2 topic echo /project3/sim_result std_msgs/msg/Bool --once \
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
