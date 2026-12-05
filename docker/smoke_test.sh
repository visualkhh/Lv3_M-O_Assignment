#!/usr/bin/env bash
# 컨테이너 안에서 빌드 결과와 핵심 노드를 실제로 실행해 확인한다.
# 주의: ROS setup.bash가 AMENT_TRACE_SETUP_FILES를 참조하므로 set -u는 쓰지 않는다.
set -eo pipefail

source /opt/ros/lyrical/setup.bash
cd /workspace/ros2_ws
source install/setup.bash

echo "== 1. packages =="
ros2 pkg list | grep -E '^(mission_manager|perception|navigation|manipulation|vla_bridge|project3_interfaces|project3_sim)$'

echo "== 2. interface =="
ros2 interface show project3_interfaces/msg/Selection >/tmp/selection_interface.txt
head -20 /tmp/selection_interface.txt

echo "== 3. pure python tests =="
python3 -m pytest -q src/mission_manager/test src/vla_bridge/test

echo "== 4. mission_manager start/status =="
PIDS=()
cleanup() {
  for pid in "${PIDS[@]:-}"; do
    kill "${pid}" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT

ros2 run mission_manager mission_manager >/tmp/mission_manager.log 2>&1 &
PIDS+=("$!")
sleep 3

ros2 service call /mission_manager/start std_srvs/srv/Trigger "{}"
sleep 1
timeout 10 ros2 topic echo /project3/mission_status --once >/tmp/mission_status.yaml
grep -q 'state: SELECT' /tmp/mission_status.yaml

echo "== 5. VLA validator (accepted) =="
ros2 run vla_bridge vla_command_filter >/tmp/vla_filter.log 2>&1 &
PIDS+=("$!")
sleep 2

timeout 10 ros2 topic echo /project3/vla_command --once >/tmp/vla_command.yaml &
ECHO_PID=$!
sleep 1
ros2 topic pub --once /project3/vla_raw std_msgs/msg/String \
  "{data: '{\"frame_id\":\"base_link\",\"unit\":\"m\",\"position\":[0.3,0.1,0.2],\"round_id\":\"smoke-01\"}'}"
wait "${ECHO_PID}"
grep -q 'accepted: true' /tmp/vla_command.yaml

echo "== 6. VLM safe stub (deferred) =="
ros2 run perception vlm_selector >/tmp/vlm_selector.log 2>&1 &
PIDS+=("$!")
sleep 2

timeout 10 ros2 topic echo /project3/selection --once >/tmp/selection.yaml &
ECHO_PID=$!
sleep 1
ros2 topic pub --once /project3/image sensor_msgs/msg/Image "{}"
ros2 topic pub --once /project3/instruction std_msgs/msg/String "{data: 'smoke instruction'}"
wait "${ECHO_PID}"
grep -q 'decision: DEFERRED' /tmp/selection.yaml

echo
echo "SMOKE OK"
