#!/usr/bin/env bash
# End-to-end ROS test of learning/ros_student.py in Isaac Sim: the same topics and controllers as the real robot.
#   tools/ros_student_sim.sh SEED ITEM CHECKPOINT OUTPUT_DIR
# Starts sim/project3_scene.py with the robot parked at the teacher's docking pose for ITEM of round SEED,
# robot.launch.py mode:=isaac with the Project 3 cameras, then the student with --execute. Uses its own
# ROS_DOMAIN_ID and stops everything at the end. The last line reports the final gripper opening.
set -euo pipefail
SEED=${1:?seed}; ITEM=${2:?item}; CKPT=$(realpath "${3:?checkpoint}"); OUT=$(realpath -m "${4:?output dir}")
ASSETS=$(cd "$(dirname "$0")/.." && pwd)
ISAAC_PY=${ISAAC_PY:-$HOME/isaacsim6_venv/bin/python}
LEARN_PY=${LEARN_PY:-$HOME/IsaacLab-course/.venv/bin/python}
mkdir -p "$(dirname "$OUT")"
LOG=$OUT.logs; mkdir -p "$LOG"

set +u   # the ROS setup scripts read unset variables
source "$HOME/waffle_mpx/src/tools/lyrical_env.bash" >/dev/null 2>&1
source "$HOME/waffle_mpx/install/setup.bash" >/dev/null 2>&1
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST  # the shell exports SUBNET; keep test runs off other machines on the network

"$ISAAC_PY" "$ASSETS/tools/draw_round.py" --seed "$SEED" > "$LOG/round.txt"
DOCK=$("$ISAAC_PY" "$ASSETS/tools/dock_pose.py" --seed "$SEED" --item "$ITEM" | tail -1)
echo "$DOCK" > "$LOG/dock.json"
read -r X Y YAW <<< "$(python3 -c "import json,sys; d=json.loads(sys.argv[1]); print(*d['start'])" "$DOCK")"
INSTRUCTION=$(python3 -c "import json,sys; print(json.loads(sys.argv[1])['instruction'])" "$DOCK")
echo "round $SEED $ITEM: dock at ($X, $Y, $YAW deg) - $INSTRUCTION"

URDF=$HOME/waffle_mpx/simulation/project3/waffle.urdf
PIDS=()
# Each child runs in its own process group (setsid) so the launch file's nodes stop with it; a stray
# robot_state_publisher or controller_manager would confuse the next run on the same ROS domain.
cleanup() { for p in "${PIDS[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done; sleep 5
            for p in "${PIDS[@]}"; do kill -9 -- "-$p" 2>/dev/null || true; done; }
trap cleanup EXIT

PYTHONPATH="${PYTHONPATH:-}:/usr/lib/python3/dist-packages" setsid "$ISAAC_PY" "$ASSETS/sim/project3_scene.py" "$URDF" \
  --output "$OUT.scene" --world "$ASSETS/usd/rounds/round_$(printf %03d "$SEED").usda" --headless --no-pi-camera \
  --fix-base --teacher-drives --start "$X" "$Y" "$YAW" > "$LOG/scene.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 120); do ros2 topic list 2>/dev/null | grep -q /camera/color/image_raw && break; sleep 2; done
setsid ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac project3_cameras:=true > "$LOG/control.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 240); do ros2 control list_controllers 2>/dev/null | grep -E "arm_controller.*active" -q && \
                       ros2 control list_controllers 2>/dev/null | grep -E "gripper_controller.*active" -q && break; sleep 2; done
ros2 control list_controllers > "$LOG/controllers.txt" 2>&1 || true

PYTHONPATH="${PYTHONPATH:-}:/usr/lib/python3/dist-packages:$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1 \
  "$LEARN_PY" "$ASSETS/learning/ros_student.py" --policy "$CKPT" --instruction "$INSTRUCTION" --trace "$OUT" --execute \
  --ros-args -p use_sim_time:=true 2>&1 | tee "$LOG/student.log" | grep -E "ready pose|started|finished|decisions|skipped|Error" || true
python3 - "$OUT" <<'EOF'
import json, sys
rows = [json.loads(l) for l in open(sys.argv[1] + '/trace.jsonl')]
g = rows[-1]['state'][6] * 1000
print(f'final gripper opening {g:.1f} mm ({"holding something" if g > 0 else "empty"}); '
      f'max inference {max(r["inference_s"] for r in rows):.2f} s; skipped {sum(r["sent"] is None for r in rows)} of {len(rows)}')
EOF
