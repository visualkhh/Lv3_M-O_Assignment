#!/usr/bin/env bash
# Run on the Pi: add the /opencr/sound buzzer topic to turtlebot3_manipulation_hardware and rebuild it.
# Restart the bringup afterwards. Undo: git -C ~/waffle_mpx/src checkout turtlebot3_manipulation_hardware
#   scp tools/opencr_sound.patch tools/apply_opencr_sound.sh sikpi:/tmp/ && ssh sikpi bash /tmp/apply_opencr_sound.sh
set -euo pipefail
PATCH=${PATCH:-/tmp/opencr_sound.patch}
PKG=~/waffle_mpx/src/turtlebot3_manipulation_hardware
cd "$PKG"
if grep -q opencr/sound src/turtlebot3_manipulation_system.cpp; then
  echo "already patched: $PKG"
else
  patch -p1 --dry-run < "$PATCH" && patch -p1 < "$PATCH"
fi
set +u
source "$(ls -d /opt/ros/*/setup.bash | head -1)"
set -u
cd ~/waffle_mpx
colcon build --packages-select turtlebot3_manipulation_hardware
echo "done: restart the bringup, then  ros2 topic pub --once /opencr/sound std_msgs/msg/UInt8 '{data: 1}'"
