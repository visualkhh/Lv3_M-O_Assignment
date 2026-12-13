#!/usr/bin/env bash
# Run on the Pi with the bringup stopped (ros2_control owns /dev/ttyACM0). Flashes an .opencr file.
#   bash flash_on_pi.sh /tmp/opencr_ok.opencr
# Back to the stock firmware: bash flash_on_pi.sh ~/opencr_update/turtlebot3_manipulation.opencr
set -euo pipefail
FW=${1:?usage: flash_on_pi.sh <file.opencr>}
if pgrep -f ros2_control_node > /dev/null; then
  echo "stop the bringup first (ros2_control_node holds /dev/ttyACM0)"; exit 1
fi
cd ~/opencr_update
./opencr_ld_shell_arm /dev/ttyACM0 115200 "$FW" 1
