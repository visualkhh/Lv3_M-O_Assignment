#!/usr/bin/env bash
# Build the OpenCR firmware (TurtleBot3_ROS2 "Waffle_OpenManipulator", OpenCR core 1.5.3 in ~/.arduino15) with the
# melody 6 "OK" chirp added (turtlebot3_sensor_ok.patch). The core library is patched in a copy, not in place.
#   ARDUINO_CLI=/path/to/arduino-cli tools/opencr_firmware/build.sh [out_dir]
# Then: ~/opencr_update/opencr_ld_shell_arm make <out>/opencr_firmware.ino.bin opencr_ok V<yymmdd>   (on the Pi)
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
CLI=${ARDUINO_CLI:-arduino-cli}
OUT=${1:-$(mktemp -d)}
LIB=~/.arduino15/packages/OpenCR/hardware/OpenCR/1.5.3/libraries/turtlebot3_ros2
WORK=$(mktemp -d)
cp -r "$LIB" "$WORK/turtlebot3_ros2"
(cd "$WORK" && patch -p1 < "$HERE/turtlebot3_sensor_ok.patch")
cp -r "$HERE/opencr_firmware" "$WORK/opencr_firmware"
"$CLI" compile --fqbn OpenCR:OpenCR:OpenCR --library "$WORK/turtlebot3_ros2" --build-path "$WORK/build" \
  --output-dir "$OUT" "$WORK/opencr_firmware"
echo "firmware: $OUT/opencr_firmware.ino.bin"
