#!/usr/bin/env bash
# CAPTURE-360 (12-09): start_capture_v2t.sh (c5551dff) with pi_capture_360.launch.py (D435 640x360/424x240@30). Same checks.
set -e
CAPTURE_RUNTIME_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$CAPTURE_RUNTIME_DIR/capture_env_v2t.bash"
for pkg in p3_capture_hardware p3_capture_bringup; do   # 새 드라이버가 아니면 켜지 않음
  [[ "$(ros2 pkg prefix "$pkg")" == "$HOME/p3_capture_overlay_v2t/install/$pkg" ]] || { echo "중단: $pkg 가 새 드라이버(v2t)가 아님"; exit 1; }
done
export ROS_LOG_DIR=/dev/shm/ros_log
PROFILE_SHA="$(sha256sum "$CAPTURE_RUNTIME_DIR/capture_profile.json" | cut -d ' ' -f 1)"
exec ros2 launch "$CAPTURE_RUNTIME_DIR/pi_capture_360.launch.py" orbit_profile_file:="$CAPTURE_RUNTIME_DIR/capture_profile.json" orbit_profile_sha256:="$PROFILE_SHA" arm_motion_enabled:=true calibration_confirmed:=true
