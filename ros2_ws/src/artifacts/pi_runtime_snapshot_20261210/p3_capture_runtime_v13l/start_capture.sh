#!/usr/bin/env bash
set -e
CAPTURE_RUNTIME_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$CAPTURE_RUNTIME_DIR/capture_env.bash"
PROFILE_SHA="$(sha256sum "$CAPTURE_RUNTIME_DIR/capture_profile.json" | cut -d ' ' -f 1)"
exec ros2 launch "$CAPTURE_RUNTIME_DIR/pi_capture.launch.py" orbit_profile_file:="$CAPTURE_RUNTIME_DIR/capture_profile.json" orbit_profile_sha256:="$PROFILE_SHA" arm_motion_enabled:=true calibration_confirmed:=true
