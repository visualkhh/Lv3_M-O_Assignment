#!/usr/bin/env bash
set -e
CAPTURE_RUNTIME_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$CAPTURE_RUNTIME_DIR/capture_env.bash"
ROI="$(python3 -B -c 'import json,sys; print(",".join(map(str,json.load(open(sys.argv[1]))["target_roi"])))' "$CAPTURE_RUNTIME_DIR/capture_profile.json")"
exec python3 -B "$CAPTURE_RUNTIME_DIR/orbit_capture_ros.py" --execute --profile "$CAPTURE_RUNTIME_DIR/capture_profile.json" --urdf "$CAPTURE_RUNTIME_DIR/r6.urdf" --roi "$ROI" --product can --item coke250 --orientation standing --key-views 30 --seconds 1200
