#!/usr/bin/env bash
# [시연] 집기용 launch: start_capture_v2t.sh와 같되 팔 한계 = demo_pick_wide 상자(정면·B 자세에서 켬, 접힘이면 거부), 명령 한계 enforce 끔. Ctrl+C면 바퀴 OFF, 팔 토크 유지.
set -e
# PICK-360: 기본 30 fps. "--fps 15"는 rosbag 녹화 때만(사용자 12-10 (a)).
FPS=30
if [[ "${1:-}" == "--fps" ]]; then FPS="${2:-}"; fi
[[ "$FPS" == 15 || "$FPS" == 30 ]] || { echo "중단: --fps 는 15 또는 30"; exit 1; }
echo "카메라 640x360 컬러 / 424x240 깊이 @ ${FPS} fps"
CAPTURE_RUNTIME_DIR=/home/pa23/p3_capture_runtime_v13l
source "$CAPTURE_RUNTIME_DIR/capture_env_v2t.bash"
for pkg in p3_capture_hardware p3_capture_bringup; do
  [[ "$(ros2 pkg prefix "$pkg")" == "$HOME/p3_capture_overlay_v2t/install/$pkg" ]] || { echo "중단: $pkg 가 새 드라이버(v2t)가 아님"; exit 1; }
done
export ROS_LOG_DIR=/dev/shm/ros_log
PROFILE_SHA="$(sha256sum "$CAPTURE_RUNTIME_DIR/capture_profile.json" | cut -d " " -f 1)"
# 12-08: 이 launch에서 찍는 기록 사진은 한 폴더(search_spin이 CURRENT를 읽음). PC로 옮긴 뒤 지우는 것은 PC의 pull_photos.sh
PD="$HOME/p3_demo_search/photos/launch_$(date +%y%m%d%H%M%S)"; mkdir -p "$PD"; echo "$PD" > "$HOME/p3_demo_search/photos/CURRENT"
echo "기록 사진 폴더: $PD"
exec ros2 launch $HOME/p3_demo_search/pi_pick_demo_360.launch.py camera_fps:="$FPS" orbit_profile_file:="$CAPTURE_RUNTIME_DIR/capture_profile.json" orbit_profile_sha256:="$PROFILE_SHA" arm_motion_enabled:=true calibration_confirmed:=true
