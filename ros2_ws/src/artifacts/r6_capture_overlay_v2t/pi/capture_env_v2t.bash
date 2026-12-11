# Capture environment; sourced by both launch and recorder.
source /opt/ros/lyrical/setup.bash
source "$HOME/waffle-mpx-lyrical/install/setup.bash"
source "$HOME/p3_r6_frames_v3_20261203/install/local_setup.bash"
source "$HOME/p3_capture_overlay_v2t/install/local_setup.bash"
export ROS_DOMAIN_ID=23 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$CAPTURE_RUNTIME_DIR${PYTHONPATH:+:$PYTHONPATH}"
if [[ -z "${ROS_STATIC_PEERS:-}" && -n "${SSH_CONNECTION:-}" ]]; then
    export ROS_STATIC_PEERS="${SSH_CONNECTION%% *}"
fi
unset ROS_LOCALHOST_ONLY
