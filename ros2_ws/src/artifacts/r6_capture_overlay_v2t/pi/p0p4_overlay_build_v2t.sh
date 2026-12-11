#!/bin/bash
# Pi only. Lv3 L3-04 (ii): isolated overlay build + static checks. NO ros2 launch / node / serial port / ros2_control.
# Writes only inside ~/p3_capture_overlay_v2t (src must already be copied there). Output -> ~/p3_capture_overlay_v2t/p0p4_v2t.log
# v2t (2026-12-07): overlay v2 + longer OpenCR reply wait (34 -> 150 ms) in dynamixel_sdk_wrapper.cpp only. No "set -u".
# ldd runs inside the sourced ROS chain (Lv3 recheck form) so not-found lines are real.
D=$HOME/p3_capture_overlay_v2t
LOG=$D/p0p4_v2t.log
[ -d "$D/src" ] || { echo "no $D/src (copy src first)"; exit 1; }
[ -e "$LOG" ] && { echo "$LOG exists: already run, not overwriting"; exit 1; }
exec > >(tee "$LOG") 2>&1
echo "== P0 $(date -Is) host=$(hostname)"
echo "== P1 read checks (stop and report on any FAILED)"
OPENCR=$HOME/waffle-mpx-lyrical/turtlebot3_manipulation_hardware/src/opencr.cpp
echo "850187eb73bcc061398a6e89df7c9bf890a68cad7276ff1835d029ac71df0a60  $OPENCR" | sha256sum -c || { echo "STOP: opencr.cpp SHA differs"; exit 2; }
cd $HOME/waffle-mpx-lyrical/turtlebot3_manipulation_hardware/include/turtlebot3_manipulation_hardware || { echo "STOP: header dir missing"; exit 2; }
sha256sum -c <<'EOF' || { echo "STOP: Pi header SHA differs"; exit 2; }
f7aee0aa0fc0f2ddf8f878e8a1c48b45cb6ebccecb2580d9d402f7190c2e823e  opencr.hpp
720053e44fccf83bcf35708feff0306ac3c68c920d4c683e3fadf5985540f72a  opencr_control_table.hpp
989d7bd72a5721a7a6347cc9fa5df05268b1e7ec28e39cdf9cc25290523bcfea  opencr_definitions.hpp
30edd3a8cdc40df5ab8e2f9bf66bbbc3f6b5fc7989d9d5c1618fcb2377a5ffd7  dynamixel_sdk_wrapper.hpp
EOF
echo "-- running services that might hold OpenCR (should be empty):"
systemctl --user list-units --type=service --state=running --no-pager | grep -i -E "modem|opencr|tty|serial" || true
systemctl list-units --type=service --state=running --no-pager | grep -i -E "modem|opencr|tty|serial" || true
echo "-- /dev/opencr holders (should be empty):"; fuser -v "$(readlink -f /dev/opencr)" 2>&1 || true
echo "-- src SHA:"; (cd $D && find src -type f | sort | xargs sha256sum)
echo "== P2 build (isolated, subshell)"
( source /opt/ros/lyrical/setup.bash
  source $HOME/waffle-mpx-lyrical/install/setup.bash
  source $HOME/p3_r6_frames_v3_20261203/install/setup.bash
  cd $D && colcon build --base-paths src --event-handlers console_direct- \
    --cmake-args -DP3_OPENCR_CPP=$OPENCR -DP3_OPENCR_SHA256=850187eb73bcc061398a6e89df7c9bf890a68cad7276ff1835d029ac71df0a60 ) \
  || { echo "STOP: build failed"; exit 3; }
echo "== P3 static checks only"
SO=$(find $D/install -name '*.so' | head -5); echo "$SO"
for f in $SO; do sha256sum "$f"; nm -DC "$f" | grep -c -i "p3_capture\|TurtleBot3ManipulationSystem" ; done
( source /opt/ros/lyrical/setup.bash; source $HOME/waffle-mpx-lyrical/install/setup.bash; source $HOME/p3_r6_frames_v3_20261203/install/setup.bash
  for f in $SO; do echo "ldd $f"; ldd "$f" | grep -E "not found|dynamixel|hardware_interface"; done )
find $D/install -name '*.xml' -path '*p3_capture_hardware*' -exec sha256sum {} \;
( source /opt/ros/lyrical/setup.bash; source $HOME/waffle-mpx-lyrical/install/setup.bash; source $HOME/p3_r6_frames_v3_20261203/install/setup.bash
  source $D/install/setup.bash; ros2 pkg prefix p3_capture_hardware; ros2 pkg prefix p3_capture_bringup )
echo "== P4 done $(date -Is). Nothing was launched. Bring $LOG back to the PC."
