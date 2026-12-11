#!/bin/bash
# Local PC build of the isolated capture overlay (no Pi copy/build). Original source/install untouched.
set -e
H=$(cd "$(dirname "$0")" && pwd); cd "$H"
source ../../tools/lyrical_env.bash >/dev/null 2>&1
# PC test build: PC opencr.cpp (no wheel sign fix) -> PC tests only, never deploy this install.
OPENCR=${P3_OPENCR_CPP:-$H/../../turtlebot3_manipulation_hardware/src/opencr.cpp}
SHA=${P3_OPENCR_SHA256:-$(sha256sum $OPENCR | cut -d' ' -f1)}
colcon build --base-paths src --build-base build --install-base install --event-handlers console_direct- --cmake-args -DP3_OPENCR_CPP=$OPENCR -DP3_OPENCR_SHA256=$SHA 2>&1 | tail -20
