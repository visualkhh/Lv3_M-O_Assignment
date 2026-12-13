#!/usr/bin/env bash
# 콤보 실물 시험(YOLO -> 정밀 접근 -> VLA 집기, Nav2 없음). PC에서 실행. Pi bringup은 tools/real_mission.sh 머리 주석대로.
# 물품 하나를 로봇 정면 약 45 cm에 두고 Enter. 비상정지는 손에.
#   tools/real_combo.sh                         v12, 물품 자동
#   tools/real_combo.sh --student v12 pet       v12, 페트병만
#   tools/real_combo.sh --student v11 pet 0.05  v11, 인계 5 cm(회전 한도 8도)
#   tools/real_combo.sh --student v9            v9, 인계 20 cm(회전 한도 20도). 경기장·Nav2 없이 정밀 접근 + v9
# Pi 이름(mDNS)이 안 잡히면 PI_HOST=<Pi IP>.
cd "$(dirname "$0")/.." || exit 1
set +u
source ~/waffle_mpx/src/tools/lyrical_env.bash >/dev/null 2>&1
export ROS_DOMAIN_ID=51 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
~/.ros/make_fastdds_peer.sh "${PI_HOST:-sikpi.local}" 51 ~/.ros/fastdds_peer.xml || {
  echo "${PI_HOST:-sikpi.local} 주소를 못 찾았습니다. PI_HOST=<Pi IP> 로 다시 실행하세요."; exit 1; }
export FASTDDS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_peer.xml
exec python3 tools/real_combo.py "$@"
