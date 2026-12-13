#!/usr/bin/env bash
# Project 3 전체 미션 (PC에서 실행). learning/mission.py에 ROS 환경(도메인 51, Fast DDS peer 파일)을 맞춰 넘깁니다.
#
# 0) Pi: bringup (tools/real_v8.sh 맨 위와 같음)
#      ROS_DOMAIN_ID=51 FASTDDS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_peer.xml ros2 launch turtlebot3_manipulation_bringup \
#        robot.launch.py mode:=hardware project3_cameras:=true opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 gripper_current:=50
#    카메라 compressed jpeg_quality 60 (ros_student가 시작할 때 맞춤)
# 1) PC 터미널 A: Nav2 (지도 + AMCL, 미션 설정)
#      tools/real_mission.sh nav2                 (RViz 같이 뜸, 끄려면 rviz:=false. 로봇은 출발점에 둔 채로 띄울 것:
#                                                  AMCL이 출발점에서 시작함. 터미널에 'Aborting bringup'이 없어야 함)
#      tools/real_mission.sh nav2 zones:=true     아직 안 주운 구역 3곳을 가상 장애물로 (기본은 끔)
#    지도: 수거함을 그려 넣은 maps/project3_arena_bins.yaml (있으면). 짝이 되는 도면 -> 지도 변환은 learning_runs/arena-frame.json.
#    둘은 mission.py add-bins --candidate 0 --save-frame 으로 함께 만들었음 (벽만 있는 지도는 180도 대칭이라 어느 후보든
#    둘을 같이 쓰면 일관됨. run이 출발점 자세를 AMCL에 같은 변환으로 넣어 줌).
# 2) 선택: 실제 로봇 위치로 몇 cm 더 맞추고 싶을 때만. 로봇을 출발점(테이프 구역 (550, 550) mm, +X 방향)에 두고
#      tools/real_mission.sh calibrate    (벽 지도에 다시 맞추고 수거함 지도도 새 변환으로 다시 그림 -> Nav2 재시작)
# 3) 미션: 로봇을 출발점에 두고
#      tools/real_mission.sh run                 구역마다 Enter를 기다림 (s=건너뛰기)
#      tools/real_mission.sh run --auto          멈추지 않고 끝까지
#      tools/real_mission.sh run --zones zone1   한 구역만
#      tools/real_mission.sh run --student v8    정밀 접근으로 끝까지 간 뒤 v8이 집기
#    결과: learning_runs/mission-<시각>/ (mission.jsonl, summary.json, 구역별 dock/trace/bin-check.jpg)
#    로봇 없이 목표 확인: tools/real_mission.sh plan   -> learning_runs/mission-plan.png
# 4) 순찰 (구역 위치를 몰라도 됨): 정지점마다 그리퍼를 들고 고개를 숙여 9방향(40도씩)으로 한 바퀴 둘러보고,
#    쓰레기(캔/PET/종이팩)만 골라 다가가 집어 수거함에 넣음. X 테이프, 상자, 벽, 수거함 안 물건, 줄자 같은 건 무시.
#      tools/real_mission.sh patrol --plan-only   로봇 없이 정지점만 -> learning_runs/patrol-*/patrol-plan.png
#      tools/real_mission.sh patrol --look-only   둘러보기만 (집으러 가지 않음, 처음 시험용)
#      tools/real_mission.sh patrol               둘러보다 새 물품이 보이면 바로 물음 (Enter=지금 집고 남은 방향 이어서,
#                                                  l=다 둘러본 뒤에, s=건너뛰기, q=끝)
#      tools/real_mission.sh patrol --auto        멈추지 않고 끝까지 (--rounds 2 = 정지점을 두 바퀴까지)
#    결과: learning_runs/patrol-<시각>/ (mission.jsonl, patrol-map.png, r<바퀴>-stop<번호>/view*.jpg, summary.json)
#      tools/real_mission.sh patrol --detector    탐지 모드: 둘러보기 화면을 물품 탐지기(YOLO)로도 판정하고, 정지점 사이를
#                                                  달리는 동안 Pi 카메라로 계속 탐지해서 물품을 보면 멈춰 손목 카메라로 확인
#                                                  (Pi에서 tools/pi_camera_node.py 실행 필요)
#      tools/real_mission.sh patrol --detector --student v12
#                                                  VLA v12: 눕힌 물품은 도킹 위치 5 cm 앞, 세운 물품은 도킹 위치에서 넘김(전진 한도 5 cm)
#                                                  (자세는 YOLO 판정, 눕힘은 차체 회전 한도 8도). run에도 같은 옵션
# 5) 탐지만 (주행은 Nav2 목표나 teleop로 따로): Pi 카메라 영상에 탐지기를 계속 돌려 지도 위에 물품을 표시
#      tools/real_mission.sh detect [--log DIR]   RViz: MarkerArray /item_detector/markers, Image /item_detector/image
#                                                  창도 같이 뜸: 탐지 영상 + 위에서 본 트랙과 목록(NOVIEW=1이면 안 띄움)
#      tools/real_mission.sh view                 그 창만 (이미 돌고 있는 detect에 붙음)
# 6) 탐지기 실물 데이터 촬영: tools/real_mission.sh capture --items pack=lying [can=upright ...] (tools/capture_detect.py)
set -eo pipefail
ASSETS=$(cd "$(dirname "$0")/.." && pwd)
BASE_MAP=$HOME/waffle_mpx/maps/project3_arena.yaml
BINS_MAP=$HOME/waffle_mpx/maps/project3_arena_bins.yaml
if [ -z "${MAP:-}" ]; then
  if [ -f "$BINS_MAP" ]; then MAP=$BINS_MAP; else MAP=$BASE_MAP; fi
fi
set +u
source ~/waffle_mpx/src/tools/lyrical_env.bash >/dev/null 2>&1
export ROS_DOMAIN_ID=51
# UDP only: a ROS process killed hard (SIGKILL) leaves Fast DDS shared-memory locks behind, and every new node on this PC
# then hangs in create_node (2026-12-07 17:05). The robot is on Wi-Fi anyway, so shared memory buys nothing here.
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# sikpi.local is found by mDNS (multicast), which the Wi-Fi drops now and then: 2026-12-11 one lookup failed while the
# Pi answered ping. Try a few times, then keep the peer file of the last run (the Pi's address rarely changes).
PI_HOST=${PI_HOST:-sikpi.local}
PEER=~/.ros/fastdds_peer.xml
found=
for try in 1 2 3; do
  if ~/.ros/make_fastdds_peer.sh "$PI_HOST" 51 "$PEER" 2>/dev/null; then found=1; break; fi
  sleep 1
done
if [ -n "$found" ]; then
  export FASTDDS_DEFAULT_PROFILES_FILE=$PEER
elif last=$(grep -o -m1 '<address>[0-9.]*' "$PEER" 2>/dev/null | cut -d'>' -f2) && [ -n "$last" ] \
     && ping -c 2 -W 2 "$last" >/dev/null 2>&1; then
  echo "$PI_HOST 이름을 못 찾았지만 지난번 주소 $last 가 응답해서 그대로 씁니다."
  export FASTDDS_DEFAULT_PROFILES_FILE=$PEER
else
  echo "$PI_HOST 주소를 못 찾았습니다. 로봇이 켜져 있고 PC와 같은 와이파이에 있는지 확인하세요."
  echo "이름(mDNS)이 안 되는 와이파이면 Pi IP를 직접 주세요: PI_HOST=<Pi IP> tools/real_mission.sh ..."
  case " $* " in " plan "*|*" --plan-only "*) ;; *) exit 1 ;; esac
fi
case "${1:-}" in
  nav2)
    shift
    exec ros2 launch "$ASSETS/tools/filtered_navigation.launch.py" map:="$MAP" profile:=mission rviz:=true "$@" ;;
  calibrate)
    shift
    exec python3 "$ASSETS/learning/mission.py" calibrate --map "$BASE_MAP" --bins-map "$BINS_MAP" "$@" ;;
  plan|run|patrol)
    exec python3 "$ASSETS/learning/mission.py" "$@" ;;
  detect)
    shift
    if [ "${NOVIEW:-0}" != 1 ] && [ -n "${DISPLAY:-}" ]; then
      python3 "$ASSETS/tools/detect_view.py" &        # system python3: its OpenCV has a window, the venv's has not
      VIEW=$!
      trap 'kill $VIEW 2>/dev/null || true' EXIT
    fi
    export PYTHONPATH="$HOME/waffle_mpx/.detect-deps:$PYTHONPATH"
    ~/IsaacLab-course/.venv/bin/python "$ASSETS/learning/detect_node.py" "$@" ;;
  view)
    shift
    exec python3 "$ASSETS/tools/detect_view.py" "$@" ;;
  capture)
    shift
    exec python3 "$ASSETS/tools/capture_detect.py" "$@" ;;
  *)
    sed -n '2,39p' "$0"; exit 1 ;;
esac
