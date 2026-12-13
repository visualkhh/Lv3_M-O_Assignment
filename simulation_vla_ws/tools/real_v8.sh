#!/usr/bin/env bash
# 실물 로봇에서 학생 v8 시험 (PC에서 실행). 로봇(Pi) 쪽 bringup은 먼저 띄워 둡니다:
#   ssh sik@sikpi.local
#   ROS_DOMAIN_ID=51 FASTDDS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_peer.xml ros2 launch turtlebot3_manipulation_bringup \
#     robot.launch.py mode:=hardware project3_cameras:=true opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 gripper_current:=50
#
# 사용법 (PC, 비상정지는 손에):
#   tools/real_v8.sh                 집기 지시 입력 -> 정밀 도킹 -> v8 집기. 물품은 차체 범퍼 앞 30~40 cm에 배치
#   NODOCK=1 tools/real_v8.sh        도킹 없이 바로 집기. 물품을 손으로 준비 자세 앞에 둠(placement_view로 확인).
#                                    일부러 2~3 cm, 5~9도 비껴 두면 v8이 이미지로 보정하는지 볼 수 있음
#   DRY=1 tools/real_v8.sh           팔은 VLA 보기 자세(준비 자세)까지만, 학생 예측만 기록(/learning/predicted_action)
#                                    NODOCK·DRY는 보기 자세 도착 후 물품을 놓고 Enter를 누르면 VLA 시작
#   ITEM=paper_pack tools/real_v8.sh 종이팩을 찾아 도킹
#   INSTRUCTION="누운 캔을 집어" tools/real_v8.sh     화면에서 지정한 물품을 찾아 도킹
#   INSTRUCTION="누워 있는 캔을 집어 들어 올려" NODOCK=1 tools/real_v8.sh   도킹 없이 VLA에 지시문 전달
#   CKPT=~/waffle_mpx/learning_runs/p3-student-v7.pt tools/real_v8.sh       v7과 비교
#   ITEM_LEFT=.015 tools/real_v8.sh  정밀 도킹이 물품을 그리퍼 축 왼쪽에 두기(기본 0). 실물 v8은 joint1을 거의 안 돌려
#                                    (교사 +2.8~3.2도, VLA -0.9~+0.8도) 왼쪽 1.5 cm가 그대로 좌우 오차가 됨: 누운 캔은 19 mm
#                                    어긋나 손가락이 캔 위에 걸려 15 mm에서 멈춤(2026-12-06 15:16)
#   SPEED=0.3 tools/real_v8.sh       관절 속도 제한 rad/s (기본 0.6)
# 구간: [코드] 점검 -> [코드] 정밀 도킹 -> [코드] 준비 자세 -> [VLA] 12.5 s 집기(시작 "또로롱", 끝 "롱로또")
#       -> [코드] 준비 자세로 옮기고 접기. VLA 구간에도 코드는 속도·관절 한계, 바닥 보호, 처짐 보정, 그리퍼 전류 감시만 함.
#       VLA가 그리퍼를 닫으려 하면 [코드] 도착 대기: 목표를 VLA 요청보다 6 mm 앞(같은 높이)으로 잡고, 실제 손끝이 그
#       10 mm 안에 올 때까지 그리퍼를 열어 두고 팔 명령을 보정(최대 6 s, 끄기: ros_student --arrival-tol 0).
#       2026-12-06 첫 실물 v8이 목표보다 46 mm 낮게 닫아서; 세운 캔은 중심보다 11 mm 앞에서 닫아 미끄러져서.
#       [코드] 정지 감지 닫기: VLA가 손가락을 바닥 높이(25 mm 아래)에 둔 채 1.5 s 멈추고 그리퍼를 안 닫으면 그 자리에서
#       닫음(누운 물품: 팔이 처져 바닥에 닿은 채 VLA가 닫지 않았음. 끄기: ros_student --stall-close 0).
#       [코드] 느린 주행 보정(주행하는 VLA, v9): 카펫에서 멈춰 있는 느린 주행 명령을 최소 속도 펄스로 채움
#       (real_arm.BaseDeadband, 끄기: ros_student --base-min-speed 0 0).
#       잡는 중(도착 대기·닫는 중 접촉 전)이면 VLA 구간을 최대 10 s 늘림: 닫는 도중 끝나 전류 제한이 풀리면 그리퍼 모터가 꺼짐.
# 끝나면 결과(s/d/m/f)와 메모를 물어 learning_runs/real-results.csv 에 쌓습니다. 기록: learning_runs/v8-real-<시각>/.
# v9 학습이 GPU를 같이 써도 됩니다(v8 추론 약 80 ms, GPU 메모리 약 1 GB, 2026-12-06 측정).
set -eo pipefail
ASSETS=$(cd "$(dirname "$0")/.." && pwd)
R=$HOME/waffle_mpx/learning_runs
CKPT=${CKPT:-$R/p3-student-v8.pt}
TAG=$(basename "$CKPT" .pt | sed 's/^p3-student-//')
[ -f "$CKPT" ] || { echo "체크포인트 없음: $CKPT"; exit 1; }

set +u
source ~/waffle_mpx/src/tools/lyrical_env.bash >/dev/null 2>&1
export ROS_DOMAIN_ID=51
if ~/.ros/make_fastdds_peer.sh sikpi.local 51 ~/.ros/fastdds_peer.xml; then
  export FASTDDS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_peer.xml
else
  echo "sikpi.local 주소를 못 찾았습니다. 로봇이 켜져 있고 같은 와이파이(PA_Group2_5G)에 있는지 확인하세요."; exit 1
fi

say() { printf '\n== %s\n' "$*"; }
fail=0
say "점검 1/4: 로봇 토픽 (도메인 51)"
topics=$(timeout 15 ros2 topic list 2>/dev/null || true)
for t in /joint_states /camera/color/image_raw/compressed /arm_controller/joint_trajectory /gripper_controller/joint_trajectory /odom; do
  if grep -qx "$t" <<< "$topics"; then echo "  ok  $t"; else echo "  없음 $t"; fail=1; fi
done
[ $fail = 0 ] || { echo "로봇 bringup이 안 보입니다. 스크립트 맨 위의 Pi 쪽 명령을 먼저 띄우세요."; exit 1; }

say "점검 2/4: 관절·그리퍼 상태"
js=$(timeout 10 ros2 topic echo --once /joint_states 2>/dev/null || true)
python3 - "$js" <<'EOF' || fail=1
import sys, re
text = sys.argv[1]
names = re.search(r'name:\n((?:- .*\n)+)', text); pos = re.search(r'position:\n((?:- .*\n)+)', text)
if not names or not pos:
    print('  /joint_states를 읽지 못했습니다'); sys.exit(1)
d = dict(zip([n[2:].strip() for n in names.group(1).splitlines()], [float(p[2:]) for p in pos.group(1).splitlines()]))
g = d.get('gripper_left_joint')
print('  ' + ', '.join(f'{k} {v:+.3f}' for k, v in d.items() if k.startswith(('joint', 'gripper_left'))))
if g is not None and g < -0.010:
    print(f'  그리퍼가 {g*1000:.1f} mm (한계 -10 mm 아래): gripper_controller가 안 떴을 수 있습니다. 손가락을 손으로 몇 mm 벌리고 bringup을 다시 띄우세요.')
    sys.exit(1)
EOF
[ $fail = 0 ] || exit 1

say "점검 3/4: 영상 나이 (PC 시각 - 카메라 영상 시각; VLA는 -0.1~0.45 s 밖의 영상을 버림)"
# ssh로 Pi 시각을 읽으면 접속 시간(1 s 이상)이 섞여 시계가 1.2 s 어긋나 보였음(2026-12-06). 실제 판정과 같은 값을 잰다.
age=$(timeout 20 python3 - <<'PYEOF'
import time, statistics, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
rclpy.init(); node = rclpy.create_node('image_age_check'); ages = []
node.create_subscription(CompressedImage, '/camera/color/image_raw/compressed',
                         lambda m: ages.append(time.time() - (m.header.stamp.sec + m.header.stamp.nanosec*1e-9)), qos_profile_sensor_data)
end = time.time() + 4
while time.time() < end and len(ages) < 40:
    rclpy.spin_once(node, timeout_sec=.2)
print(f'{statistics.median(ages):+.3f} {min(ages):+.3f} {max(ages):+.3f} {len(ages)}' if ages else 'nan')
PYEOF
)
read -r med lo hi n <<< "$age"
if [ -z "$med" ] || [ "$med" = nan ]; then
  echo "  4초 동안 압축 영상을 못 받았습니다. 카메라 노드와 jpeg_quality(60)를 확인하세요."
  read -rp "  그래도 계속할까요? [y/N] " a; [ "$a" = y ] || exit 1
else
  echo "  영상 나이 중앙값 ${med} s (최소 ${lo}, 최대 ${hi}, ${n}장)"
  if ! python3 -c "import sys; sys.exit(0 if -.1 <= float('$med') < .35 else 1)"; then
    echo "  범위를 벗어났습니다: PC와 Pi 시계가 어긋났을 수 있습니다 (양쪽 timedatectl / chronyc tracking 확인)."
    read -rp "  그래도 계속할까요? [y/N] " a; [ "$a" = y ] || exit 1
  fi
fi

say "점검 4/4: GPU"
nvidia-smi --query-gpu=memory.free,utilization.gpu --format=csv,noheader | sed 's/^/  여유 메모리, 사용률: /'

DOCK_LOG=
if [ -z "${NODOCK:-}" ]; then
  item=${ITEM:-auto}
  instruction=${INSTRUCTION:-}
  if [ -z "$instruction" ] && [ "$item" != auto ]; then
    instruction=$item
  elif [ -z "$instruction" ] && [ -t 0 ]; then
    read -rp "무엇을 집을까요? 예) 누운 캔을 집어 (Enter: 정면의 물품 자동 선택) > " instruction || exit 1
  fi
  TARGET=()
  [ -z "$instruction" ] || TARGET=(--instruction "$instruction")
  say "[코드] 정밀 도킹: 깊이 카메라로 물품 위치·종류를 찾고(규칙), 차체를 잡기 위치로 주행 (VLA 아님)"
  echo "   물품을 범퍼 앞 30~40 cm에 두었는지 확인. 주행 전에 묻습니다: Enter=이동, 다른 입력=취소"
  mkdir -p "$R"
  DOCK_LOG=$(mktemp -d "$R/dock-$(date +%Y%m%d-%H%M%S)-XXXXXX")
  python3 "$ASSETS/learning/precise_dock.py" --item "$item" "${TARGET[@]}" --arm --execute \
    --item-left "${ITEM_LEFT:-0}" --log "$DOCK_LOG" \
    || { echo "도킹을 취소했거나 끝내지 못해서 VLA를 시작하지 않습니다."; exit 1; }
  FROM=(--from-dock "$DOCK_LOG/dock.jsonl")
else
  FROM=()
  [ -z "${INSTRUCTION:-}" ] || FROM=(--instruction "$INSTRUCTION")
fi

TRACE=$R/$TAG-real-$(date +%m%d-%H%M%S)
say "[코드 -> VLA] 학생 $TAG ($( [ -n "${DRY:-}" ] && echo '예측만' || echo '실행' )) -> $TRACE"
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages:$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1
EXEC=(--execute); [ -n "${DRY:-}" ] && EXEC=(--move-ready)
# 손으로 놓을 때(NODOCK, DRY)는 팔이 VLA 보기 자세(준비 자세)에 간 뒤 Enter를 기다렸다가 VLA를 시작한다.
WAIT=(); { [ -n "${NODOCK:-}" ] || [ -n "${DRY:-}" ]; } && WAIT=(--wait-enter)
~/IsaacLab-course/.venv/bin/python "$ASSETS/learning/ros_student.py" --policy "$CKPT" "${FROM[@]}" --compressed \
  "${EXEC[@]}" "${WAIT[@]}" --joint-speed "${SPEED:-.6}" --trace "$TRACE" ${STUDENT_ARGS:-}

say "기록: $TRACE (프레임, trace.jsonl, run.json)"
if [ -n "${DOCK_LOG:-}" ]; then
  echo "같은 도킹의 교사 계획과 비교: python3 $ASSETS/learning/compare_grasp.py --student $TRACE --dock $DOCK_LOG"
fi
