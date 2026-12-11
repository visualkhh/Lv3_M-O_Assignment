#!/usr/bin/env bash
# Pi(pak)에서: 명령서 AUTO_TEACH_COMMANDS_TEAM.md의 Pi 쪽 단계를 한 줄씩.
#   bash lessons-pi-auto-teach.sh unfold         # 3-1 팔 펴기 (launch 꺼진 상태, 팔 아래를 손으로 받치고)
#   bash lessons-pi-auto-teach.sh launch         # 3-2 집기 launch (창 1, 켜 둠)
#   bash lessons-pi-auto-teach.sh wheel          # 2-0 바퀴 방향 확인 (처음 한 번, launch 켠 뒤 창 2, 바퀴 띄우고)
#   bash lessons-pi-auto-teach.sh teach [회차]    # 3-6 자동 교사 (창 2), 기본 30회차, ITEM 기본 페트 라벨
set -eo pipefail
ITEM="${ITEM:-pokeball_soda220_label}"
stop() { echo "멈춤: $*"; exit 1; }

# 팔을 움직이는 단계 전에: 영점이 이 로봇 것인지(로봇 23 값 그대로면 zero_check.json 필요, 이슈 #2)
zero_ok() {
  [ -f ~/arm_poses.json ] || stop "~/arm_poses.json(팔 영점) 없음 — 이 로봇에서 재서 만든 뒤"
  python3 - <<'PY' || exit 1
import json, pathlib, sys
h = pathlib.Path.home()
d = json.load(open(h / 'arm_poses.json')); off = [d['_j1_front'], *d['_offsets']]
p = json.load(open(h / 'p3_capture_runtime_v13l/capture_profile.json'))['offsets']
r23 = [0.7563, 0.0245, 0.6243, 0.0276]
if any(abs(a - b) > 1e-9 for a, b in zip(off, p)):
    sys.exit(f'멈춤: arm_poses.json {off} != capture_profile.json {p}')
if all(abs(a - b) < 1e-9 for a, b in zip(off, r23)) and not (h / 'zero_check.json').exists():
    sys.exit('멈춤: 영점이 로봇 23 값 그대로이고 ~/zero_check.json 없음 — 이 로봇에서 직접 재서 맞춘 뒤')
print('영점', off)
PY
}

case "${1:-}" in
  unfold)
    zero_ok
    free=$(df -m / | awk 'NR==2{print $4}'); [ "$free" -ge 1000 ] || stop "디스크 여유 ${free} MB < 1000"
    exec bash ~/p3_capture_runtime_v13l/unfold_only.sh ;;
  launch)
    zero_ok
    exec bash ~/p3_demo_search/start_pick_demo_360.sh ;;
  wheel)
    source ~/p3_capture_runtime_v13l/capture_env_v2t.bash; cd ~/p3_demo_search
    read -r -p "차체를 받쳐 바퀴를 바닥에서 띄웠으면 엔터 (아니면 Ctrl+C) "
    set +e
    python3 search_spin.py --move 0.10; echo "종료 $? — 두 바퀴가 모두 앞으로 돌았나요? 아니면 Ctrl+C 하고 캔 담당에게"
    read -r -p "맞으면 엔터 → 회전 시험 "
    python3 search_spin.py --turn 30; echo "종료 $? — 왼쪽 뒤로·오른쪽 앞으로 돌았나요? (띄운 상태라 15로 끝나도 됨)" ;;
  teach)
    source ~/p3_capture_runtime_v13l/capture_env_v2t.bash; cd ~/p3_demo_search
    set +e
    ROS_LOG_DIR=/dev/shm/ros_log python3 auto_teach.py --episodes "${2:-30}" --item "$ITEM" --yolo; echo "종료 코드 $?" ;;
  *) sed -n '2,7p' "$0"; exit 2 ;;
esac
