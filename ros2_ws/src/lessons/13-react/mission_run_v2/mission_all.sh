#!/bin/bash
# MISSION-ALL-01(12-11 밤 사용자 "계속 터미널 4개씩 여는거 힘든데 하나의 실행파일로 만들어줄순없나? 배포할때처럼")
# VOICE-MODE-01(사용자 "STT 쓰는 모드 안쓰는 모드 둘로 나누자"): `bash mission_all.sh` = 키보드 모드, `bash mission_all.sh voice` = 말 모드(4번 탭 llm_mission --voice, 키보드도 됨).
# PC에서 `bash mission_all.sh` 한 번 → 창 하나에 탭 4개를 순서대로 띄움. 하는 일은 명령서 1~4번과 같음(새 로봇 동작 없음):
#   1 Pi   : (물어보고) 팔 펴기 unfold_only.sh → 정상 끝나면 640×360 launch start_pick_demo_360.sh (이미 launch가 켜져 있으면 둘 다 건너뜀)
#   2 감시 : arm_watch.py            ─┐ 1번 탭이 펴기를 끝내고(또는 launch가 이미 켜져 있고)
#   3 YOLO : yolo_item/run_node.sh   ─┤ PC에서 /joint_states가 보일 때 시작
#   4 대화 : mission_run_v2/llm_mission.py ┘ (YOLO는 10 s 더 기다림)
# MISSION-BAG-01(12-12 사용자 "미션 실행에 bag녹화 붙이기와 붙이지 않기 모두 존재", 팀 이슈 #5): 끝에 bag을 붙이면 5번 탭이 PC에서 ros2 bag record.
#   bash mission_all.sh bag  /  bash mission_all.sh voice bag   (bag 없으면 지금과 똑같음)
#   5 bag : 1번 탭 준비 뒤 ~/bags/mission_<시각>/ 에 mcap 녹화(PC 디스크, 아무것도 발행 안 함) + mission_event_pub.py가
#           새 talk.jsonl·mission.jsonl 줄을 /mission/event(String)로 냄. 4번 탭이 끝나면(q) 또는 5번 탭 Ctrl+C면 멈추고
#           bag_info.txt·README_bag.txt·records/(talk·mission jsonl, Pi pick_*.json·console_*.log)를 같은 폴더에 모음.
#   깊이 영상까지 넣으려면 P3_BAG_DEPTH=1 (Pi 압축 부하·Wi-Fi 대역 때문에 기본은 컬러만).
#   bag 영상 주기는 P3_BAG_FPS(기본 15, 사용자 12-12 "15fps로 해도 돼, 더 낮게 해도 돼"). 카메라 launch는 30 그대로라 미션 입력은 같고,
#   PC mission_bag_throttle.py가 골라 /mission_bag/… 로 다시 낸 것을 녹화한다. P3_BAG_FPS=30이면 원래 토픽을 그대로 녹화.
# MEASURE-1212(12-12 사용자 "추가 측정 … 명령어만 줘"): `bash mission_all.sh measure [bag]` = 4번 탭을 LLM 대화 대신 '측정' 셸로 엶.
#   측정 셸에서 measure_v1/find_check.py(찾기만 --rounds 1: 바퀴는 제자리 회전만, 팔은 잘린 의심 때 j4 −0.20 보기·복귀)를 장면마다 실행. exit로 끝내면 bag도 멈춤. LLM은 안 띄움(실제 미션 때만).
# 끝낼 때: 팔을 손으로 받친 뒤 4번 탭 q → 1번 탭 Ctrl+C(launch 끝나면 팔 토크 꺼짐). 창을 그냥 닫으면 launch도 끝나니 받친 뒤 닫는다.
set -uo pipefail
P=${P3_PI:-pa23@pa23.local}
R=${P3_ROOT:-$HOME/waffle-mpx-lyrical}
L=$R/lessons/13-react
MARK=${XDG_RUNTIME_DIR:-/tmp}/mission_all
SELF=$(readlink -f "$0")
ROSENV="source $R/tools/lyrical_env.bash >/dev/null && export ROS_DOMAIN_ID=23 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/cyclonedds/cyclonedds_rx.xml"

say() { printf '\n\033[1;36m[%s] %s\033[0m\n' "$1" "$2"; }

wait_ready() {   # 1번 탭 신호 + /joint_states 보일 때까지(무한 대기, Ctrl+C로 멈춤)
  local who=$1 n=0
  say "$who" "1번 탭(Pi 펴기·launch)을 기다림"
  until [ -e "$MARK/arm_ready" ]; do sleep 1; done
  say "$who" "PC에서 /joint_states가 보일 때까지 기다림(launch 뜨는 중)"
  until bash -c "$ROSENV && timeout 6 ros2 topic echo --once /joint_states >/dev/null 2>&1"; do
    n=$((n + 1)); [ $((n % 5)) -eq 0 ] && echo "  아직 안 보임 — 1번 탭 launch 확인(${n}번째)"; sleep 2
  done
  say "$who" "launch 확인 → 시작"
}

hold_tab() { say "$1" "끝남(종료 코드 $2). 이 탭은 열어 둠 — 닫아도 됨"; exec bash; }

MODE=${1:-open}
case "$MODE" in open|voice|bag|measure) MODE=open ;; esac
case "$MODE" in
open)
  rm -rf "$MARK" && mkdir -p "$MARK"
  for a in "$@"; do
    case "$a" in voice) touch "$MARK/voice" ;; bag) touch "$MARK/bag" ;; measure) touch "$MARK/measure" ;; open) ;;
      *) echo "모르는 인자: $a  (사용: bash $SELF [voice|measure] [bag])"; exit 2 ;; esac
  done
  if [ -e "$MARK/voice" ] && [ -e "$MARK/measure" ]; then echo "voice와 measure는 같이 못 씀"; exit 2; fi
  if [ -e "$MARK/voice" ] && [ ! -x "$HOME/git/BEOM/ai-style-mixer/.venv/bin/python" ]; then
    echo "말 모드에 필요한 ~/git/BEOM/ai-style-mixer/.venv 없음 → 키보드 모드: bash $SELF"; exit 1; fi
  [ -f "$L/mission_run_v2/llm_mission.py" ] || { echo "llm_mission.py 없음: $L/mission_run_v2"; exit 1; }
  if ! command -v gnome-terminal >/dev/null || [ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
    echo "gnome-terminal(화면)이 없어 탭을 못 엶 → 터미널 4개에서 각각: bash $SELF pi | watch | yolo | talk  (bag이면 5번째: bag_rec)"; exit 1
  fi
  gnome-terminal --window --title='1 Pi 펴기·launch' -- bash "$SELF" pi
  sleep 0.5
  gnome-terminal --tab --title='2 팔 감시' -- bash "$SELF" watch
  gnome-terminal --tab --title='3 YOLO' -- bash "$SELF" yolo
  if [ -e "$MARK/measure" ]; then gnome-terminal --tab --title='4 측정' -- bash "$SELF" measure_tab
  else gnome-terminal --tab --title='4 미션 대화' -- bash "$SELF" talk; fi
  if [ -e "$MARK/bag" ]; then
    gnome-terminal --tab --title='5 bag 녹화' -- bash "$SELF" bag_rec
    echo "bag 녹화 켬: ${P3_BAG_DIR:-$HOME/bags}/mission_<시각>/ (남은 디스크 $(df -h --output=avail "$HOME" | tail -1 | tr -d ' '))"
  fi
  if [ -e "$MARK/voice" ]; then echo "말 모드: 탭 4개를 열었습니다. 1번 탭에서 펴기 질문에 답하세요."
  else echo "키보드 모드: 탭 4개를 열었습니다. 1번 탭에서 펴기 질문에 답하세요."; fi
  ;;
pi)
  say "1 Pi" "Pi($P) 연결 확인"
  until ssh -o ConnectTimeout=8 -o BatchMode=yes "$P" true 2>/dev/null; do
    echo "  Pi 연결 안 됨 — 전원·네트워크 확인 뒤 엔터(멈추려면 Ctrl+C)"; read -r _
  done
  if ssh "$P" "pgrep -af 'ros2 launch|start_pick_demo' | grep -v pgrep" ; then
    say "1 Pi" "launch가 이미 켜져 있음 → 펴기·launch 건너뜀(다른 탭은 바로 시작)"
    touch "$MARK/arm_ready"; hold_tab "1 Pi" 0
  fi
  if ssh "$P" "pgrep -af 'search_spin.py|r6_capture_move.py' | grep -v pgrep"; then
    say "1 Pi" "Pi에서 search_spin·펴기가 이미 실행 중 → 이 탭은 아무것도 안 함(그쪽을 먼저 끝내세요)"; hold_tab "1 Pi" 1
  fi
  printf '\n팔 펴기를 할까요? 접혀 있으면 y, 이미 펴져 있으면 n [Y/n] '; read -r ans
  if [ "${ans:-y}" != n ] && [ "${ans:-y}" != N ]; then
    say "1 Pi" "팔 펴기(unfold_only.sh) — 이상하면 Ctrl+C"
    ssh -t "$P" 'bash ~/p3_capture_runtime_v13l/unfold_only.sh'; rc=$?
    if [ $rc -ne 0 ]; then
      say "1 Pi" "펴기 실패(종료 $rc) → launch 안 켬. 팔 상태를 확인하세요(다른 탭은 계속 기다림)"; hold_tab "1 Pi" $rc
    fi
  fi
  touch "$MARK/arm_ready"
  say "1 Pi" "640×360 launch(start_pick_demo_360.sh) 켬 — 이 탭은 켜 둠. 끌 때는 팔을 받친 뒤 Ctrl+C"
  ssh -t "$P" 'bash ~/p3_demo_search/start_pick_demo_360.sh'; rc=$?
  say "1 Pi" "launch 끝남(종료 $rc) — 팔 토크가 꺼졌을 수 있음. 팔을 받쳐 주세요"
  rm -f "$MARK/arm_ready"; hold_tab "1 Pi" $rc
  ;;
watch)
  wait_ready "2 감시"
  cd "$L" && bash -c "$ROSENV && python3 arm_watch.py"; hold_tab "2 감시" $?
  ;;
yolo)
  wait_ready "3 YOLO"
  touch "$MARK/yolo_started"
  bash "$L/yolo_item/run_node.sh"; hold_tab "3 YOLO" $?
  ;;
talk)
  wait_ready "4 대화"
  until [ -e "$MARK/yolo_started" ]; do sleep 1; done
  say "4 대화" "YOLO 준비 10 s 기다림"; sleep 10
  cat <<'EOF'

  ─ 미션 대화 ─ 출발 ▶에 있으면 y. 그다음 물품을 말함(예: "콜라 세워져 있고, 초코에몽 누워 있어 다 치워"). 이상하면 Ctrl+C, 끝나면 q.
  ─ 끝낼 때: 팔을 받친 뒤 q → 1번 탭 Ctrl+C.
EOF
  if [ -e "$MARK/voice" ]; then
    echo "  ─ 말 모드: \"로봇\"이라고 부른 뒤 말하세요(키보드도 됨). 정지어로는 로봇이 멈추지 않습니다 — 멈출 땐 Ctrl+C."
    cd "$L/mission_run_v2" && python3 llm_mission.py --voice; rc=$?
    touch "$MARK/talk_done"; hold_tab "4 대화" $rc
  fi
  cd "$L/mission_run_v2" && python3 llm_mission.py; rc=$?
  touch "$MARK/talk_done"; hold_tab "4 대화" $rc
  ;;
measure_tab)
  wait_ready "4 측정"
  until [ -e "$MARK/yolo_started" ]; do sleep 1; done
  say "4 측정" "YOLO 준비 10 s 기다림"; sleep 10
  cat <<EOF

  ─ 측정 셸(바퀴는 그 자리 회전 한 바퀴까지만, 팔은 잘린 의심 때 j4만 숙였다 복귀) ─ 장면마다 한 줄씩. 결과 artifacts/measure_20261212/find_check.csv
    위치 오차 : python3 find_check.py --scene pos --item coke250 --x 0.60 --y 0.10
    대상 판단 : python3 find_check.py --scene normal|ambiguous|absent --item coke250
  ─ 끝나면 exit (bag을 켰으면 bag도 멈춤). 팔을 받친 뒤 1번 탭 Ctrl+C.
EOF
  bash --rcfile <(printf 'cd %q\nPS1="[측정] \\$ "\n' "$L/measure_v1"); rc=$?
  touch "$MARK/talk_done"; hold_tab "4 측정" $rc
  ;;
bag_rec)
  wait_ready "5 bag"
  # BAG-SPLIT(12-13 팀 문서 담당 "bag은 docs/results/bag에"): GitHub 파일 100 MB 상한 → mcap을 90 MB마다 나눔(P3_BAG_SPLIT 바이트, 0이면 안 나눔)
  STAMP=$(date +%Y%m%dT%H%M%S); OUT=${P3_BAG_DIR:-$HOME/bags}/mission_$STAMP
  mkdir -p "$(dirname "$OUT")"
  FPS=${P3_BAG_FPS:-15}
  if [ "$FPS" = 30 ]; then CAMC=/camera/color/image_raw/compressed; CAMD=/camera/aligned_depth_to_color/image_raw/compressed
  else CAMC=/mission_bag/color/image_raw/compressed; CAMD=/mission_bag/aligned_depth_to_color/image_raw/compressed; fi
  TOPICS="$CAMC /camera/color/camera_info /joint_states /odom /tf /tf_static /scan \
/robot_task /cmd_vel /arm_controller/joint_trajectory /gripper_controller/joint_trajectory \
/yolo_item/request /yolo_item/result /mission/event"
  [ "${P3_BAG_DEPTH:-0}" = 1 ] && TOPICS="$TOPICS $CAMD /camera/aligned_depth_to_color/camera_info"
  python3 "$L/mission_run_v2/mission_bag_health.py" before "$P" "$MARK/pi_health_before.json" || true   # Lv3 Q2: D2 pi_health 읽기만
  T0=$(date +%s.%N)
  say "5 bag" "녹화 시작 → $OUT (4번 탭이 끝나면 자동으로 멈춤, 먼저 멈추려면 이 탭 Ctrl+C)"
  bash -c "$ROSENV && exec ros2 bag record -s mcap -o '$OUT' --max-bag-size ${P3_BAG_SPLIT:-90000000} --disable-keyboard-controls --topics $TOPICS" &
  REC=$!
  sleep 3
  bash -c "$ROSENV && exec python3 '$L/mission_run_v2/mission_event_pub.py' --t0 $T0 --list-out '$MARK/bag_files.txt'" &
  EVP=$!
  THR=""
  if [ "$FPS" != 30 ]; then
    DARG=""; [ "${P3_BAG_DEPTH:-0}" = 1 ] && DARG=--depth
    bash -c "$ROSENV && exec python3 '$L/mission_run_v2/mission_bag_throttle.py' --fps $FPS $DARG" &
    THR=$!
  fi
  trap 'touch "$MARK/bag_stop"' INT
  until [ -e "$MARK/talk_done" ] || [ -e "$MARK/bag_stop" ]; do
    if ! kill -0 "$REC" 2>/dev/null; then say "5 bag" "녹화기가 먼저 끝남 — 이 회차는 bag이 없거나 일부만 있음"; break; fi
    sleep 1
  done
  say "5 bag" "녹화 멈춤 — 기록 정리"
  # 비대화형 bash의 & 자식은 INT를 무시하므로 TERM으로 끝냄(rosbag2는 TERM에도 mcap·metadata를 정상 마감 — 12-12 시험 확인)
  [ -n "$THR" ] && kill -TERM "$THR" 2>/dev/null
  kill -TERM "$EVP" 2>/dev/null; sleep 2
  kill -TERM "$REC" 2>/dev/null
  wait "$EVP" 2>/dev/null; wait "$REC" 2>/dev/null; [ -n "$THR" ] && wait "$THR" 2>/dev/null
  trap - INT
  if [ ! -d "$OUT" ]; then say "5 bag" "bag 폴더 없음($OUT) — 녹화 실패"; hold_tab "5 bag" 1; fi
  bash -c "$ROSENV && ros2 bag info '$OUT'" > "$OUT/bag_info.txt" 2>&1
  python3 "$L/mission_run_v2/mission_bag_health.py" after "$P" "$MARK/pi_health_before.json" "$OUT/pi_health.json" || true
  for t in $CAMC /mission/event /joint_states /tf /robot_task; do
    c=$(grep -o "Topic: $t | Type: [^|]*| Count: [0-9]*" "$OUT/bag_info.txt" | grep -o '[0-9]*$')
    echo "  $t: ${c:-0}개"; [ "${c:-0}" = 0 ] && echo "  ⚠ $t 이 0개 — 발제 재현에 필요한 토픽이 빠졌습니다(이유 확인)"
  done
  mkdir -p "$OUT/records"
  if [ -s "$MARK/bag_files.txt" ]; then
    while read -r f; do
      [ -n "$f" ] && [ -f "$f" ] && cp -p "$f" "$OUT/records/$(basename "$(dirname "$f")")_$(basename "$f")"
    done < "$MARK/bag_files.txt"
  fi
  for r in $(grep -ho '"report": "pick_[0-9T]*\.json"' "$OUT"/records/*mission.jsonl 2>/dev/null | sed 's/.*"\(pick_[0-9T]*\.json\)"/\1/' | sort -u); do
    scp -q "$P:p3_demo_search/reports/$r" "$OUT/records/" 2>/dev/null || echo "  Pi 보고서 못 가져옴: $r"
    c=${r/pick_/console_}; scp -q "$P:p3_demo_search/reports/${c%.json}.log" "$OUT/records/" 2>/dev/null || true
  done
  {
    echo "MISSION-BAG-01 녹화 $STAMP (PC, ROS_DOMAIN_ID 23). 깊이 포함: ${P3_BAG_DEPTH:-0}"
    echo "재생: ros2 bag play $OUT --clock   (다른 도메인에서 재생 권장: ROS_DOMAIN_ID=78)"
    echo "미션 사건: ros2 bag 안 /mission/event (talk.jsonl·mission.jsonl 줄 그대로). 원본 사본은 records/"
    echo "Pi 회차 ID = records/pick_<RUN_ID>.json 이름. Pi CPU·overrun(녹화 앞뒤) = pi_health.json"
    echo "카메라: launch는 30 그대로(미션 입력 같음). bag 영상 = $CAMC 를 ${FPS} fps로 녹화(PC에서 골라 냄, 사용자 12-12)"
  } > "$OUT/README_bag.txt"
  say "5 bag" "끝: $OUT  ($(du -sh "$OUT" | cut -f1))"; hold_tab "5 bag" 0
  ;;
*) echo "사용: bash $SELF [voice|measure] [bag]   (안에서 쓰는 역할: pi | watch | yolo | talk | measure_tab | bag_rec)"; exit 2 ;;
esac
