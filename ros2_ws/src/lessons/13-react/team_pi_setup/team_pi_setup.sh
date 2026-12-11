#!/bin/bash
# 팀원 로봇 Pi 처음 준비(PC에서 실행, 2-0 diff·colcon build 뒤). AUTO_TEACH_COMMANDS_TEAM.md §2 "2-1".
# 하는 일(순서대로, 하나라도 실패하면 멈춤):
#  1 Pi 확인: 로봇 23 Pi면 거부, launch·ros2_control 실행 중이면 거부, ~/arm_poses.json 있어야 함
#  2 사본 복사: R6 overlay 원본·v2t 드라이버 원본·런타임·p3_demo_search·펴기용 v13m 묶음(+ 빌드 스크립트)
#  3 로봇 23 경로·기록 맞춤(pi_home_fix.py: SDK 검토 경로·capture_env overlay·R6 빌드 전 기록)
#  4 R6 overlay 빌드 → 5 v2t 드라이버 빌드(이미 빌드됐으면 건너뜀)
#  6 사본 뒤 바뀐 파일 덮어쓰기 + 설치 스크립트(launch를 이 Pi 경로로 다시 만듦)
#  7 ROS 도메인을 ROBOT_DOMAIN으로
# 로봇을 움직이지 않음(포트·노드 안 씀). 펴기·launch는 §3에서 사람이 함.
set -e -o pipefail
: "${P3_PI:?P3_PI(예: pa24@pa24.local) 필요}"; : "${ROBOT_DOMAIN:?ROBOT_DOMAIN(내 로봇 번호) 필요}"; : "${R:?R(clone의 ros2_ws/src) 필요}"
[[ "$ROBOT_DOMAIN" =~ ^[0-9]+$ && "$ROBOT_DOMAIN" != 23 ]] || { echo "멈춤: ROBOT_DOMAIN은 23이 아닌 숫자"; exit 1; }
S=$R/artifacts/pi_runtime_snapshot_20261210; P=$R/lessons/13-react/demo_nav_pick_test_20261207/pi; T=$R/lessons/13-react/team_pi_setup
for f in $S/p3_capture_release_v13m/SHA256SUMS $R/artifacts/r6_capture_overlay_v2t/pi/p0p4_overlay_build_v2t.sh $T/pi_home_fix.py $P/install_grip_table_to_pi.sh; do
  [ -f "$f" ] || { echo "멈춤: 저장소에 없음 $f"; exit 1; }; done
(cd $S/p3_capture_release_v13m && sha256sum -c --quiet SHA256SUMS) || { echo "멈춤: v13m 묶음 SHA 다름"; exit 1; }

echo "== 1 Pi 확인"
PH=$(ssh "$P3_PI" 'echo $HOME')
[ "$PH" != /home/pa23 ] || { echo "멈춤: 로봇 23 Pi입니다(이 스크립트는 팀원 Pi 전용)"; exit 1; }
ssh "$P3_PI" '! pgrep -x ros2_control_no >/dev/null && ! pgrep -f "[r]os2 launch" >/dev/null' || { echo "멈춤: Pi에서 launch·ros2_control이 실행 중 — 끄고 다시"; exit 1; }
ssh "$P3_PI" 'test -f ~/arm_poses.json && cat ~/arm_poses.json' || { echo "멈춤: Pi에 ~/arm_poses.json(내 로봇 영점)이 없음 — 캔 담당에게"; exit 1; }
scp -q $T/pi_home_fix.py $P3_PI:.pi_home_fix_check.py
ssh "$P3_PI" 'python3 - <<"PY"
import importlib.util, sys
s = importlib.util.spec_from_file_location("f", __import__("os").path.expanduser("~/.pi_home_fix_check.py")); f = importlib.util.module_from_spec(s); s.loader.exec_module(f)
f.check_zero(); print("\n".join(f.msgs))
PY
r=$?; rm -f ~/.pi_home_fix_check.py; exit $r' || { echo "멈춤: 영점 확인 실패(위 줄)"; exit 1; }   # Lv3 (a): r23 영점과 같으면 zero_check.json 없이는 멈춤
ssh "$P3_PI" 'test -f ~/waffle-mpx-lyrical/install/setup.bash' || { echo "멈춤: ~/waffle-mpx-lyrical/install 없음 — 2-0 colcon build 먼저"; exit 1; }

echo "== 2 사본 복사"
cd $S
ssh "$P3_PI" 'mkdir -p ~/p3_capture_overlay_v2t'   # rsync는 마지막 폴더만 만듦(없으면 src 복사 실패)
rsync -a --ignore-existing p3_r6_frames_v3_20261203/ $P3_PI:p3_r6_frames_v3_20261203/
rsync -a $R/artifacts/r6_capture_overlay_v2t/src/ $P3_PI:p3_capture_overlay_v2t/src/
scp -q $R/artifacts/r6_capture_overlay_v2t/pi/p0p4_overlay_build_v2t.sh $P3_PI:p3_capture_overlay_v2t/
rsync -a p3_capture_runtime_v13l/ $P3_PI:p3_capture_runtime_v13l/
rsync -a --exclude pi_pick_demo.launch.py --exclude start_pick_demo.sh --exclude pi_pick_demo_360.launch.py --exclude start_pick_demo_360.sh p3_demo_search/ $P3_PI:p3_demo_search/
rsync -a p3_capture_release_v13m/ $P3_PI:p3_capture_release_v13m/
scp -q $T/pi_home_fix.py $P3_PI:p3_capture_release_v13m/
# R6 overlay 메시 16개(빌드 입력, 사본에서 뺀 것): 13개는 이 Pi 수업 저장소(da12a58)에 같은 SHA, project3_* 3개는 수업 저장소 8042260부터라 이 저장소에서
scp -q $T/meshes/mount/project3_*.stl $P3_PI:p3_capture_release_v13m/
ssh "$P3_PI" 'set -e; M=~/p3_r6_frames_v3_20261203/src/turtlebot3_manipulation_description/meshes; W=~/waffle-mpx-lyrical/turtlebot3_manipulation_description/meshes
  cd ~/p3_r6_frames_v3_20261203; while read -r h p; do d=${p#src/turtlebot3_manipulation_description/meshes/}; mkdir -p "$M/$(dirname "$d")"
    n=$(basename "$d"); if [[ $n == project3_* ]]; then cp ~/p3_capture_release_v13m/$n "$M/$d"; else cp "$W/$d" "$M/$d"; fi; done < MESH_SHA256_on_pi.txt
  sha256sum -c --quiet MESH_SHA256_on_pi.txt && echo "R6 메시 16개 SHA 일치" || { echo "멈춤: 메시 SHA 다름"; exit 1; }'

echo "== 3 로봇 23 경로·기록 맞춤"
ssh "$P3_PI" 'python3 ~/p3_capture_release_v13m/pi_home_fix.py'

echo "== 4 R6 overlay 빌드(이미 됐으면 건너뜀)"
ssh "$P3_PI" 'set -e; cd ~/p3_r6_frames_v3_20261203; if [ -d install ]; then echo "이미 빌드됨"; else
  source /opt/ros/lyrical/setup.bash; source ~/waffle-mpx-lyrical/install/setup.bash
  python3 build_r6_overlay_inactive.py ~/p3_r6_frames_v3_20261203 --execute | tail -5; test -f install/setup.bash; fi'

echo "== 5 v2t 드라이버 빌드(이미 됐으면 건너뜀)"
ssh "$P3_PI" 'set -e; cd ~/p3_capture_overlay_v2t; if [ -f install/local_setup.bash ]; then echo "이미 빌드됨"; else
  bash p0p4_overlay_build_v2t.sh >/dev/null; grep -v "^== " p0p4_v2t.log | grep -E "STOP|FAILED|not found" && { echo "멈춤: v2t 빌드 로그 확인 ~/p3_capture_overlay_v2t/p0p4_v2t.log"; exit 1; }; test -f install/local_setup.bash; fi; echo "v2t 빌드 됨"'

echo "== 6 새 판 덮어쓰기·설치"
scp -q $P/unfold_only.sh $P/pi_exec_cont.py $P3_PI:p3_capture_runtime_v13l/
scp -q $P/smooth_arm_move.py $P3_PI:p3_demo_search/
ssh "$P3_PI" 'python3 ~/p3_capture_release_v13m/pi_home_fix.py'   # 다시 확인(같은 결과, SDK 4파일 일치·capture_env v2t)
P3_PI=$P3_PI bash $P/install_grip_table_to_pi.sh

echo "== 7 ROS 도메인 $ROBOT_DOMAIN"
ssh "$P3_PI" "sed -i 's/ROS_DOMAIN_ID=[0-9]*/ROS_DOMAIN_ID=$ROBOT_DOMAIN/' ~/p3_capture_runtime_v13l/capture_env.bash ~/p3_capture_runtime_v13l/capture_env_v2t.bash && grep -h ROS_DOMAIN_ID ~/p3_capture_runtime_v13l/capture_env*.bash"

echo "== 확인: 펴기 도구 준비(포트 안 엶)"
ssh "$P3_PI" 'source ~/p3_capture_runtime_v13l/capture_env.bash && cd ~/p3_demo_search && python3 -B -c "
import sys; sys.path.insert(0, \".\"); import smooth_arm_move as S
sys.path.insert(0, str(S.V13M)); import r6_capture_move, r6_pose_operator, opencr_readonly
from r6_pose_operator import load_reviewed_sdk; load_reviewed_sdk(S.V13M / \"reviewed_sdk_sources.json\")
ok, why = S.drive_mode_ok(); assert ok, why; print(\"펴기 import·SDK·Drive Mode 근거: 됨\")"'
cat <<'MSG'
== 끝. 그다음 꼭 볼 것
 1) 바퀴 방향: 첫 launch 뒤 차체를 받쳐 바퀴를 띄우고 --move 0.10(두 바퀴 앞)·--turn 30(왼쪽 뒤·오른쪽 앞)을 먼저 봅니다(명령서 2-0). 틀리면 Ctrl+C, opencr.cpp 부호는 고치지 않음.
 2) 그리퍼 표(A표 gripper_tip_table_v1.json 8a361a05)는 로봇 23 실측입니다. 내 그리퍼는 대응이 다를 수 있어 잡음·빈손 판정이 틀릴 수 있습니다 → MEAS-GRIP 재측정 권장(캔 담당에게).
 3) 첫 펴기는 팔 아래를 손으로 받친 채. 그다음 §3 순서대로.
MSG
