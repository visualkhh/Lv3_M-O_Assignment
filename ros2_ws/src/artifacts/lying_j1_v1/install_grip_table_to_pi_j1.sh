#!/usr/bin/env bash
# PC에서 실행: 집기 묶음을 Pi ~/p3_demo_search/에 설치한다(Lv3 승인본만). 12-11 J1-DIAG-01: f1fd0b1a + lying_j1.py. 바꾸는 파일은 먼저 Pi backup_<시각>/에 복사.
#   search_spin.py · nav_seen.py · auto_teach.py · gripper_tip_table_v1.json · bin_tags.json(수거함 태그 표)
#   orbit_auto_roi.py(C2) · camera_scale.py — 12-10 팀 규격 640x360: search_spin이 이 폴더 것을 먼저 씀(640x480은 결과 그대로, R1)
#   make_demo_launch.py(480 집기 launch, Pi 카메라 relay 뺌) · make_demo_launch_360.py(팀 규격 640x360/424x240@30 집기 launch)
# Pi에서 두 생성기를 돌리고, 480 launch는 옛 것과 Pi 카메라 relay 줄만 다른지 확인한다(다르면 옛 것으로 되돌리고 멈춤).
# 사용: bash pi/install_grip_table_to_pi.sh   (Pi 주소 P3_PI, 기본 pa23@pa23.local)
set -euo pipefail
PI="${P3_PI:-pa23@pa23.local}"
HERE="$(cd "$(dirname "$0")" && pwd)"
L13="$(cd "$HERE/../.." && pwd)"
# [12-09 17시] pgrep -f "search_spin.py"는 ssh가 띄운 bash 자기 명령줄에 걸려 항상 "실행 중"이었다 → [s] 괄호로 자기 일치 제거
if ssh "$PI" 'pgrep -f "[s]earch_spin\.py|[g]ripper_map\.py|[a]uto_teach\.py" >/dev/null'; then echo "Pi에서 search_spin·gripper_map·auto_teach가 실행 중 → 설치 안 함"; exit 1; fi
FILES=("$HERE/search_spin.py" "$HERE/nav_seen.py" "$HERE/gripper_tip_table_v1.json" "$HERE/auto_teach.py" "$HERE/bin_tags.json"
       "$L13/orbit_auto_roi.py" "$L13/camera_scale.py" "$HERE/make_demo_launch.py" "$HERE/make_demo_launch_360.py"
       "$HERE/yolo_check.py"   # 12-10 밤 YOLO-LINK-01: search_spin이 import(빠지면 시작 안 됨)
       "$HERE/lying_grasp.py" "$HERE/lying_pick.py"   # 12-10 밤 TRASH-GRASP O4: search_spin이 import(--shape measured일 때만 씀, 빠지면 시작 안 됨)
       "$HERE/roam_mem.py"   # 12-11 ROAM-SEARCH-01 (a): search_spin이 import(--mem일 때만 씀, 빠지면 시작 안 됨)
       "$HERE/lying_j1.py")   # 12-11 J1-DIAG-01: search_spin이 import(--lying-j1일 때만 씀, 빠지면 시작 안 됨)
BK="backup_$(date +%y%m%d%H%M%S)"
ssh "$PI" "set -e; cd ~/p3_demo_search; mkdir -p $BK/demo_bringup
for f in search_spin.py nav_seen.py gripper_tip_table_v1.json auto_teach.py bin_tags.json orbit_auto_roi.py camera_scale.py make_demo_launch.py make_demo_launch_360.py yolo_check.py lying_grasp.py lying_pick.py roam_mem.py lying_j1.py pi_pick_demo.launch.py start_pick_demo.sh pi_pick_demo_360.launch.py start_pick_demo_360.sh; do [ -e \$f ] && cp -p \$f $BK/ || true; done
for f in demo_bringup/*; do [ -f \$f ] && cp -p \$f $BK/demo_bringup/ || true; done
echo \"Pi 백업: ~/p3_demo_search/$BK\""
scp -q "${FILES[@]}" "$PI:p3_demo_search/"
echo "PC  SHA:"; for f in "${FILES[@]}"; do echo "  $(sha256sum "$f" | cut -c1-8) $(basename "$f")"; done
ssh "$PI" "set -e; cd ~/p3_demo_search
python3 -c 'import ast,sys;ast.parse(open(sys.argv[1]).read())' search_spin.py
python3 -c 'import sys; sys.path.insert(0, \".\"); import nav_seen, camera_scale, orbit_auto_roi as o, yolo_check, lying_grasp, lying_pick, roam_mem, lying_j1; assert hasattr(roam_mem, \"Mem\") and hasattr(lying_j1, \"run_j1\") and hasattr(o, \"grip_box\") and yolo_check.MODEL8 == \"826d588a\" and lying_grasp.O2_RESULTS_SHA == \"1a7dbf3a2d7e4010\"; print(\"import: nav_seen·camera_scale·orbit_auto_roi(C2) 됨\"); print(\"import: lying_grasp·lying_pick(O4)·lying_j1(J1) 됨\")'
want=\$(grep -o 'GRIP_TABLE_SHA256 = .[0-9a-f]*' search_spin.py | grep -o '[0-9a-f]\{64\}'); got=\$(sha256sum gripper_tip_table_v1.json | cut -c1-64)
[ \"\$want\" = \"\$got\" ] && echo '표 SHA = search_spin 상수: 일치' || { echo '표 SHA 불일치 → search_spin이 시작 거부함'; exit 1; }
python3 make_demo_launch.py >/dev/null
if [ -f $BK/pi_pick_demo.launch.py ]; then
  nd=\$(diff $BK/pi_pick_demo.launch.py pi_pick_demo.launch.py | grep -c '^[<>]' || true)
  if [ \"\$nd\" != 0 ] && ! diff $BK/pi_pick_demo.launch.py pi_pick_demo.launch.py | grep '^[<>]' | grep -v 'pi_cam_relay' | grep -q .; then echo \"480 launch: Pi 카메라 relay 줄만 바뀜(\$nd줄)\";
  elif [ \"\$nd\" = 0 ]; then echo '480 launch: 그대로(이미 relay 뺀 판)';
  else echo '480 launch: relay 말고 다른 줄도 바뀜 → 옛 것으로 되돌리고 멈춤'; cp -p $BK/pi_pick_demo.launch.py $BK/start_pick_demo.sh .; cp -p $BK/demo_bringup/* demo_bringup/; exit 1; fi
fi
python3 make_demo_launch_360.py
echo 'Pi  SHA:'; for f in search_spin.py nav_seen.py gripper_tip_table_v1.json auto_teach.py bin_tags.json orbit_auto_roi.py camera_scale.py make_demo_launch.py make_demo_launch_360.py yolo_check.py lying_grasp.py lying_pick.py roam_mem.py lying_j1.py pi_pick_demo.launch.py start_pick_demo.sh pi_pick_demo_360.launch.py start_pick_demo_360.sh demo_bringup/capture_robot_360.launch.py; do echo \"  \$(sha256sum \$f | cut -c1-8) \$f\"; done
df -m /dev/shm | tail -1 | awk '{print \"/dev/shm 여유 \" \$4 \" MB(자동 교사 회차 자료)\"}'"
