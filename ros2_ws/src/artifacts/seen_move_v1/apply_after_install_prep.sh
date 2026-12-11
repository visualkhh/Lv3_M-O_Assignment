#!/bin/bash
# SEEN-MOVE-01 설치 순서(Lv3 조건부 승인, 「VLA 261210 4」). launch·auto_teach 꺼짐을 사용자가 확인한 뒤에만 돌린다.
# 1) 승인 후보를 공유 pi/와 공유 tests에 넣음  2) 87349677로 Pi 1회 설치  3) T7 INSTALLED 갱신  4) 미션 공유본 갱신
set -euo pipefail
R=/home/pa4/waffle-mpx-lyrical; L=$R/artifacts/seen_move_v1; D=$R/lessons/13-react/demo_nav_pick_test_20261207
[ "$(sha256sum $D/pi/search_spin.py | cut -c1-8)" = 2b1ffe27 ] || { echo "공유 pi/search_spin이 2b1ffe27 아님 → 멈춤"; exit 1; }
[ "$(sha256sum $L/search_spin_seenmove.py | cut -c1-8)" = bc5148fa ] || { echo "후보 SHA 다름 → 멈춤"; exit 1; }
mkdir -p $L/shared_backup && cp -p $D/pi/search_spin.py $L/shared_backup/search_spin_2b1ffe27.py && cp -p $D/tests/test_timeout_rc.py $L/shared_backup/test_timeout_rc_6ded4594.py
cp $L/search_spin_seenmove.py $D/pi/search_spin.py
cp $L/test_seen_move.py $L/test_timeout_rc.py $D/tests/
bash $D/pi/install_grip_table_to_pi.sh
N=$(sha256sum $D/pi/search_spin.py | cut -c1-8)
sed -i "s/^INSTALLED = '[0-9a-f]\{8\}'/INSTALLED = '$N'/" $D/tests/test_pick360.py
cd $D/tests && python3 test_pick360.py 2>&1 | tail -2 && python3 test_seen_move.py | tail -1 && python3 test_timeout_rc.py | tail -1
cp $L/mission/mission_run.py $L/mission/test_mission_run.py $R/lessons/13-react/mission_run_v2/
cd $R/lessons/13-react/mission_run_v2 && ROS_DOMAIN_ID=78 python3 test_mission_run.py | tail -1
timeout 60 python3 -c "
import mission_run as M
r=M.pi_state(M.ssh_reader(M.PI_DEFAULT, M.PI_STATE_CMD)); print('pi_state', r[0], r[1], r[2])"
ssh pa23@pa23.local 'cd ~/p3_demo_search && sha256sum search_spin.py make_demo_launch.py | cut -c1-8; grep -n "v2t\|v2u" start_pick_demo_360.sh start_pick_demo.sh | head -6'
