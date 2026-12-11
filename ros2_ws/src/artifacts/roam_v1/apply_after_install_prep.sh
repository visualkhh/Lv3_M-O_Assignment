#!/bin/bash
# ROAM-SEARCH-01 (a) 설치 순서(Lv3 12-11 Q1~Q3 승인, 「VLA 261210 4」). Pi가 켜져 있고 launch·search_spin·auto_teach가 꺼진 것을 확인한 뒤에만 돌린다.
# 1) 공유 원본 SHA 확인·백업  2) 승인 후보를 공유 pi/·tests에 넣음  3) 설치 스크립트(roam_mem.py 더한 판)로 Pi 1회 설치
# 4) T7 INSTALLED 갱신·시험  5) Pi SHA·import 확인. 미션 APPROVED_PI_SHA는 이 뒤 Lv3 MISSION-SHA로 따로(이 스크립트는 미션 파일을 안 바꿈).
set -euo pipefail
R=/home/pa4/waffle-mpx-lyrical; L=$R/artifacts/roam_v1; D=$R/lessons/13-react/demo_nav_pick_test_20261207
want() { [ "$(sha256sum "$1" | cut -c1-8)" = "$2" ] || { echo "$(basename "$1") SHA가 $2 아님 → 멈춤(그새 바뀜, 다시 얹어야 함)"; exit 1; }; }
want $D/pi/search_spin.py bc5148fa
want $D/pi/install_grip_table_to_pi.sh 87349677
want $D/tests/test_sensor_wait.py 685ba953
want $D/tests/test_bin_reloc2.py b642b38a
want $L/merged/search_spin.py 17a65a71
want $L/roam_mem.py 26f7d5fa
want $L/install_grip_table_to_pi_roam.sh f1fd0b1a
[ ! -e $D/pi/roam_mem.py ] || { echo "공유 pi/roam_mem.py가 이미 있음 → 멈춤"; exit 1; }
B=$L/shared_backup; mkdir -p $B
cp -p $D/pi/search_spin.py $B/search_spin_bc5148fa.py
cp -p $D/pi/install_grip_table_to_pi.sh $B/install_grip_table_to_pi_87349677.sh
cp -p $D/tests/test_sensor_wait.py $B/test_sensor_wait_685ba953.py
cp -p $D/tests/test_bin_reloc2.py $B/test_bin_reloc2_b642b38a.py
cp -p $D/tests/test_pick360.py $B/test_pick360_before.py
cp $L/merged/search_spin.py $D/pi/search_spin.py
cp $L/roam_mem.py $D/pi/roam_mem.py
cp $L/install_grip_table_to_pi_roam.sh $D/pi/install_grip_table_to_pi.sh; chmod +x $D/pi/install_grip_table_to_pi.sh
cp $L/test_roam.py $L/tests_mod/test_sensor_wait.py $L/tests_mod/test_bin_reloc2.py $D/tests/
bash $D/pi/install_grip_table_to_pi.sh
N=$(sha256sum $D/pi/search_spin.py | cut -c1-8)
sed -i "s/^INSTALLED = '[0-9a-f]\{8\}'/INSTALLED = '$N'/" $D/tests/test_pick360.py
cd $D/tests
python3 test_pick360.py 2>&1 | tail -2
TMPDIR=/tmp/claude-1000/s/154642022040/scratchpad systemd-run --user --scope -q -p MemoryMax=4G timeout 900 python3 test_roam.py | tail -1
python3 test_sensor_wait.py | tail -1; python3 test_bin_reloc2.py | tail -1; python3 test_yolo_link.py | tail -1
ssh pa23@pa23.local 'cd ~/p3_demo_search && sha256sum search_spin.py roam_mem.py nav_seen.py | cut -c1-8 && python3 -c "import sys; sys.path.insert(0, \".\"); import roam_mem; print(\"roam_mem import ok\", roam_mem.HINT_MAX)" && mkdir -p mem && ls -ld mem'
echo "끝: 공유·Pi search_spin $N, roam_mem.py 26f7d5fa. 다음 = 미션 APPROVED_PI_SHA 갱신 → Lv3 MISSION-SHA"
