#!/bin/bash
# PC에서 실행. 12-10 밤 사용자 "unfold only 배터리 조건 없애 … 조건 아예 없애":
#  Pi smooth_arm_move.py 250a0110 → ebd87cfe(--no-battery-check 추가), ~/p3_capture_runtime_v13l/unfold_only.sh ac9c8bb7 → e16988d5(그 옵션 넘김).
#  - Pi 지금 판이 기대값이 아니면 멈춘다. smooth 실행 중이면 멈춘다(읽기만). 이전본은 .<SHA>로 보관(있으면 덮지 않음). 복사 뒤 SHA 대조.
# 사용: P3_PI=pa23@pa23.local bash lessons/13-react/demo_nav_pick_test_20261207/pi/install_smooth_nobatt_to_pi.sh
set -e
PI=${P3_PI:-pa23@pa23.local}
HERE=$(cd "$(dirname "$0")" && pwd)
S_NEW=ebd87cfe; S_OLD=250a0110; U_NEW=e16988d5; U_OLD=ac9c8bb7
[ "$(sha256sum "$HERE/smooth_arm_move.py" | cut -c1-8)" = $S_NEW ] || { echo "STOP: PC smooth SHA 다름"; exit 2; }
[ "$(sha256sum "$HERE/unfold_only.sh" | cut -c1-8)" = $U_NEW ] || { echo "STOP: PC unfold_only.sh SHA 다름"; exit 2; }
if ssh -o ConnectTimeout=8 "$PI" 'pgrep -f "[s]mooth_arm_move\.py" >/dev/null'; then echo "STOP: Pi에서 smooth_arm_move.py 실행 중"; exit 4; fi
ssh -o ConnectTimeout=8 "$PI" "set -e
  cd ~/p3_demo_search; c=\$(sha256sum smooth_arm_move.py | cut -c1-8); [ \"\$c\" = $S_OLD ] || { echo \"STOP: Pi smooth \$c ≠ $S_OLD\"; exit 3; }
  [ -e smooth_arm_move.py.$S_OLD ] || cp -p smooth_arm_move.py smooth_arm_move.py.$S_OLD
  cd ~/p3_capture_runtime_v13l; c=\$(sha256sum unfold_only.sh | cut -c1-8); [ \"\$c\" = $U_OLD ] || { echo \"STOP: Pi unfold_only.sh \$c ≠ $U_OLD\"; exit 3; }
  [ -e unfold_only.sh.$U_OLD ] || cp -p unfold_only.sh unfold_only.sh.$U_OLD"
scp -q "$HERE/smooth_arm_move.py" "$PI":p3_demo_search/smooth_arm_move.py.new
scp -q "$HERE/unfold_only.sh" "$PI":p3_capture_runtime_v13l/unfold_only.sh.new
ssh "$PI" "set -e
  cd ~/p3_demo_search; [ \"\$(sha256sum smooth_arm_move.py.new | cut -c1-8)\" = $S_NEW ] || { echo 'STOP: smooth 복사본 SHA 다름'; rm -f smooth_arm_move.py.new; exit 5; }
  mv smooth_arm_move.py.new smooth_arm_move.py; python3 -m py_compile smooth_arm_move.py
  cd ~/p3_capture_runtime_v13l; [ \"\$(sha256sum unfold_only.sh.new | cut -c1-8)\" = $U_NEW ] || { echo 'STOP: unfold 복사본 SHA 다름'; rm -f unfold_only.sh.new; exit 5; }
  mv unfold_only.sh.new unfold_only.sh; chmod +x unfold_only.sh; bash -n unfold_only.sh
  echo \"설치 끝: \$(sha256sum ~/p3_demo_search/smooth_arm_move.py | cut -c1-8) smooth (기대 $S_NEW), \$(sha256sum unfold_only.sh | cut -c1-8) unfold_only.sh (기대 $U_NEW)\"
  python3 ~/p3_demo_search/smooth_arm_move.py --help | grep -c -e '--no-battery-check'"
