#!/bin/bash
# PC에서 실행. Lv3 FOLD-UNBAN-01 ②(12-10 밤): Pi smooth를 8a22eac8 → 250a0110(fold_stop + --min-start-v + 멈춤 잠금 제거, 12-10 밤 늦게 Lv3 승인)로 바꾼다.
#  - 「VLA 261210 1」의 AUTO-TEACH-02 설치가 끝난 뒤에만 쓴다(겹치지 않게).
#  - Pi 지금 판이 8a22eac8이 아니면 멈춘다. smooth가 실행 중이면 멈춘다(읽기만, 아무것도 끄지 않음).
#  - 이전본은 ~/p3_demo_search/smooth_arm_move.py.8a22eac8로 보관(이미 있으면 덮지 않음). 복사 뒤 SHA 대조.
# 사용: P3_PI=pa23@pa23.local bash lessons/13-react/demo_nav_pick_test_20261207/pi/install_smooth_fold_to_pi.sh
set -e
PI=${P3_PI:-pa23@pa23.local}
HERE=$(cd "$(dirname "$0")" && pwd)
NEW=$HERE/smooth_arm_move.py
WANT_NEW=250a0110
WANT_OLD=8a22eac8
got=$(sha256sum "$NEW" | cut -c1-8)
[ "$got" = "$WANT_NEW" ] || { echo "STOP: PC smooth_arm_move.py SHA $got ≠ $WANT_NEW (누가 고쳤음) → Claude에게 알림"; exit 2; }
# pgrep는 따로 ssh로(같은 명령줄에 파일 이름이 있으면 자기 자신에 걸림, 12-09 install_grip_table 결함과 같은 처리)
if ssh -o ConnectTimeout=8 "$PI" 'pgrep -f "[s]mooth_arm_move\.py" >/dev/null'; then echo "STOP: Pi에서 smooth_arm_move.py 실행 중(끝난 뒤 다시)"; exit 4; fi
ssh -o ConnectTimeout=8 "$PI" "set -e; cd ~/p3_demo_search
  cur=\$(sha256sum smooth_arm_move.py | cut -c1-8)
  [ \"\$cur\" = $WANT_OLD ] || { echo \"STOP: Pi smooth 지금 SHA \$cur ≠ $WANT_OLD\"; exit 3; }
  [ -e smooth_arm_move.py.$WANT_OLD ] || cp -p smooth_arm_move.py smooth_arm_move.py.$WANT_OLD
  echo \"보관: \$(sha256sum smooth_arm_move.py.$WANT_OLD | cut -c1-8) smooth_arm_move.py.$WANT_OLD\""
scp -q "$NEW" "$PI":p3_demo_search/smooth_arm_move.py.new
ssh "$PI" "set -e; cd ~/p3_demo_search
  [ \"\$(sha256sum smooth_arm_move.py.new | cut -c1-8)\" = $WANT_NEW ] || { echo 'STOP: 복사본 SHA 다름'; rm -f smooth_arm_move.py.new; exit 5; }
  mv smooth_arm_move.py.new smooth_arm_move.py
  python3 -m py_compile smooth_arm_move.py
  echo \"설치 끝: \$(sha256sum smooth_arm_move.py | cut -c1-12) smooth_arm_move.py (기대 $WANT_NEW)\"
  python3 smooth_arm_move.py --help | grep -c -e '--min-start-v' -e 'fold_stop'"
