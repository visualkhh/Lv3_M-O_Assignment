#!/usr/bin/env bash
# 12-10 밤 SPEED-X2: Pi pi_exec_cont(twist 상한 .16/.40)를 ~/p3_capture_runtime_v13l에 설치(옛 파일은 .df5e4ec7로 남김).
# search_spin·nav_seen 등은 install_grip_table_to_pi.sh(c30d248d)로 따로. launch·search_spin·auto_teach가 돌고 있으면 안 함.
set -euo pipefail
P3_PI=${P3_PI:-pa23@pa23.local}
HERE=$(cd "$(dirname "$0")" && pwd)
NEW=$(sha256sum "$HERE/pi_exec_cont.py" | cut -c1-64)
ssh "$P3_PI" 'for p in $(pgrep -x ros2_control_no) $(pgrep -f "[s]earch_spin\.py") $(pgrep -f "[a]uto_teach\.py") $(pgrep -f "[p]i_exec_cont\.py"); do echo "STOP: 실행 중 PID $p $(tr "\0" " " < /proc/$p/cmdline | cut -c1-100)"; exit 3; done'
ssh "$P3_PI" 'cd ~/p3_capture_runtime_v13l && old=$(sha256sum pi_exec_cont.py | cut -c1-8) && echo "옛 pi_exec_cont $old" && [ -e pi_exec_cont.py.$old ] || cp -p pi_exec_cont.py pi_exec_cont.py.$old'
scp -q "$HERE/pi_exec_cont.py" "$P3_PI:p3_capture_runtime_v13l/pi_exec_cont.py.new"
ssh "$P3_PI" "cd ~/p3_capture_runtime_v13l && [ \"\$(sha256sum pi_exec_cont.py.new | cut -c1-64)\" = \"$NEW\" ] && python3 -m py_compile pi_exec_cont.py.new && mv pi_exec_cont.py.new pi_exec_cont.py && sha256sum pi_exec_cont.py | cut -c1-8 && ls pi_exec_cont.py.*"
