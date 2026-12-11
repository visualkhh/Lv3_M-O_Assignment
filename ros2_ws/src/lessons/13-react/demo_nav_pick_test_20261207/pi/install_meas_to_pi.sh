#!/usr/bin/env bash
# [12-09] PC에서 실행: 측정 도구 2개만 Pi ~/p3_demo_search/ 에 복사(다른 시연 파일·launch는 건드리지 않음).
#   gripper_map.py(그리퍼만 명령), d435_intrinsics.py(읽기만). 복사 뒤 Pi에서 SHA 앞 12자리를 출력.
# 사용: bash install_meas_to_pi.sh        (주소가 다르면 앞에 P3_PI=pa23@<IP>)
set -euo pipefail
PI="${P3_PI:-pa23@pa23.local}"
HERE="$(cd "$(dirname "$0")" && pwd)"
ssh -o ConnectTimeout=8 "$PI" 'mkdir -p ~/p3_demo_search/reports'
scp -q "$HERE/gripper_map.py" "$HERE/d435_intrinsics.py" "$PI:p3_demo_search/"
echo "PC  SHA: $(sha256sum "$HERE/gripper_map.py" | cut -c1-12) gripper_map.py / $(sha256sum "$HERE/d435_intrinsics.py" | cut -c1-12) d435_intrinsics.py"
ssh "$PI" 'cd ~/p3_demo_search && for f in gripper_map.py d435_intrinsics.py; do python3 -c "import ast,sys;ast.parse(open(sys.argv[1]).read())" $f; done
echo "Pi  SHA: $(sha256sum gripper_map.py | cut -c1-12) gripper_map.py / $(sha256sum d435_intrinsics.py | cut -c1-12) d435_intrinsics.py"
ls reports/SMOOTH_STOPPED.lock 2>/dev/null && echo "주의: 펴기 정지 잠금이 있음 → 펴지 말고 Claude에게 알림" || echo "펴기 정지 잠금 없음"'
