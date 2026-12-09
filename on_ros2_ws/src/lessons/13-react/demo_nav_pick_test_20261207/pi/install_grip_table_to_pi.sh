#!/usr/bin/env bash
# PC에서 실행: Lv3 MEAS-GRIP-01 (1) — search_spin.py(A표 잡음 판정)와 gripper_tip_table_v1.json만 Pi ~/p3_demo_search/에 복사.
# launch·unfold 스크립트는 건드리지 않는다. 복사 뒤 PC/Pi SHA 앞 12자리와 표 SHA 대조 결과를 출력.
# 사용: bash pi/install_grip_table_to_pi.sh   (Pi 주소 P3_PI, 기본 pa23@pa23.local). launch가 꺼져 있을 때만.
set -euo pipefail
PI="${P3_PI:-pa23@pa23.local}"
HERE="$(cd "$(dirname "$0")" && pwd)"
# [12-09 17시] pgrep -f "search_spin.py"는 ssh가 띄운 bash 자기 명령줄에 걸려 항상 "실행 중"이었다 → [s] 괄호로 자기 일치 제거, gripper_map도 검사(Lv3 조건).
if ssh "$PI" 'pgrep -f "[s]earch_spin\.py|[g]ripper_map\.py" >/dev/null'; then echo "Pi에서 search_spin 또는 gripper_map이 실행 중 → 설치 안 함"; exit 1; fi
scp -q "$HERE/search_spin.py" "$HERE/gripper_tip_table_v1.json" "$PI:p3_demo_search/"
echo "PC  SHA: $(sha256sum "$HERE/search_spin.py" | cut -c1-12) search_spin.py / $(sha256sum "$HERE/gripper_tip_table_v1.json" | cut -c1-12) gripper_tip_table_v1.json"
ssh "$PI" 'set -e; cd ~/p3_demo_search; python3 -c "import ast,sys;ast.parse(open(sys.argv[1]).read())" search_spin.py
want=$(grep -o "GRIP_TABLE_SHA256 = .[0-9a-f]*" search_spin.py | grep -o "[0-9a-f]\{64\}"); got=$(sha256sum gripper_tip_table_v1.json | cut -c1-64)
echo "Pi  SHA: $(sha256sum search_spin.py | cut -c1-12) search_spin.py / ${got:0:12} gripper_tip_table_v1.json"
[ "$want" = "$got" ] && echo "표 SHA = search_spin 상수: 일치" || { echo "표 SHA 불일치 → search_spin이 시작 거부함"; exit 1; }'
