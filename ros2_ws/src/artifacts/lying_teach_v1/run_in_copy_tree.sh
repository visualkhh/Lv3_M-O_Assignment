#!/bin/bash
# LYING-TEACH-01 복사 트리 회귀: 공유 트리 복사 → pi/auto_teach.py를 후보로, 이 폴더 시험을 tests/에 넣고 tests 전체. 공유 경로는 안 바꿈.
# 사용: bash artifacts/lying_teach_v1/run_in_copy_tree.sh [작업 폴더]
set -euo pipefail
if [ -z "${LYINGTEACH_SCOPED:-}" ]; then
  exec env LYINGTEACH_SCOPED=1 systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet bash "$0" "$@"
fi
R=/home/pa4/waffle-mpx-lyrical
F=$R/artifacts/lying_teach_v1
W=${1:-$(mktemp -d /tmp/claude-1000/s/894921311220/scratchpad/lyingteach_reg_XXXX)}
mkdir -p "$W/lessons/13-react"
for e in "$R"/* "$R"/.claude; do b=$(basename "$e"); [ "$b" = lessons ] || ln -sfn "$e" "$W/$b"; done
for e in "$R"/lessons/*; do b=$(basename "$e"); [ "$b" = 13-react ] || ln -sfn "$e" "$W/lessons/$b"; done
for e in "$R"/lessons/13-react/*; do b=$(basename "$e"); [ "$b" = demo_nav_pick_test_20261207 ] || ln -sfn "$e" "$W/lessons/13-react/$b"; done
cp -a "$R/lessons/13-react/demo_nav_pick_test_20261207" "$W/lessons/13-react/"
D=$W/lessons/13-react/demo_nav_pick_test_20261207
echo "search_spin $(sha256sum "$D/pi/search_spin.py" | cut -c1-8), auto_teach 기준 $(sha256sum "$D/pi/auto_teach.py" | cut -c1-8)"
cp "$F/auto_teach_lying.py" "$D/pi/auto_teach.py"
echo "auto_teach 후보 $(sha256sum "$D/pi/auto_teach.py" | cut -c1-8)"
cp "$F/test_auto_teach.py" "$F/test_yolo_link.py" "$D/tests/"
cd "$D/tests"
export TURNCLOSE_BASE="$R/artifacts/crushed_candidate_v1/cand2/search_spin_lowobs_crushed_on_4cf28a62.py"
export SS_BASE="$R/artifacts/trash_grasp_o4_candidate/search_spin_28d14f5c_on_867247af.py"
mkdir -p "$W/reg"
ls test_*.py | sed 's/\.py$//' | grep -v "yolo_link_ros\|install_sim\|test_smooth_grip_ends\|test_smooth_min_start_v\|test_smooth_no_battery_check" \
  | xargs -P2 -I{} sh -c 'timeout 900 python3 {}.py > '"$W"'/reg/{}.txt 2>&1; echo "{} exit $?"' | sort > "$W/reg/summary.txt"
echo "시험 $(wc -l < "$W/reg/summary.txt")개, 실패:"; grep -v "exit 0" "$W/reg/summary.txt" || echo "  없음"
grep -h "^FAIL" "$W"/reg/*.txt || true
echo "결과 폴더 $W/reg"
