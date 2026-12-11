#!/bin/bash
# ROAM-SEARCH-02 복사 트리 회귀: 공유 pi 설치판(1c6bc567) → patch_roam2 → 후보 + roam_mem.py. 공유 tests 전부 + test_roam. 공유 경로는 안 바꿈.
# 사용: bash artifacts/seen_move_v1/run_in_copy_tree.sh <기준 search_spin.py> [작업 폴더]
set -euo pipefail
if [ -z "${ROAM_SCOPED:-}" ]; then
  exec env ROAM_SCOPED=1 systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet bash "$0" "$@"
fi
R=/home/pa4/waffle-mpx-lyrical
L=$R/artifacts/roam_v2
BASE=$(readlink -f "$1")
W=${2:-$(mktemp -d /tmp/claude-1000/s/238130815651/scratchpad/roam2_XXXX)}
mkdir -p "$W/lessons/13-react"
for e in "$R"/* "$R"/.claude; do b=$(basename "$e"); [ "$b" = lessons ] || ln -sfn "$e" "$W/$b"; done
for e in "$R"/lessons/*; do b=$(basename "$e"); [ "$b" = 13-react ] || ln -sfn "$e" "$W/lessons/$b"; done
for e in "$R"/lessons/13-react/*; do b=$(basename "$e"); [ "$b" = demo_nav_pick_test_20261207 ] || ln -sfn "$e" "$W/lessons/13-react/$b"; done
cp -a "$R/lessons/13-react/demo_nav_pick_test_20261207" "$W/lessons/13-react/"
D=$W/lessons/13-react/demo_nav_pick_test_20261207
echo "기준 $(sha256sum "$BASE" | cut -c1-8)"
python3 "$L/patch_roam2.py" "$BASE" "$D/pi/search_spin.py" "$(sha256sum "$BASE" | cut -c1-8)"; cp "$L/roam_mem.py" "$D/pi/"
python3 -m py_compile "$D/pi/search_spin.py"
echo "후보 $(sha256sum "$D/pi/search_spin.py" | cut -c1-8)"
cp "$L/test_roam2.py" "$D/tests/" && python3 "$L/tests_mod/apply_mods.py" "$D/tests"   # ROAM-02 시험 + 공유 시험 3개에 이름·S 시험만 얹음(다른 세션 이름 보존)
sed -i "s/^INSTALLED = '[0-9a-f]\{8\}'/INSTALLED = '$(sha256sum "$D/pi/search_spin.py" | cut -c1-8)'/" "$D/tests/test_pick360.py"
cd "$D/tests"
export TURNCLOSE_BASE="$R/artifacts/crushed_candidate_v1/cand2/search_spin_lowobs_crushed_on_4cf28a62.py"
export SS_BASE="$R/artifacts/trash_grasp_o4_candidate/search_spin_28d14f5c_on_867247af.py"
export BIGRELOC_BASE="$R/artifacts/far_look_v1/merged2/search_spin_frontfrac_farlook.py"
mkdir -p "$W/reg"
ls test_*.py | sed 's/\.py$//' | grep -v "yolo_link_ros\|install_sim\|test_smooth_grip_ends\|test_smooth_min_start_v\|test_smooth_no_battery_check" \
  | ROS_DOMAIN_ID=78 xargs -P2 -I{} sh -c 'timeout 900 python3 {}.py > '"$W"'/reg/{}.txt 2>&1; echo "{} exit $?"' | sort > "$W/reg/summary.txt"
echo "시험 $(wc -l < "$W/reg/summary.txt")개, 실패:"; grep -v "exit 0" "$W/reg/summary.txt" || echo "  없음"
grep -h "^FAIL" "$W"/reg/*.txt || true
echo "결과 폴더 $W/reg"
