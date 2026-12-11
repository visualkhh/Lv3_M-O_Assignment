#!/bin/bash
# J1-DIAG-01 복사 트리 회귀: 공유 pi 설치판(1c6bc567 = ROAM (a) 17a65a71 + SEARCH-DIR) → patch_j1 → 후보 + lying_j1.py. 공유 tests 전부 + J1 시험 2개. 공유 경로는 안 바꿈.
# 사용: bash artifacts/lying_j1_v1/run_in_copy_tree.sh [작업 폴더]
set -euo pipefail
if [ -z "${J1_SCOPED:-}" ]; then
  exec env J1_SCOPED=1 systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet bash "$0" "$@"
fi
R=/home/pa4/waffle-mpx-lyrical
L=$R/artifacts/lying_j1_v1
W=${1:-$(mktemp -d /tmp/claude-1000/s/756488055584/scratchpad/j1_XXXX)}
mkdir -p "$W/lessons/13-react"
for e in "$R"/* "$R"/.claude; do b=$(basename "$e"); [ "$b" = lessons ] || ln -sfn "$e" "$W/$b"; done
for e in "$R"/lessons/*; do b=$(basename "$e"); [ "$b" = 13-react ] || ln -sfn "$e" "$W/lessons/$b"; done
for e in "$R"/lessons/13-react/*; do b=$(basename "$e"); [ "$b" = demo_nav_pick_test_20261207 ] || ln -sfn "$e" "$W/lessons/13-react/$b"; done
cp -a "$R/lessons/13-react/demo_nav_pick_test_20261207" "$W/lessons/13-react/"
D=$W/lessons/13-react/demo_nav_pick_test_20261207
echo "공유 pi 기준 $(sha256sum "$D/pi/search_spin.py" | cut -c1-8)"
python3 "$L/patch_j1.py" >/dev/null
cp "$L/merged/search_spin.py" "$L/merged/lying_j1.py" "$D/pi/"
python3 -m py_compile "$D/pi/search_spin.py"
echo "후보 $(sha256sum "$D/pi/search_spin.py" | cut -c1-8), lying_j1 $(sha256sum "$D/pi/lying_j1.py" | cut -c1-8)"
cp "$L/tests/test_lying_j1.py" "$L/tests/test_lying_j1_hook.py" "$L/tests_mod/test_lying_hook.py" "$L/tests_mod/test_bin_reloc2.py" "$D/tests/"   # J1 시험 2개 + 범위 시험 2개(가짜 인자 lying_j1·바뀐 함수 허용 목록에 pick_lying)
sed -i "s#^sys.path.insert(0, str(HERE.parents\[1\]))  .*#sys.path.insert(0, str(HERE.parents[1] / 'pi'))#" "$D/tests/test_lying_j1.py"
sed -i "s#^MERGED = HERE.parents\[1\] / 'merged'#MERGED = HERE.parents[1] / 'pi'#" "$D/tests/test_lying_j1_hook.py"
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
