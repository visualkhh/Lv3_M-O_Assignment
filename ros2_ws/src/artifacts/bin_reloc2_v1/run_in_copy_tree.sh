#!/bin/bash
# BIN-RELOC-02 복사 트리 회귀: 기준(공유 pi 설치판: 75cd37fe → FAR-LOOK 설치 뒤 d75a72ab) → 이 폴더 patch_bigreloc → 후보.
# 공유 tests(test_front_frac 60a350ce·test_bin_deliver 71e71d8a 포함) + 이 폴더 test_bin_reloc2를 넣고 전체 회귀. 공유 경로는 안 바꿈.
# 사용: [EXTRA_TESTS="시험.py …"] bash artifacts/bin_reloc2_v1/run_in_copy_tree.sh <기준 search_spin.py(공유 pi 설치판)> [작업 폴더]
set -euo pipefail
if [ -z "${BIGRELOC_SCOPED:-}" ]; then
  exec env BIGRELOC_SCOPED=1 systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet bash "$0" "$@"
fi
R=/home/pa4/waffle-mpx-lyrical
L=$R/artifacts/bin_reloc2_v1
BASE=$(readlink -f "$1")
W=${2:-$(mktemp -d /tmp/claude-1000/s/587435592703/scratchpad/bigreloc_XXXX)}
mkdir -p "$W/lessons/13-react"
for e in "$R"/* "$R"/.claude; do b=$(basename "$e"); [ "$b" = lessons ] || ln -sfn "$e" "$W/$b"; done
for e in "$R"/lessons/*; do b=$(basename "$e"); [ "$b" = 13-react ] || ln -sfn "$e" "$W/lessons/$b"; done
for e in "$R"/lessons/13-react/*; do b=$(basename "$e"); [ "$b" = demo_nav_pick_test_20261207 ] || ln -sfn "$e" "$W/lessons/13-react/$b"; done
cp -a "$R/lessons/13-react/demo_nav_pick_test_20261207" "$W/lessons/13-react/"
D=$W/lessons/13-react/demo_nav_pick_test_20261207
echo "기준 $(sha256sum "$BASE" | cut -c1-8)"
python3 "$L/patch_bigreloc.py" "$BASE" "$D/pi/search_spin.py"
python3 -m py_compile "$D/pi/search_spin.py"
echo "후보 $(sha256sum "$D/pi/search_spin.py" | cut -c1-8)"
cp "$L/test_bin_reloc2.py" "$L/test_bin_reloc2_e2e.py" "$D/tests/"
for f in ${EXTRA_TESTS:-}; do cp "$f" "$D/tests/"; echo "추가 시험 $(basename "$f") $(sha256sum "$f" | cut -c1-8)"; done   # 설치 전 모의: 같은 묶음으로 들어갈 다른 세션 시험
export BIGRELOC_BASE="$BASE"
sed -i "s/^INSTALLED = '[0-9a-f]\{8\}'/INSTALLED = '$(sha256sum "$D/pi/search_spin.py" | cut -c1-8)'/" "$D/tests/test_pick360.py"   # T7은 후보 SHA로
cd "$D/tests"
export TURNCLOSE_BASE="$R/artifacts/crushed_candidate_v1/cand2/search_spin_lowobs_crushed_on_4cf28a62.py"
export SS_BASE="$R/artifacts/trash_grasp_o4_candidate/search_spin_28d14f5c_on_867247af.py"
mkdir -p "$W/reg"
ls test_*.py | sed 's/\.py$//' | grep -v "yolo_link_ros\|install_sim\|test_smooth_grip_ends\|test_smooth_min_start_v\|test_smooth_no_battery_check" \
  | xargs -P2 -I{} sh -c 'timeout 900 python3 {}.py > '"$W"'/reg/{}.txt 2>&1; echo "{} exit $?"' | sort > "$W/reg/summary.txt"
echo "시험 $(wc -l < "$W/reg/summary.txt")개, 실패:"; grep -v "exit 0" "$W/reg/summary.txt" || echo "  없음"
grep -h "^FAIL" "$W"/reg/*.txt || true
echo "결과 폴더 $W/reg"
