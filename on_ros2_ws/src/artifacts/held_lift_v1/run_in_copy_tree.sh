#!/bin/bash
# HELD-LIFT-01 복사 트리 회귀: 저장소를 심볼릭 링크로 흉내 낸 작업 트리에 demo_nav_pick_test_20261207만 복사,
# 후보 search_spin(기준 + patch_heldlift)과 test_held_lift를 넣어 전체 회귀. 공유 경로는 안 바꿈. 메모리 상한 4G 범위 안에서 돈다.
# 사용: bash artifacts/held_lift_v1/run_in_copy_tree.sh <기준 search_spin.py> [작업 폴더]
set -euo pipefail
if [ -z "${HELDLIFT_SCOPED:-}" ]; then
  exec env HELDLIFT_SCOPED=1 systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet bash "$0" "$@"
fi
R=/home/pa4/waffle-mpx-lyrical
BASE=$(readlink -f "$1")
W=${2:-$(mktemp -d /tmp/heldlift_XXXX)}
T=$R/artifacts/held_lift_v1
mkdir -p "$W/lessons/13-react"
for e in "$R"/* "$R"/.claude; do b=$(basename "$e"); [ "$b" = lessons ] || ln -sfn "$e" "$W/$b"; done
for e in "$R"/lessons/*; do b=$(basename "$e"); [ "$b" = 13-react ] || ln -sfn "$e" "$W/lessons/$b"; done
for e in "$R"/lessons/13-react/*; do b=$(basename "$e"); [ "$b" = demo_nav_pick_test_20261207 ] || ln -sfn "$e" "$W/lessons/13-react/$b"; done
cp -a "$R/lessons/13-react/demo_nav_pick_test_20261207" "$W/lessons/13-react/"
D=$W/lessons/13-react/demo_nav_pick_test_20261207
echo "기준 $(sha256sum "$BASE" | cut -c1-8)"
python3 "$T/patch_heldlift.py" "$BASE" "$D/pi/search_spin.py"
python3 -m py_compile "$D/pi/search_spin.py"
echo "후보 $(sha256sum "$D/pi/search_spin.py" | cut -c1-8)"
cp "$T/test_held_lift.py" "$T/replay_cases.json" "$T/test_sensor_wait.py" "$D/tests/"   # test_sensor_wait: S7 허용 함수에 HELD-LIFT 둘 추가
sed -i "s/^INSTALLED = '[0-9a-f]\{8\}'/INSTALLED = '$(sha256sum "$D/pi/search_spin.py" | cut -c1-8)'/" "$D/tests/test_pick360.py"   # T7은 후보 SHA로(설치 대조 시험)
cd "$D/tests"
export TURNCLOSE_BASE="$HOME/waffle-mpx-lyrical/artifacts/crushed_candidate_v1/cand2/search_spin_lowobs_crushed_on_4cf28a62.py"
export SS_BASE="$R/artifacts/trash_grasp_o4_candidate/search_spin_28d14f5c_on_867247af.py"   # test_confirm_early: CONFIRM-EARLY 전 판(28d14f5c) 사본
mkdir -p "$W/reg"
ls test_*.py | sed 's/\.py$//' | grep -v "yolo_link_ros\|install_sim\|test_smooth_grip_ends\|test_smooth_min_start_v\|test_smooth_no_battery_check" \
  | xargs -P2 -I{} sh -c 'timeout 900 python3 {}.py > '"$W"'/reg/{}.txt 2>&1; echo "{} exit $?"' | sort > "$W/reg/summary.txt"
echo "시험 $(wc -l < "$W/reg/summary.txt")개, 실패:"; grep -v "exit 0" "$W/reg/summary.txt" || echo "  없음"
grep -h "^FAIL" "$W"/reg/*.txt || true
echo "결과 폴더 $W/reg"
