#!/bin/bash
# TURN-CLOSER-01 복사 트리 시험(Lv3 12-10 밤 요청: "복사 트리에서 시험을 돌리는 명령 한 줄").
# 사용: bash artifacts/turn_side_v1/run_in_copy_tree.sh <기준 search_spin.py> [작업 폴더]
#  - 저장소를 심볼릭 링크로 흉내 낸 작업 트리에 demo_nav_pick_test_20261207만 복사, 기준 search_spin 위에 다섯 패치(TURN-SIDE·NEAR-CLOSER·SENSOR-WAIT·TIMEOUT-RC·BINTAGS-PROV)를 얹고
#    후보 시험(test_turn_side·test_near_closer·test_sensor_wait·test_timeout_rc·test_bintags_prov·고친 test_bin_deliver·test_carry_detour·test_guard)을 넣어 전체 회귀를 돌림. 공유 경로는 안 바꿈.
#  - 메모리 상한 안에서 돌린다(12-10 23:50 python3 22 GB OOM이 Claude 앱 영역 전체를 죽임 — 상한 없는 시험은 앱까지 끔): 스스로 systemd-run 범위로 다시 실행.
set -euo pipefail
if [ -z "${TURNCLOSE_SCOPED:-}" ]; then
  exec env TURNCLOSE_SCOPED=1 systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet bash "$0" "$@"   # nice는 안 씀: test_lo_solver가 자식 nice 10을 확인(겹치면 19로 실패)
fi
R=/home/pa4/waffle-mpx-lyrical
BASE=$(readlink -f "$1")
W=${2:-$(mktemp -d /tmp/turnclose_XXXX)}
T=$R/artifacts/turn_side_v1
mkdir -p "$W/lessons/13-react"
for e in "$R"/* "$R"/.claude; do b=$(basename "$e"); [ "$b" = lessons ] || ln -sfn "$e" "$W/$b"; done
for e in "$R"/lessons/*; do b=$(basename "$e"); [ "$b" = 13-react ] || ln -sfn "$e" "$W/lessons/$b"; done
for e in "$R"/lessons/13-react/*; do b=$(basename "$e"); [ "$b" = demo_nav_pick_test_20261207 ] || ln -sfn "$e" "$W/lessons/13-react/$b"; done
cp -a "$R/lessons/13-react/demo_nav_pick_test_20261207" "$W/lessons/13-react/"
D=$W/lessons/13-react/demo_nav_pick_test_20261207
cp "$BASE" "$D/pi/search_spin.py"
echo "기준 $(sha256sum "$BASE" | cut -c1-8)"
python3 "$T/patch_turnside.py" "$D/pi/search_spin.py"
python3 "$T/patch_nearcloser.py" "$D/pi/search_spin.py"
python3 "$T/patch_sensorwait.py" "$D/pi/search_spin.py"
python3 "$T/patch_timeout_rc.py" "$D/pi/search_spin.py"
python3 "$T/patch_bintags_prov.py" "$D/pi/search_spin.py"
python3 -m py_compile "$D/pi/search_spin.py"
echo "후보 $(sha256sum "$D/pi/search_spin.py" | cut -c1-8)"
cp "$T/test_turn_side.py" "$T/test_near_closer.py" "$T/test_sensor_wait.py" "$T/test_timeout_rc.py" "$T/test_bintags_prov.py" "$T/test_bin_deliver.py" "$T/test_carry_detour.py" "$T/test_guard.py" "$D/tests/"
cd "$D/tests"
export TURNCLOSE_BASE="$BASE"   # test_sensor_wait S7: 바뀐 함수를 실제 기준판과 비교(CONFIRM-EARLY 위에 얹을 때 gather·confirm이 섞이지 않게)
mkdir -p "$W/reg"
ls test_*.py | sed 's/\.py$//' | grep -v "yolo_link_ros\|install_sim\|test_smooth_grip_ends\|test_smooth_min_start_v\|test_smooth_no_battery_check" \
  | xargs -P2 -I{} sh -c 'timeout 900 python3 {}.py > '"$W"'/reg/{}.txt 2>&1; echo "{} exit $?"' | sort > "$W/reg/summary.txt"
echo "시험 $(wc -l < "$W/reg/summary.txt")개, 실패:"; grep -v "exit 0" "$W/reg/summary.txt" || echo "  없음"
grep -h "^FAIL" "$W"/reg/*.txt || true
echo "결과 폴더 $W/reg"
