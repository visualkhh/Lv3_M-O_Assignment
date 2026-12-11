#!/usr/bin/env bash
# [12-09] PC에서 실행: 오늘 측정 보고서를 PC ~/waffle-mpx-lyrical/artifacts/meas_20261209/ 로 가져온다(Pi 파일은 지우지 않음).
#   gripper_map_*.json, d435_intrinsics_*.json/.txt, smooth_front_*.json(오늘 날짜만)
# 사용: bash pull_meas_reports.sh         (주소가 다르면 앞에 P3_PI=pa23@<IP>)
set -euo pipefail
PI="${P3_PI:-pa23@pa23.local}"
DAY="${1:-$(date +%Y%m%d)}"
OUT="$HOME/waffle-mpx-lyrical/artifacts/meas_20261209"; mkdir -p "$OUT"
files=$(ssh -o ConnectTimeout=8 "$PI" "cd ~/p3_demo_search/reports && ls gripper_map_${DAY}T*.json d435_intrinsics_${DAY}T* smooth_front_${DAY}T*.json 2>/dev/null" || true)
[ -n "$files" ] || { echo "가져올 보고서 없음(날짜 $DAY)"; exit 1; }
for f in $files; do scp -q "$PI:p3_demo_search/reports/$f" "$OUT/"; done
(cd "$OUT" && ls -l $files && sha256sum $files > "SHA256SUMS_$(date +%H%M%S).txt")
echo "가져옴: $OUT"
