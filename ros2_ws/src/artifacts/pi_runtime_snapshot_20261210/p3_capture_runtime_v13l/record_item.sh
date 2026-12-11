#!/usr/bin/env bash
set -e -o pipefail
CAPTURE_RUNTIME_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ITEM="${1:-}"
ORIENTATION="${2:-}"
case "$ITEM" in
    coke250) PRODUCT=can ;;
    pokeball_soda220_label|pokeball_soda220_nolabel) PRODUCT=pet ;;
    chocoemong190_choco|chocoemong190_matcha) PRODUCT=pack ;;
    *) echo '품목을 지정하세요: coke250 / pokeball_soda220_label / pokeball_soda220_nolabel / chocoemong190_choco / chocoemong190_matcha' >&2; exit 2 ;;
esac
case "$ORIENTATION" in
    standing|lying|crushed) ;;
    *) echo '자세를 지정하세요: standing / lying / crushed' >&2; exit 2 ;;
esac
source "$CAPTURE_RUNTIME_DIR/capture_env.bash"
ROI="${3:-}"
if [[ -z "$ROI" ]]; then
    ROI="$(python3 -B -c 'import json,sys; print(",".join(map(str,json.load(open(sys.argv[1]))["target_roi"])))' "$CAPTURE_RUNTIME_DIR/capture_profile.json")"
else
    # cd so the runtime folder (not ~/arm_ik.py etc. in the caller's cwd) is first on sys.path for python3 -c
    ROI="$(cd "$CAPTURE_RUNTIME_DIR" && python3 -B -c 'import sys; from make_capture_profile import parse_roi; print(*parse_roi(sys.argv[1]), sep=",")' "$ROI")"
fi
printf '촬영 품목=%s / 종류=%s / 자세=%s / ROI=%s\n' "$ITEM" "$PRODUCT" "$ORIENTATION" "$ROI"
mkdir -p "$CAPTURE_RUNTIME_DIR/reports"
RECORD_LOG="$CAPTURE_RUNTIME_DIR/reports/record_${ITEM}_${ORIENTATION}_$(date +%Y%m%d_%H%M%S).log"
printf '실행 로그: %s\n' "$RECORD_LOG"
python3 -u -B "$CAPTURE_RUNTIME_DIR/orbit_capture_ros.py" --execute --profile "$CAPTURE_RUNTIME_DIR/capture_profile.json" --urdf "$CAPTURE_RUNTIME_DIR/r6.urdf" --roi "$ROI" --product "$PRODUCT" --item "$ITEM" --orientation "$ORIENTATION" --key-views 30 --seconds 1200 2>&1 | tee -i "$RECORD_LOG"
