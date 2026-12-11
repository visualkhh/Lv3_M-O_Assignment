#!/usr/bin/env bash
set -e -o pipefail
CAPTURE_RUNTIME_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$CAPTURE_RUNTIME_DIR/capture_env.bash"
mkdir -p "$CAPTURE_RUNTIME_DIR/reports"
UNFOLD_LOG="$CAPTURE_RUNTIME_DIR/reports/unfold_operator_$(date +%Y%m%d_%H%M%S).log"
printf '펴기 단독 실행. 촬영 launch는 자동으로 시작하지 않습니다.\n로그: %s\n' "$UNFOLD_LOG"
python3 -u -B "$HOME/p3_capture_release_v13m/r6_capture_move.py" execute --kind unfold --plan "$HOME/p3_capture_release_v13m/move_plan_unfold_B.json" --plan-sha256 313c2737f840d548a5c07bd174310d4dfc226895d2132493cd411da7f7a92fb8 --operator-watch 2>&1 | tee -i "$UNFOLD_LOG"
