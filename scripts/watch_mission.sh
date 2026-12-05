#!/usr/bin/env bash
# 맥 브라우저에서 분리수거 미션을 실시간으로 본다.
#
#   scripts/watch_mission.sh
#   VIEWER_PORT=8097 SIM_START_DELAY=10 scripts/watch_mission.sh
#
# 기본은 더미 AI 모드다. 실제 r4/VLA 서버를 쓰려면 먼저
# scripts/run_real_ai_sim.sh 로 서버를 띄우거나 USE_REAL_AI=true로 실행한다.
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/.." && pwd)"
cd "$root"

PORT="${VIEWER_PORT:-8097}"
START_DELAY="${SIM_START_DELAY:-10}"
SCENE="${SIM_SCENE:-normal}"
ITEMS="${SIM_ITEMS:-all}"
EXPECTED="${SIM_EXPECTED:-true}"
USE_REAL_AI="${USE_REAL_AI:-false}"
LOG="${WATCH_LOG:-/tmp/project3_watch.log}"
TIMEOUT="${SIM_TIMEOUT:-180}"
NAME="project3-watch-$$"

export VIEWER_PORT="$PORT"
export USE_REAL_AI

cleanup() {
  docker rm -f "$NAME" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml --profile sim up -d viewer

echo "[watch] starting mission (viewer port $PORT, scene=$SCENE, items=$ITEMS)"
docker compose -f docker/compose.yaml --profile sim run --rm \
  --name "$NAME" \
  -e USE_REAL_AI="$USE_REAL_AI" -e SIM_VIEWER=false \
  -e SIM_ITEMS="$ITEMS" -e SIM_SCENE="$SCENE" \
  -e SIM_EXPECTED="$EXPECTED" -e SIM_START_DELAY="$START_DELAY" \
  -e SIM_TIMEOUT="$TIMEOUT" \
  sim >"$LOG" 2>&1 &
sim_pid=$!

ready=false
for _ in $(seq 1 90); do
  if curl -fsS "http://127.0.0.1:$PORT/health" >/dev/null 2>&1; then
    ready=true
    break
  fi
  if ! kill -0 "$sim_pid" 2>/dev/null; then
    break
  fi
  sleep 1
done

if [ "$ready" != "true" ]; then
  echo "[watch] 뷰어가 뜨지 않았다. 로그:"
  tail -40 "$LOG" || true
  exit 1
fi

echo "[watch] viewer: http://localhost:$PORT"
if [ "${WATCH_NO_OPEN:-0}" != "1" ] && command -v open >/dev/null 2>&1; then
  open "http://localhost:$PORT"
fi
echo "[watch] mission running... Ctrl-C로 중단"

wait "$sim_pid" || true

echo "[watch] --- mission result ---"
grep -E "SIM OK|FAIL:|data: scene=" "$LOG" | tail -5 || tail -20 "$LOG"
echo "[watch] viewer stays up: http://localhost:$PORT"
echo "[watch] stop viewer: docker compose -f docker/compose.yaml --profile sim stop viewer"
