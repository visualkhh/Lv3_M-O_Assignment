#!/usr/bin/env bash
# PC에서 r4 검출 서버 + VLA 서버를 띄우고, Docker ROS 2 미션을 실제 AI로 1회 실행한다.
# Pi 배포에서는 이 스크립트의 서버들이 **PC**에서 돌고, Pi는 ROS 2 클라이언트만 돈다.
#
#   scripts/run_real_ai_sim.sh
#   DETECTOR_PORT=8770 VLA_PORT=8765 scripts/run_real_ai_sim.sh
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/.." && pwd)"
SRF_WS="${SRF_WS:-/Users/hyunhakim/workspace/visualkhh/source/ros2/srf-recycling-ws}"

DETECTOR_PORT="${DETECTOR_PORT:-8770}"
VLA_PORT="${VLA_PORT:-8765}"
DETECTOR_PY="${DETECTOR_PYTHON:-$root/ai/.venv/bin/python}"
VLA_PY="${VLA_PYTHON:-$SRF_WS/tools/.venv/bin/python}"
VLA_DEVICE="${VLA_DEVICE:-auto}"
VIEWER_PORT="${VIEWER_PORT:-8097}"
SIM_START_DELAY="${SIM_START_DELAY:-10}"
export VIEWER_PORT
export USE_REAL_AI=true

for path in \
  "$root/ai/assets/detector/r4/detector.onnx" \
  "$root/ai/assets/vla/v2/vla_head.onnx" \
  "$root/ai/assets/vlm/v3/model.safetensors"; do
  if [ ! -f "$path" ]; then
    echo "AI 자산이 없다: $path"
    echo "먼저 실행: scripts/fetch_ai_assets.sh"
    exit 1
  fi
done
[ -x "$DETECTOR_PY" ] || { echo "detector venv 없음: $DETECTOR_PY"; echo "ai/.venv/bin/pip install -r ai/detector/requirements.txt"; exit 1; }
[ -x "$VLA_PY" ] || { echo "VLA python 없음: $VLA_PY"; echo "VLA_PYTHON=... 또는 ai/vla/requirements.txt로 venv 생성"; exit 1; }

detector_pid=""
vla_pid=""
cleanup() {
  [ -n "$vla_pid" ] && kill "$vla_pid" 2>/dev/null || true
  [ -n "$detector_pid" ] && kill "$detector_pid" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[real-ai] detector :$DETECTOR_PORT (r4)"
"$DETECTOR_PY" "$root/ai/detector/server.py" \
  --onnx "$root/ai/assets/detector/r4" \
  --host 0.0.0.0 --port "$DETECTOR_PORT" \
  > /tmp/project3_detector_r4.log 2>&1 &
detector_pid=$!

echo "[real-ai] VLA :$VLA_PORT (v2 head + v3 VLM)"
"$VLA_PY" "$root/ai/vla/server.py" \
  --onnx "$root/ai/assets/vla/v2/vla_head.onnx" \
  --vlm "$root/ai/assets/vlm/v3" \
  --device "$VLA_DEVICE" --host 0.0.0.0 --port "$VLA_PORT" \
  > /tmp/project3_vla.log 2>&1 &
vla_pid=$!

for i in $(seq 1 60); do
  detector_ok="$(curl -fsS "http://127.0.0.1:$DETECTOR_PORT/health" 2>/dev/null || true)"
  vla_ok="$(curl -fsS "http://127.0.0.1:$VLA_PORT/health" 2>/dev/null || true)"
  [ -n "$detector_ok" ] && [ -n "$vla_ok" ] && break
  sleep 1
done
if [ -z "${detector_ok:-}" ] || [ -z "${vla_ok:-}" ]; then
  echo "[real-ai] 서버 health 실패"
  tail -40 /tmp/project3_detector_r4.log /tmp/project3_vla.log 2>/dev/null || true
  exit 1
fi
echo "[real-ai] detector: $detector_ok"
echo "[real-ai] vla: $vla_ok"

cd "$root"
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml --profile sim up -d viewer
echo "[real-ai] viewer: http://localhost:$VIEWER_PORT"
docker compose -f docker/compose.yaml --profile sim run --rm \
  -e SIM_VIEWER=false \
  -e USE_REAL_AI=true -e SIM_START_DELAY="$SIM_START_DELAY" \
  -e SIM_ITEMS=all -e SIM_SCENE=normal -e SIM_EXPECTED=true \
  -e "DETECTOR_URL=http://host.docker.internal:$DETECTOR_PORT/detect" \
  -e "VLA_URL=http://host.docker.internal:$VLA_PORT/act" \
  sim
