#!/usr/bin/env bash
# srf-recycling-ws의 AI 자산만 우리 ai/assets로 복사한다. srf 저장소는 읽기만 한다.
#   SRF_WS=/path/to/srf-recycling-ws scripts/fetch_ai_assets.sh
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/.." && pwd)"
SRF_WS="${SRF_WS:-/Users/hyunhakim/workspace/visualkhh/source/ros2/srf-recycling-ws}"

if [ ! -d "$SRF_WS/artifacts/models" ]; then
  echo "srf 워크스페이스를 찾을 수 없다: $SRF_WS" >&2
  exit 1
fi

mkdir -p "$root/ai/assets/detector/r4" "$root/ai/assets/vla/v2" \
         "$root/ai/assets/vlm/v3" "$root/ai/datasets"

echo "[ai] detector r4"
cp -a "$SRF_WS/artifacts/models/detector/r4/." "$root/ai/assets/detector/r4/"

echo "[ai] VLA head v2"
cp -a "$SRF_WS/artifacts/models/vla/onnx/v2/." "$root/ai/assets/vla/v2/"

echo "[ai] VLM v3 (978MB)"
cp -a "$SRF_WS/artifacts/models/vlm/runs/v3/merged/." "$root/ai/assets/vlm/v3/"

echo "[ai] dataset symlink (2.2GB, gitignore)"
ln -sfn "$SRF_WS/artifacts/datasets/detector/r4" "$root/ai/datasets/detector_r4"

echo "[ai] done"
du -sh "$root/ai/assets" 2>/dev/null || true
