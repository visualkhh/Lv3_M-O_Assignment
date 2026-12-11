#!/bin/bash
# YOLO-ITEM-01 평가: tau(검증으로만 τ 고정) → eb(EB·A5·A6) 각 1회. Lv3 Y2 GPU 확인 기록 뒤 실행, MemoryMax 4G.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="$HOME/waffle-mpx-lyrical/artifacts/yolo_item_v1"
mkdir -p "$OUT/logs"
G="$OUT/logs/gpu_check_eval_$(date +%Y%m%dT%H%M%S).txt"
{ date; nvidia-smi; echo '--- ollama ps'; (command -v ollama >/dev/null && ollama ps) || echo 'ollama 없음'; } > "$G" 2>&1
if command -v ollama >/dev/null && [ "$(ollama ps 2>/dev/null | tail -n +2 | grep -c .)" != "0" ]; then
  echo "멈춤(Y2): Ollama 모델이 GPU에 올라와 있음 — 기록 $G"; exit 3; fi
if nvidia-smi --query-compute-apps=process_name --format=csv,noheader | grep -qi -E 'isaac|kit|ollama|python'; then
  echo "멈춤(Y2): GPU를 쓰는 다른 계산 프로세스가 있음 — 기록 $G"; exit 3; fi
export YOLO_OFFLINE=1
for c in tau eb; do
  systemd-run --user --scope -p MemoryMax=4G --quiet -- "$HOME/yolo-venv/bin/python" -u "$HERE/yolo_item_eval.py" "$c"
done
