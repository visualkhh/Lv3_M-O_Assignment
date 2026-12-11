#!/bin/bash
# YOLO-ITEM-01 학습 1회. Lv3 Y2: 학습·평가 중 Ollama 모델이 올라와 있으면 안 되고 Isaac도 동시에 안 돌린다 → 확인 기록 후 실행.
# 메모리 상한(12-09 OOM 규칙): systemd-run --user --scope MemoryMax=4G, workers 4.
# 사용: bash run_train.sh [OUT] [--epochs N(시험용)]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$HOME/waffle-mpx-lyrical/artifacts/yolo_item_v1}"; shift || true
mkdir -p "$OUT/logs"
G="$OUT/logs/gpu_check_$(date +%Y%m%dT%H%M%S).txt"
{ date; nvidia-smi; echo '--- compute apps'; nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv;
  echo '--- ollama ps'; (command -v ollama >/dev/null && ollama ps) || echo 'ollama 없음'; } > "$G" 2>&1
if command -v ollama >/dev/null && [ "$(ollama ps 2>/dev/null | tail -n +2 | grep -c .)" != "0" ]; then
  echo "멈춤(Y2): Ollama 모델이 GPU에 올라와 있음 — 기록 $G"; ollama ps; exit 3; fi
if nvidia-smi --query-compute-apps=process_name --format=csv,noheader | grep -qi -E 'isaac|kit|ollama|python'; then
  echo "멈춤(Y2): GPU를 쓰는 다른 계산 프로세스가 있음 — 기록 $G"; nvidia-smi --query-compute-apps=pid,process_name --format=csv; exit 3; fi
echo "GPU 확인 기록: $G"
export YOLO_OFFLINE=1
exec systemd-run --user --scope -p MemoryMax=4G --quiet -- "$HOME/yolo-venv/bin/python" -u "$HERE/train_yolo_item.py" --out "$OUT" "$@"
