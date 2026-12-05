#!/usr/bin/env python3
"""r4 검출기 스모크 테스트. ai/.venv 또는 onnxruntime/Pillow가 있는 환경에서 실행."""

from __future__ import annotations

import json
import sys
from pathlib import Path

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))

import detector  # noqa: E402


def main() -> int:
    root = Path(__file__).resolve().parent
    model = root.parent / "assets" / "detector" / "r4"
    samples = sorted((root / "samples").glob("*.png"))
    if not model.exists():
        print(f"모델이 없다: {model}\nscripts/fetch_ai_assets.sh 먼저 실행", file=sys.stderr)
        return 1
    if not samples:
        print("샘플 이미지가 없다", file=sys.stderr)
        return 1

    det = detector.Detector(model, device="cpu")
    print(f"model={det.name} provider={det.provider} classes={len(det.classes)}")
    total = 0
    for image_path in samples:
        objects = json.loads(det.answer(Image.open(image_path).convert("RGB")))
        total += len(objects)
        print(f"{image_path.name}: {len(objects)} objects")
        for obj in objects[:6]:
            print(f"  {obj['category']}/{obj['label']} bbox={obj['bbox']}")
    if total == 0:
        print("검출 0개 — 모델/샘플 확인 필요", file=sys.stderr)
        return 1
    print(f"OK: {total} detections")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
