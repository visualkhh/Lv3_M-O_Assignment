"""Shared helpers of tools/camera_check_render.py and tools/fit_wrist_camera.py."""
import numpy as np


def red_box(rgb):
    """(top, bottom, left, right) rows/cols of the red can, None if not found."""
    x = rgb.astype(float)
    r, g, b = x[..., 0], x[..., 1], x[..., 2]
    mask = (r > 70) & (r > 1.7*g) & (r > 1.5*b)
    rows, cols = np.flatnonzero(mask.sum(1) >= 4), np.flatnonzero(mask.sum(0) >= 4)
    if len(rows) < 8 or len(cols) < 4:
        return None
    # keep the largest run of rows / columns (drops stray red pixels elsewhere)
    def run(idx):
        splits = np.split(idx, np.flatnonzero(np.diff(idx) > 3) + 1)
        best = max(splits, key=len)
        return int(best[0]), int(best[-1])
    (top, bottom), (left, right) = run(rows), run(cols)
    return top, bottom, left, right
