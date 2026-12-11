"""DATASET-REC-01 test helper: render a planar checkerboard seen by a pinhole camera (no ROS)."""
import math

import numpy as np

INNER = (9, 6)          # default printed board: 10x7 squares of 25 mm (A4 landscape)
SQUARE_M = 0.025


def k_for_size(k, W, H):
    """Factory 640x360 K; for other sizes keep fx and centre the principal point (test only)."""
    if (W, H) == (640, 360):
        return k
    return (k[0], k[1], W / 2.0, H / 2.0)


def board_texture(inner=INNER, px=40, margin=1):
    cols, rows = inner[0] + 1, inner[1] + 1
    img = np.full(((rows + 2 * margin) * px, (cols + 2 * margin) * px), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                y, x = (r + margin) * px, (c + margin) * px
                img[y:y + px, x:x + px] = 0
    return img, px, margin


def rot(rx, ry, rz):
    import cv2
    R, _ = cv2.Rodrigues(np.array([rx, ry, rz], float))
    return R


def render(K, size, R, t, inner=INNER, square=SQUARE_M, noise_px=0.0, blur=0.0, seed=0):
    """Board frame: origin at first inner corner, x along columns, y along rows, z into the board."""
    import cv2
    W, H = size
    tex, px, margin = board_texture(inner)
    # texture pixel (u,v) -> board metres: first inner corner is at texture ((margin+1)*px, (margin+1)*px)
    s = square / px
    A = np.array([[s, 0, -(margin + 1) * px * s], [0, s, -(margin + 1) * px * s], [0, 0, 1]])
    Km = np.array([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1]])
    M = np.column_stack([R[:, 0], R[:, 1], t])
    Hm = Km @ M @ A
    img = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_LINEAR, borderValue=200)
    if blur > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    if noise_px > 0:
        rng = np.random.default_rng(seed)
        sh = rng.normal(0, noise_px, 2)
        Ms = np.float32([[1, 0, sh[0]], [0, 1, sh[1]]])
        img = cv2.warpAffine(img, Ms, (W, H), borderValue=200)
        img = np.clip(img.astype(float) + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)
    return img


def front_pose(dist=0.5, dx=0.0, rot_deg=0.0, inner=INNER, square=SQUARE_M):
    """Board facing the camera at dist, centred, moved dx (m) sideways and rotated rot_deg about the vertical axis."""
    w, h = (inner[0] - 1) * square, (inner[1] - 1) * square
    R = rot(0.0, math.radians(rot_deg), 0.0)
    centre = np.array([dx, 0.0, dist])
    t = centre - R @ np.array([w / 2, h / 2, 0.0])
    return R, t


def render_board(K, size, dx=0.0, rot_deg=0.0, noise_px=0.0, seed=0, dist=0.5):
    R, t = front_pose(dist, dx, rot_deg)
    return render(K, size, R, t, noise_px=noise_px, seed=seed)


def calib_views(K, size, n=18, seed=1, blur=0.0):
    """n varied views spread over the image (for calibration tests)."""
    rng = np.random.default_rng(seed)
    out = []
    W, H = size
    grid = [(-1, -1), (0, -1), (1, -1), (-1, 0), (0, 0), (1, 0), (-1, 1), (0, 1), (1, 1)]
    for i in range(n):
        gx, gy = grid[i % 9]
        dist = rng.uniform(0.45, 0.60)
        R = rot(rng.normal(0, 0.25), rng.normal(0, 0.25), rng.normal(0, 0.1))
        w, h = (INNER[0] - 1) * SQUARE_M, (INNER[1] - 1) * SQUARE_M
        cx = gx * dist * (W / 2 - 150) / K[0]
        cy = gy * dist * (H / 2 - 95) / K[1]
        t = np.array([cx, cy, dist]) - R @ np.array([w / 2, h / 2, 0.0])
        out.append(render(K, size, R, t, blur=blur, seed=i))
    return out
