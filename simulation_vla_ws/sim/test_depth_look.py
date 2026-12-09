"""python3 -m pytest sim/test_depth_look.py"""
import numpy as np

import depth_look as D

FX = 455.956          # real colour camera_info at 640 x 360 (2026-12-09)


def scene(near=None, near_z=.12, far=.30):
    d = np.full((360, 640), far, np.float32)
    if near is not None:
        d[:, near[0]:near[1]] = near_z
    return d


def test_flat_wall_is_kept():
    out = D.realsense_aligned(scene(), FX)
    assert out.shape == (360, 640)
    assert np.allclose(out, .30)


def test_shadow_left_of_near_object():
    out = D.realsense_aligned(scene(near=(400, 460)), FX)
    row = out[180]
    assert np.allclose(row[420:440], .12)                        # the object itself
    assert np.allclose(row[470:], .30)                           # right of it: seen
    gap = np.flatnonzero(row[:400] == 0)
    width = FX*D.BASELINE*(1/.12 - 1/.30)                       # expected band in colour px (~114)
    assert abs(len(gap) - width) < 6, (len(gap), width)
    assert gap.max() >= 396                                      # the band touches the object's left edge


def test_too_near_is_dropped():
    out = D.realsense_aligned(scene(near=(300, 340), near_z=.06), FX)
    assert (out[180, 305:335] == 0).all()
    assert D.MIN_Z == .10


def test_blocky_edges():
    out = D.realsense_aligned(scene(near=(401, 460), near_z=.25, far=.27), FX)
    edges = np.flatnonzero(np.diff(out[180]) != 0)
    # steps happen only at depth-pixel boundaries: every run between changes is at least 2 colour px
    runs = np.diff(np.concatenate([[0], edges + 1, [640]]))
    assert runs.min() >= 2


def test_noise_grows_with_distance():
    rng = np.random.default_rng(0)
    near = D.realsense_aligned(np.full((360, 640), .3, np.float32), FX, rng)
    far = D.realsense_aligned(np.full((360, 640), 1.2, np.float32), FX, rng)
    s_near, s_far = near.std(), far.std()
    assert .0003 < s_near < .0012                                 # ~0.65 mm at 0.3 m
    assert 12 < s_far/s_near < 20                                 # ~ z^2


def test_nan_inf_are_no_depth():
    d = scene()
    d[:10] = np.inf
    d[10:20] = np.nan
    out = D.realsense_aligned(d, FX)
    assert (out[:18] == 0).all() and np.isfinite(out).all()


def test_occluder_right_of_frame_shades_it():
    w, M = 640, D.right_margin(FX)
    d = np.full((360, w + M), .30, np.float32)
    d[:, w + 20:w + 80] = .06                                    # a finger just right of the colour frame
    out = D.realsense_aligned(d, FX, width=w)
    assert out.shape == (360, w)
    width = FX*D.BASELINE*(1/.06 - 1/.30)                        # ~304 px of shadow reaching into the frame
    gap = np.flatnonzero(out[180] == 0)
    assert abs(gap.min() - (w + 20 - width)) < 6 and gap.max() == w - 1


def test_extended_film_keeps_the_colour_pixels():
    wide, aperture, offset = D.extended_film(640, FX, 325.63)
    assert wide == 640 + D.right_margin(FX)
    focal = FX*20./640
    assert abs(focal*wide/aperture - FX) < 1e-6                  # same fx
    assert abs((wide/2 - offset*wide/aperture) - 325.63) < 1e-6  # same cx
