"""Tests for sar_perception.detector on synthetic frames with a known answer.

The camera is the simulated one: 320 x 240, focal length 271.8 px, centred, level, CAM_H
above the floor. A box is drawn as its front face: a rectangle whose pixel size follows
from its size in metres and its distance (pinhole model), with that distance in the depth
image; everything else is a grey wall 4 m away.
"""
import cv2
import numpy as np
import pytest

from sar_perception.detector import DetectorConfig, Intrinsics, detect

W, H = 320, 240
K = Intrinsics(fx=271.8, fy=271.8, cx=(W - 1) / 2, cy=(H - 1) / 2)
CAM_H = 0.12                     # m above the floor
RED, BLUE, DARK_RED = (20, 20, 200), (200, 30, 30), (10, 10, 90)     # BGR
# optical (x right, y down, z forward) -> base_footprint (x forward, y left, z up)
BASE_FROM_OPTICAL = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, CAM_H], [0, 0, 0, 1.0]])


def scene():
    return np.full((H, W, 3), 128, np.uint8), np.full((H, W), 4.0, np.float32)


def box(bgr, depth, z, x=0.0, color=RED, width=0.25, height=0.30, bottom=0.0):
    """Draw a box face `z` m ahead, centre `x` m to the right, its bottom `bottom` m up."""
    u0 = int(round(K.cx + (x - width / 2) * K.fx / z))
    u1 = int(round(K.cx + (x + width / 2) * K.fx / z))
    v_top = int(round(K.cy + (CAM_H - bottom - height) * K.fy / z))
    v_bot = int(round(K.cy + (CAM_H - bottom) * K.fy / z))
    cv2.rectangle(bgr, (u0, v_top), (u1, v_bot), color, -1)
    depth[max(v_top, 0):v_bot + 1, max(u0, 0):u1 + 1] = z
    return bgr, depth


def run(bgr, depth, **kw):
    return detect(bgr, depth, K, DetectorConfig(**kw), BASE_FROM_OPTICAL)


def test_red_box_is_detected_where_it_is():
    blobs = run(*box(*scene(), z=1.5, x=0.2))
    assert len(blobs) == 1 and blobs[0].accepted
    b = blobs[0]
    assert b.depth == pytest.approx(1.5)
    assert b.size[0] == pytest.approx(0.25, abs=0.02)
    assert b.size[1] == pytest.approx(0.30, abs=0.02)
    # Box centre: half a box behind the face, along the ray (about +0.125 m in z).
    assert b.point[0] == pytest.approx(0.2 * 1.625 / 1.5, abs=0.02)
    assert b.point[2] == pytest.approx(1.62, abs=0.02)
    assert abs(b.bottom) < 0.02


def test_blue_box_is_ignored():
    assert run(*box(*scene(), z=1.5, color=BLUE)) == []


def test_red_hue_on_both_ends_of_the_circle():
    for hue in (2, 176):
        hsv = np.uint8([[[hue, 220, 200]]])
        bgr = tuple(int(c) for c in cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[0, 0])
        blobs = run(*box(*scene(), z=1.2, color=bgr))
        assert len(blobs) == 1 and blobs[0].accepted, hue


def test_dark_red_in_shadow_still_counts():
    blobs = run(*box(*scene(), z=1.2, color=DARK_RED))
    assert len(blobs) == 1 and blobs[0].accepted


def test_box_cut_by_the_image_border_waits_for_a_better_view():
    blobs = run(*box(*scene(), z=1.0, x=0.6))          # right part outside the image
    assert len(blobs) == 1 and blobs[0].rejected_by == "border"


def test_small_red_thing_is_not_a_box():
    blobs = run(*box(*scene(), z=0.8, width=0.08, height=0.08))
    assert len(blobs) == 1 and blobs[0].rejected_by == "width"


def test_tall_red_thing_is_not_a_box():
    blobs = run(*box(*scene(), z=2.0, width=0.25, height=0.6))
    assert blobs[0].rejected_by == "height"


def test_too_far_to_trust():
    blobs = run(*box(*scene(), z=3.0))
    assert len(blobs) == 1 and blobs[0].rejected_by == "range"


def test_floating_box_is_not_on_the_floor():
    blobs = run(*box(*scene(), z=1.5, bottom=0.3))
    assert len(blobs) == 1 and blobs[0].rejected_by == "floor"


def test_hollow_outline_fails_fill():
    bgr, depth = box(*scene(), z=1.2)
    bgr2, _ = scene()
    u0, u1 = int(K.cx - 0.125 * K.fx / 1.2), int(K.cx + 0.125 * K.fx / 1.2)
    v0, v1 = int(K.cy + (CAM_H - 0.3) * K.fy / 1.2), int(K.cy + CAM_H * K.fy / 1.2)
    cv2.rectangle(bgr2, (u0, v0), (u1, v1), RED, 5)    # just the outline, 5 px thick
    blobs = run(bgr2, depth)
    assert len(blobs) == 1 and blobs[0].rejected_by == "fill"


def test_median_depth_ignores_wall_pixels_at_the_edges():
    bgr, depth = box(*scene(), z=1.5)
    ys, xs = np.nonzero((bgr == RED).all(axis=2))
    edge = (xs == xs.min()) | (xs == xs.max()) | (ys == ys.min())
    depth[ys[edge], xs[edge]] = 4.0                    # edge pixels see the wall behind
    blobs = run(bgr, depth)
    assert blobs[0].accepted and blobs[0].depth == pytest.approx(1.5)


def test_no_depth_reading():
    bgr, depth = box(*scene(), z=1.5)
    depth[:] = np.nan
    blobs = run(bgr, depth)
    assert blobs[0].rejected_by == "no_depth"


def test_two_boxes_two_detections():
    bgr, depth = box(*scene(), z=1.5, x=-0.4)
    bgr, depth = box(bgr, depth, z=2.0, x=0.4)
    blobs = run(bgr, depth)
    assert sorted(round(b.depth, 1) for b in blobs if b.accepted) == [1.5, 2.0]


def wall_edge(bgr, depth, z, u_from=None, u_to=None):
    """A grey wall `z` m ahead covering image columns [u_from, u_to)."""
    bgr[:, u_from:u_to] = (90, 110, 120)
    depth[:, u_from:u_to] = z
    return bgr, depth


def test_box_partly_hidden_behind_a_wall_edge_is_accepted():
    # Box 1.5 m ahead, centre 0.1 m right; a wall edge 0.8 m ahead hides its left 60 %.
    bgr, depth = box(*scene(), z=1.5, x=0.1)
    u_left = K.cx + (0.1 - 0.125) * K.fx / 1.5
    hide_to = int(round(u_left + 0.15 * K.fx / 1.5))
    bgr, depth = wall_edge(bgr, depth, 0.8, 0, hide_to)
    blobs = run(bgr, depth)
    assert len(blobs) == 1 and blobs[0].accepted
    b = blobs[0]
    assert b.hidden == "left" and b.size[0] < 0.17
    # Centre from the visible right edge: the true x, not the visible part's centre.
    assert b.point[0] == pytest.approx(0.1 * 1.625 / 1.5, abs=0.03)


def test_hidden_on_the_right():
    bgr, depth = box(*scene(), z=1.2, x=-0.1)
    u_right = K.cx + (-0.1 + 0.125) * K.fx / 1.2
    hide_from = int(round(u_right - 0.12 * K.fx / 1.2))
    bgr, depth = wall_edge(bgr, depth, 0.7, hide_from, W)
    blobs = run(bgr, depth)
    assert len(blobs) == 1 and blobs[0].accepted and blobs[0].hidden == "right"
    assert blobs[0].point[0] == pytest.approx(-0.1 * 1.325 / 1.2, abs=0.03)


def test_narrow_red_thing_with_nothing_nearer_beside_it_is_still_rejected():
    blobs = run(*box(*scene(), z=1.5, width=0.08))      # right height, too narrow, in the open
    assert len(blobs) == 1 and blobs[0].rejected_by == "width" and blobs[0].hidden is None


def test_a_sliver_of_a_hidden_box_is_ignored():
    bgr, depth = box(*scene(), z=2.0, x=0.0)
    u_right = K.cx + 0.125 * K.fx / 2.0
    bgr, depth = wall_edge(bgr, depth, 1.0, 0, int(round(u_right - 0.02 * K.fx / 2.0)))
    blobs = run(bgr, depth)
    assert all(b.rejected_by == "width" for b in blobs)


def test_blue_box_is_found_as_a_non_victim_with_the_other_mask():
    from sar_perception.detector import colour_name, other_mask
    bgr, depth = box(*scene(), z=1.5, color=BLUE)
    cfg = DetectorConfig()
    assert run(bgr, depth) == []                              # not a victim: never red
    blobs = detect(bgr, depth, K, cfg, BASE_FROM_OPTICAL, mask=other_mask(bgr, cfg))
    assert len(blobs) == 1 and blobs[0].accepted               # but a box of the right size
    assert colour_name(bgr, blobs[0].bbox) == "blue"


def test_red_box_is_not_in_the_other_mask():
    from sar_perception.detector import other_mask
    bgr, depth = box(*scene(), z=1.5)
    cfg = DetectorConfig()
    assert detect(bgr, depth, K, cfg, BASE_FROM_OPTICAL, mask=other_mask(bgr, cfg)) == []
