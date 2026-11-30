"""Tests for tools/eval/victims.py with hand-placed boxes and reports."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from victims import align, score, world_boxes  # noqa: E402

BOXES = [("cuadrado_rojo_1", 1.0, 0.0, True), ("cuadrado_rojo_2", 0.0, 2.0, True),
         ("cuadrado_azul_1", 2.0, 2.0, False)]


def test_all_found():
    r = score([(1.03, 0.0), (0.0, 1.95)], BOXES)
    assert len(r["hits"]) == 2 and r["missed"] == [] and r["false"] == []
    assert r["hits"][0][2] == pytest.approx(0.03, abs=1e-6) or r["hits"][1][2] < 0.06


def test_missed_and_false():
    r = score([(1.0, 0.1), (2.1, 2.0), (-1.0, -1.0)], BOXES)
    assert [h[0] for h in r["hits"]] == ["cuadrado_rojo_1"]
    assert r["missed"] == ["cuadrado_rojo_2"]
    kinds = sorted(f[1] for f in r["false"])
    assert kinds == ["false victim cuadrado_azul_1", "nothing"]


def test_too_far_is_not_a_hit():
    r = score([(1.3, 0.0)], BOXES)                     # 0.3 m > 0.25 m
    assert r["hits"] == [] and r["false"][0][1] == "nothing"


def test_two_reports_on_one_box_count_once():
    r = score([(1.0, 0.0), (1.1, 0.0)], BOXES)
    assert len(r["hits"]) == 1 and len(r["duplicates"]) == 1 and r["false"] == []


def test_align_rotates_and_translates():
    (p,) = align([(1.0, 0.0)], math.pi / 2, 0.5, 0.0)
    assert p == pytest.approx((0.5, 1.0))


def test_world_boxes_reads_a_victim_world():
    here = os.path.dirname(os.path.abspath(__file__))
    world = os.path.join(here, "..", "..", "..", "src", "yahboom_rosmaster_gazebo", "worlds",
                         "maze_1_6x5_victimas.world")
    boxes = world_boxes(world)
    assert sorted(b[0] for b in boxes) == ["cuadrado_azul_1", "cuadrado_azul_2",
                                           "cuadrado_rojo_1", "cuadrado_rojo_2"]
    assert sum(b[3] for b in boxes) == 2
