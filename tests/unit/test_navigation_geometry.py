"""Unit tests for navigation geometry (approach poses, footprint collision, scan-to-map match)."""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'navigation'))
from navigation.geometry import (LETHAL, Grid, approach_candidates, footprint_collides,  # noqa: E402
                                 footprint_cost, occupied_distance,
                                 preferred_heading_from_surface, scan_match_ratio,
                                 select_approach)

FP = np.array([[0.55, 0.40], [0.55, -0.40], [-0.485, -0.40], [-0.485, 0.40]])


def empty_grid(size=8.0, res=0.05):
    n = int(size / res)
    return Grid(np.zeros((n, n), np.uint8), res, -size / 2, -size / 2)


def put_box(g, x0, x1, y0, y1, val=LETHAL):
    (c0, r0), (c1, r1) = g.world_to_cell(x0, y0), g.world_to_cell(x1, y1)
    g.data[r0:r1 + 1, c0:c1 + 1] = val


def test_candidates_face_the_target_at_standoff():
    for x, y, a, _ in approach_candidates((1.0, 2.0), 0.8, 30):
        assert math.hypot(1.0 - x, 2.0 - y) == pytest.approx(0.8)
        assert math.atan2(2.0 - y, 1.0 - x) == pytest.approx(math.atan2(math.sin(a), math.cos(a)))


def test_footprint_collision_uses_polygon_not_circle():
    g = empty_grid()
    put_box(g, 0.60, 0.80, -0.1, 0.1)            # 5 cm in front of the footprint
    assert not footprint_collides(g, FP, 0.0, 0.0, 0.0)
    assert footprint_collides(g, FP, 0.10, 0.0, 0.0)
    assert not footprint_collides(g, FP, 0.0, 0.0, math.pi / 2)   # rotated: narrow side 0.40


def test_inscribed_cost_is_not_a_collision_for_polygons():
    g = empty_grid()
    put_box(g, -0.2, 0.2, -0.2, 0.2, val=253)
    assert footprint_cost(g, FP, 0, 0, 0) == 253 and not footprint_collides(g, FP, 0, 0, 0)


def test_leaving_the_grid_is_unknown():
    assert footprint_collides(empty_grid(2.0), FP, 0.9, 0.0, 0.0)


def test_preferred_heading_crosses_nearest_table_edge():
    # table centred at (3.0, -2.6), 1.2 x 0.6; bottle 0.15 m inside the north (+y) edge
    h = preferred_heading_from_surface((2.7, -2.45), (3.0, -2.6), (1.2, 0.6))
    assert h == pytest.approx(-math.pi / 2)


def test_select_approach_near_table_edge_is_perpendicular_or_nothing():
    g = empty_grid()
    target = (0.0, 0.0)                           # 0.15 m inside the +x edge of a table
    put_box(g, -1.0, 0.15, -0.3, 0.3)
    pref = preferred_heading_from_surface(target, (-0.425, 0.0), (1.15, 0.6))
    assert pref == pytest.approx(math.pi)
    best = select_approach(g, FP, target, 0.8, 15.0, preferred_heading=pref)
    x, y, a, dev, cost = best[0]
    assert (x, y, dev) == pytest.approx((0.8, 0.0, 0.0), abs=1e-9)
    # 15 deg off, the 0.8 m wide footprint's corner would hit the table: only the perpendicular works
    assert len(best) == 1
    put_box(g, 0.7, 0.8, 0.35, 0.45)              # obstacle beside the only feasible pose
    assert select_approach(g, FP, target, 0.8, 15.0, preferred_heading=pref) == []


def test_select_approach_none_when_enclosed():
    g = empty_grid()
    g.data[:] = LETHAL
    assert select_approach(g, FP, (0, 0), 0.8) == []


def test_scan_match_ratio_good_and_kidnapped():
    m = empty_grid(10.0)
    m.data = m.data.astype(np.int16)
    put_box(m, 2.95, 3.05, -5, 5, val=100)        # wall at x = 3
    dist = occupied_distance(m)
    angles = np.linspace(-0.6, 0.6, 61)
    ranges = 3.0 / np.cos(angles)                 # true laser at the origin facing +x
    ok, n = scan_match_ratio(ranges, -0.6, 1.2 / 60, 25.0, (0, 0, 0), m, dist)
    bad, _ = scan_match_ratio(ranges, -0.6, 1.2 / 60, 25.0, (-1.0, 0.5, 0.4), m, dist)
    assert n == 61 and ok > 0.95 and bad < 0.4


# ---------------------------------------------------------------- free place spots
from navigation.geometry import free_place_spots, required_clearance  # noqa: E402

SPOT_CFG = {'place_radius': 0.033, 'object_gap': 0.03, 'finger_half_span': 0.074,
            'finger_gap': 0.02, 'lateral_margin': 0.05, 'inset': 0.15, 'step': 0.05,
            'end_margin': 0.15}


def test_clearance_accounts_for_open_gripper():
    # finger half-span 0.074 + bottle radius 0.033 + gap 0.02 + margin 0.05
    assert required_clearance(0.033, SPOT_CFG) == pytest.approx(0.177)


def test_spots_avoid_objects_and_slide_along_the_edge():
    # table_2-like: 1.2 x 0.6 at (3.6, 2.4); three objects 0.15 inside the -y edge
    others = [(3.3, 2.25, 0.035), (3.6, 2.25, 0.03), (3.9, 2.25, 0.035)]
    spots = free_place_spots((3.6, 2.4), (1.2, 0.6), others, SPOT_CFG)
    south = [s for s in spots if s[3] == '-y']
    assert south == []                 # front edge full (incl. 0.15 m end margin): other edges used
    assert {s[3] for s in spots} >= {'-x', '+x', '+y'}
    near_end = free_place_spots((3.6, 2.4), (1.2, 0.6), others[:2], SPOT_CFG)
    assert all(abs(s[0] - 3.6) <= 0.6 - 0.15 + 1e-9 for s in near_end if s[3] == '-y')
    for x, y, *_ in spots:
        assert all(math.hypot(x - ox, y - oy) >= required_clearance(r, SPOT_CFG) - 1e-9
                   for ox, oy, r in others)


def test_empty_surface_prefers_the_edge_midpoint():
    spots = free_place_spots((0.0, 0.0), (0.8, 0.6), [], SPOT_CFG)
    first_per_edge = {}
    for s in spots:
        first_per_edge.setdefault(s[3], s)
    assert all(abs(s[4]) < 1e-9 for s in first_per_edge.values())


def test_crowded_surface_has_no_spot():
    others = [(x, y, 0.035) for x in np.arange(-0.4, 0.41, 0.1) for y in np.arange(-0.3, 0.31, 0.1)]
    assert free_place_spots((0.0, 0.0), (0.8, 0.6), others, SPOT_CFG) == []
