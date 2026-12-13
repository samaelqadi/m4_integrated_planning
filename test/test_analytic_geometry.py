"""Reference answers for the continuous geometric checker."""

import math

import pytest

from m4_planning_core.analytic_geometry import (
    AnalyticSpace, Box, Region, check_point, check_segment, segment_box_distance,
)


SQUARE = Box((0, 0), (1, 1))
CUBE = Box((0, 0, 0), (1, 1, 1))


@pytest.mark.parametrize("start,end,box,distance", [
    ((0.5, 0.5), (0.5, 0.5), SQUARE, 0.0),
    ((1.25, 1.25), (1.25, 1.25), SQUARE, math.sqrt(2) / 4),
    ((-1, 0.5), (2, 0.5), SQUARE, 0.0),
    ((-1, 1), (1, -1), SQUARE, 0.0),
    ((-2, 0.5), (-1, 0.5), SQUARE, 1.0),
    ((-1, 1.5), (2, 1.5), SQUARE, 0.5),
    ((-1, 0.5, 0.5), (2, 0.5, 0.5), CUBE, 0.0),
    ((-1, 0.5, 1.25), (2, 0.5, 1.25), CUBE, 0.25),
    ((-1, 0.5, 0), (0, 0.5, 1), CUBE, 0.0),
    ((-1, 0.5, 0.75), (0.75, 0.5, 2.5), CUBE, math.sqrt(2) * 0.375),
    ((-1, 0.5, -0.1), (2, 0.5, -0.1), CUBE, 0.1),
])
def test_known_segment_box_distances(start, end, box, distance):
    assert segment_box_distance(start, end, box) == pytest.approx(distance, abs=1e-12)
    assert segment_box_distance(end, start, box) == pytest.approx(distance, abs=1e-12)


def test_lower_upper_and_footprint_boundary_conventions():
    space = AnalyticSpace(Box((0, 0), (4, 4)))
    assert check_point(space, (0, 0)).valid
    assert check_point(space, (4, 2)).reason == "outside_bounds"
    assert check_point(space, (-1e-10, 2)).reason == "outside_bounds"
    assert check_segment(space, (0.25, 2), (3.75, 2), 0.25).valid
    assert check_segment(space, (0.25, 2), (3.8, 2), 0.25).reason == "outside_bounds"


def test_clearance_uses_euclidean_distance_with_conservative_tangency():
    obstacle = Region("square", Box((1, 1), (2, 2)))
    space = AnalyticSpace(Box((0, 0), (4, 4)), (obstacle,))
    assert check_point(space, (1.5, 1.5)).reason == "obstacle"
    assert check_point(space, (0.8, 0.8), 0.25).valid
    result = check_point(space, (0.75, 1.5), 0.25)
    assert (result.reason, result.region, result.distance_m) == ("obstacle", "square", 0.25)
    assert check_point(space, (0.75, 1.5), 0.25 - 2e-9).valid
    assert not check_point(space, (0.75, 1.5), 0.25 - 0.5e-9).valid


def test_thin_obstacle_and_unknown_space_are_checked_over_the_full_segment():
    thin = Region("thin wall", Box((2, 0.5), (2.00001, 1.5)))
    unknown = Region("unknown", Box((2, 2.5), (3, 3.5)))
    space = AnalyticSpace(Box((0, 0), (4, 4)), (thin,), (unknown,))
    start, end = (1.0, 1.0), (3.5, 1.0)
    assert check_point(space, start).valid and check_point(space, end).valid
    assert check_segment(space, start, end).reason == "obstacle"
    assert check_segment(space, (1, 3), (3.5, 3)).reason == "unknown"
    assert check_point(space, (2.5, 3)).reason == "unknown"
    assert check_segment(space, (1, 2), (3.5, 2)).valid


@pytest.mark.parametrize("start,end,radius", [
    ((0, 0, 0), (1, 1), 0),
    ((float("nan"), 0), (1, 1), 0),
    ((0, 0), (1, 1), -1),
    ((0, 0), (1, 1), float("inf")),
])
def test_malformed_segment_or_clearance_is_rejected(start, end, radius):
    with pytest.raises(ValueError):
        check_segment(AnalyticSpace(SQUARE), start, end, radius)
