"""Regression tests for swept clearance on the production grid."""

import math

import numpy as np
import pytest

from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkBuildConfig, WalkNode
from m4_planning_core.world import GridGeometry, Occupancy, WorldModel


def check_motion(world, start, end, radius):
    builder = DeterministicWalkBuilder(WalkBuildConfig(radius, 0, 0, 1))
    # The endpoint geometry is the input under test. These are not graph IDs.
    return builder.check_motion(world, WalkNode(0, 0, 0, *start, 0.0),
                                WalkNode(1, 0, 0, *end, 0.0))


CORNER_DISTANCE_M = math.hypot(0.125, 0.125)


@pytest.mark.parametrize("radius,valid", [
    (0.0, True),
    (0.15, True),
    (CORNER_DISTANCE_M - 2e-9, True),
    (CORNER_DISTANCE_M, False),
    (0.177, False),
])
def test_clearance_at_a_rounded_cell_corner_in_both_directions(radius, valid):
    grid = GridGeometry(16, 16, 0.25, -2.0, 3.0)
    elevations = np.zeros((16, 16))
    occupancy = np.zeros((16, 16), dtype=np.int8)
    occupancy[8, 6] = Occupancy.OCCUPIED
    world = WorldModel(grid, elevations, occupancy)
    start, end = (-0.875, 4.125), (0.125, 5.125)

    assert check_motion(world, start, end, radius) == valid
    assert check_motion(world, end, start, radius) == valid


@pytest.mark.parametrize("occupancy_code,elevation", [
    (Occupancy.OCCUPIED, 0.0),
    (Occupancy.UNKNOWN, 0.0),
    (Occupancy.FREE, math.nan),
])
def test_even_zero_radius_cannot_cut_an_unavailable_cell_corner(occupancy_code, elevation):
    elevations = np.zeros((4, 4))
    occupancy = np.zeros((4, 4), dtype=np.int8)
    occupancy[2, 1] = occupancy_code
    elevations[2, 1] = elevation
    world = WorldModel(GridGeometry(4, 4, 1.0), elevations, occupancy)
    start, end = (0.5, 0.5), (3.5, 3.5)

    assert not check_motion(world, start, end, 0.0)
    assert not check_motion(world, end, start, 0.0)
    assert check_motion(world, start, (3.5, 1.5), 0.0)


def test_footprint_can_touch_the_map_boundary_but_cannot_cross_it():
    grid = GridGeometry(4, 4, 0.25, -2.0, 3.0)
    world = WorldModel(grid, np.zeros((4, 4)), np.zeros((4, 4), dtype=np.int8))
    start = (-1.875, 3.25)
    assert check_motion(world, start, (-1.875, 3.875), 0.125)
    assert not check_motion(world, start, (-1.90, 3.875), 0.125)
    assert not check_motion(world, start, (-1.875, 4.0), 0.0)
