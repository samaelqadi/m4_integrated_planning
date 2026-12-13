"""Independent geometric and kinematic checks for heading-aware WALK validation."""

import math

import numpy as np
import pytest

from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region, check_segment
from m4_planning_core.graph import NodeMode
from m4_planning_core.walk_graph import WalkBuildConfig
from m4_planning_core.world import GridGeometry, Occupancy, WorldModel


def scene(block=None, *, elevation=None, radius=0.2):
    geometry = GridGeometry(4, 4, 1.0)
    heights = np.zeros((4, 4)) if elevation is None else elevation
    occupancy = np.full((4, 4), Occupancy.FREE)
    obstacles, unknown = (), ()
    if block is not None:
        occupancy[1, 1] = block
        patch = (Region("patch", Box((1, 1), (2, 2))),)
        if block == Occupancy.UNKNOWN:
            unknown = patch
        else:
            obstacles = patch
    space = AnalyticSpace(Box((0, 0), (4, 4)), obstacles, unknown)
    return WorldModel(geometry, heights, occupancy), WalkBuildConfig(radius, 0.05, 0.08, 1), space


@pytest.mark.parametrize("block,y,expected", [
    (None, 1.5, True),
    (Occupancy.OCCUPIED, 1.5, False),
    (Occupancy.UNKNOWN, 1.5, False),
    (Occupancy.OCCUPIED, 0.82, False),  # The centreline stays outside the cell.
    (Occupancy.OCCUPIED, 0.78, True),
])
def test_forward_sweep_matches_independent_segment_geometry(block, y, expected):
    from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator

    world, config, space = scene(block)
    a, b = (0.5, y), (3, y)
    assert check_segment(space, a, b, config.footprint_radius_m).valid == expected
    check = HeadingGroundValidator(config)
    assert check.check_forward(world, HeadingGroundState(*a, 0, 0),
                               HeadingGroundState(*b, 0, 2 * math.pi)) == expected


@pytest.mark.parametrize("target,yaw", [((0.5, 2), 0), ((2, 3), 0), ((2, 2), 0),
                                         ((3, 2), 0.1), ((3, 2.00001), 0)])
def test_forward_requires_positive_translation_aligned_with_unchanged_yaw(target, yaw):
    from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator

    world, config, _ = scene()
    check = HeadingGroundValidator(config)
    assert not check.check_forward(world, HeadingGroundState(2, 2, 0, 0),
                                   HeadingGroundState(*target, 0, yaw))


def test_forward_wrap_and_terrain_height_consistency():
    from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator

    world, config, _ = scene()
    check = HeadingGroundValidator(config)
    a = HeadingGroundState(3, 3, 0, math.pi)
    b = HeadingGroundState(2, 3, 0, -math.pi)
    assert a.yaw_rad == b.yaw_rad == -math.pi
    assert check.check_forward(world, a, b)
    for bad in (HeadingGroundState(3, 3, 0.2, math.pi), HeadingGroundState(2, 3, 0.2, math.pi)):
        assert not (check.check_forward(world, bad, b) if bad.x_m == 3
                    else check.check_forward(world, a, bad))


def test_forward_catches_short_lateral_height_violation_between_valid_poses():
    from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator

    heights = np.zeros((4, 4))
    heights[1, 1] = 0.2
    a, b = (0.4, 1.59), (1.59, 0.4)
    yaw = -math.pi / 4
    patch = AnalyticSpace(Box((0, 0), (4, 4)), (Region("rise", Box((1, 1), (2, 2))),))
    # The diagonal centreline passes the patch corner at 0.01 / sqrt(2) m.
    assert not check_segment(patch, a, b, 0.01).valid
    assert check_segment(patch, a, b, 0.005).valid
    for radius, expected in ((0.01, False), (0.005, True)):
        world, config, _ = scene(elevation=heights, radius=radius)
        check = HeadingGroundValidator(config)
        source, target = HeadingGroundState(*a, 0, yaw), HeadingGroundState(*b, 0, yaw)
        assert check.check_state(world, source) and check.check_state(world, target)
        assert check.check_forward(world, source, target) == expected


@pytest.mark.parametrize("block,xy,expected", [
    (None, (0.5, 0.5), True),
    (None, (0.1, 0.5), False),
    (Occupancy.OCCUPIED, (0.85, 1.5), False),
    (Occupancy.UNKNOWN, (0.85, 1.5), False),
    (Occupancy.OCCUPIED, (0.85, 0.85), True),
])
def test_rotation_sweeps_the_stationary_disk_at_every_heading(block, xy, expected):
    from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator

    world, config, space = scene(block)
    assert check_segment(space, xy, xy, config.footprint_radius_m).valid == expected
    a, b = HeadingGroundState(*xy, 0, math.radians(179)), HeadingGroundState(*xy, 0, math.radians(-179))
    check = HeadingGroundValidator(config)
    assert check.check_rotation(world, a, b) == expected
    assert check.check_rotation(world, b, a) == expected


def test_rotation_rejects_drift_noop_and_unstable_support():
    from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator

    world, config, _ = scene()
    check = HeadingGroundValidator(config)
    a = HeadingGroundState(0.85, 1.5, 0, 0)
    for b in (HeadingGroundState(0.85, 1.5, 0, 2 * math.pi),
              HeadingGroundState(0.86, 1.5, 0, 1),
              HeadingGroundState(0.85, 1.5, 0.01, 1)):
        assert not check.check_rotation(world, a, b)
    heights = np.zeros((4, 4))
    heights[1, 1] = 0.2  # Both heights are under the fixed disk and differ by more than 0.05 m.
    raised, _, _ = scene(elevation=heights)
    assert not check.check_rotation(raised, a, HeadingGroundState(0.85, 1.5, 0, 1))


def test_ground_state_rejects_nonfinite_values_and_fly_mode():
    from m4_planning_core.heading_validation import HeadingGroundState

    for args in ((math.inf, 1, 0, 0), (1, 1, 0, math.nan), (1, 1, 0, 0, NodeMode.FLY)):
        with pytest.raises(ValueError):
            HeadingGroundState(*args)
