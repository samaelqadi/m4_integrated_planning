"""Directed transition regression tests against independent fixture geometry."""

from dataclasses import replace
import math

import numpy as np
import pytest

from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region
from m4_planning_core.fly_validation import check_fly_motion, check_fly_position
from m4_planning_core.test_rooms import AirRoom
from m4_planning_core.transition_fixtures import (
    TEST_LIMITS, analytic_transition_reason, make_transition_cases,
)
from m4_planning_core.transition_validation import check_land, check_takeoff
from m4_planning_core.world import WorldModel


CASES = {case.name: case for case in make_transition_cases()}


@pytest.mark.parametrize("name", CASES)
@pytest.mark.parametrize("voxel_resolution_m", [0.05, 0.5])
def test_similar_inputs_agree_with_independent_transition_model(name, voxel_resolution_m):
    case = CASES[name]
    world = case.to_world(voxel_resolution_m)
    oracle = analytic_transition_reason(case)
    assert oracle == case.expected_reason
    options = dict(walk_config=case.ground.settings, limits=case.limits,
                   airborne_waypoints=case.airborne_waypoints)
    if case.direction == "TAKEOFF":
        actual = check_takeoff(world, case.walk_xyz, case.fly_xyz, **options)
    else:
        actual = check_land(world, case.fly_xyz, case.walk_xyz, **options)

    expected_valid = oracle is None
    assert not actual.valid or expected_valid
    coarse_false_rejects = {"clear_takeoff", "clear_landing", "smaller_test_envelope"}
    if voxel_resolution_m == 0.5 and name in coarse_false_rejects:
        assert not actual.valid
        assert actual.blocking_voxel_zyx is not None
    else:
        assert actual.valid == expected_valid
        if voxel_resolution_m == 0.05 and not expected_valid:
            assert actual.phase == oracle.split(":")[0]


def test_takeoff_valid_does_not_authorize_landing_with_larger_pad_requirement():
    case = CASES["clear_takeoff"]
    world = case.to_world(0.05)
    takeoff = check_takeoff(world, case.walk_xyz, case.fly_xyz,
                            walk_config=case.ground.settings, limits=case.limits)
    land = check_land(world, case.fly_xyz, case.walk_xyz, walk_config=case.ground.settings,
                      limits=replace(case.limits, support_radius_m=0.30))
    assert takeoff.valid
    assert (land.phase, land.reason) == ("ground_support", "unsupported_area")


def test_contact_phase_uses_ground_support_instead_of_a_sphere_at_floor_height():
    case = CASES["clear_takeoff"]
    world = case.to_world(0.05)
    assert check_fly_position(world, case.walk_xyz, case.limits.clearance_m).reason == "outside_bounds"
    assert check_takeoff(world, case.walk_xyz, case.fly_xyz,
                         walk_config=case.ground.settings, limits=case.limits).valid
    assert check_land(world, case.fly_xyz, case.walk_xyz,
                      walk_config=case.ground.settings, limits=case.limits).valid


@pytest.mark.parametrize("floor,expected", [(0.50, None), (0.45, "occupied")])
def test_contact_ignores_only_occupied_voxels_entirely_at_or_below_the_support_plane(floor, expected):
    case = CASES["nonvertical_airborne_leg"]
    bounds = case.air.space.bounds
    slab = Region("floor", Box(bounds.lower, (4, 4, floor)))
    air = AirRoom("raised_floor", AnalyticSpace(bounds, (slab,)), 0.15, ())
    ground = replace(case.ground, surface=replace(case.ground.surface, base_z_m=floor))
    case = replace(case, air=air, ground=ground, walk_xyz=(1.0, 1.0, floor),
                   fly_xyz=(1.0, 1.0, 1.4), airborne_waypoints=())
    world = case.to_world(0.25)
    check = check_takeoff(world, case.walk_xyz, case.fly_xyz,
                          walk_config=case.ground.settings, limits=case.limits)
    assert check.reason == expected
    if expected is not None:
        assert check.phase == "contact_column"


def test_low_blocker_is_caught_by_contact_model_even_when_the_airborne_leg_is_clear():
    case = CASES["contact_envelope_blocked"]
    world = case.to_world(0.05)
    join = (1.0, 1.0, case.limits.clearance_m + case.limits.lift_gap_m)
    assert check_fly_motion(world, join, case.fly_xyz, case.limits.clearance_m).valid
    takeoff = check_takeoff(world, case.walk_xyz, case.fly_xyz,
                            walk_config=case.ground.settings, limits=case.limits)
    landing = check_land(world, case.fly_xyz, case.walk_xyz,
                         walk_config=case.ground.settings, limits=case.limits)
    assert (takeoff.phase, takeoff.reason) == ("contact_column", "occupied")
    assert (landing.phase, landing.reason) == ("contact_column", "occupied")


def test_waypoints_are_checked_in_time_order_for_both_directions():
    case = CASES["clear_takeoff"]
    world = case.to_world(0.05)
    # A clear first waypoint followed by a path through the raised shelf.
    first = (1.0, 1.0, 0.85)
    blocked = (2.75, 2.25, 1.0)
    options = dict(walk_config=case.ground.settings, limits=case.limits)
    takeoff = check_takeoff(world, case.walk_xyz, case.fly_xyz,
                            airborne_waypoints=(first, blocked), **options)
    landing = check_land(world, case.fly_xyz, case.walk_xyz,
                          airborne_waypoints=(blocked, first), **options)
    assert (takeoff.phase, takeoff.reason, takeoff.segment_index) == ("airborne_motion", "occupied", 1)
    assert (landing.phase, landing.reason, landing.segment_index) == ("airborne_motion", "occupied", 0)


def test_transition_requires_3d_evidence_even_with_valid_walk_support():
    case = CASES["clear_takeoff"]
    ground = case.ground.to_world()
    world = WorldModel(ground.geometry, ground.elevation_m, ground.occupancy)
    options = dict(walk_config=case.ground.settings, limits=case.limits)
    assert check_takeoff(world, case.walk_xyz, case.fly_xyz, **options).reason == "airspace_unavailable"
    assert check_land(world, case.fly_xyz, case.walk_xyz, **options).reason == "airspace_unavailable"


@pytest.mark.parametrize("changes", [
    {"support_radius_m": 0.1},
    {"contact_radius_m": 0.1},
    {"contact_body_height_m": 0.2},
    {"lift_gap_m": 0},
    {"min_staging_height_m": 0.1},
    {"max_slope_rad": math.pi},
    {"max_step_height_m": math.nan},
])
def test_invalid_synthetic_parameters_are_rejected(changes):
    with pytest.raises(ValueError):
        replace(TEST_LIMITS, **changes)


def test_contact_envelope_must_cover_the_walk_footprint():
    case = CASES["clear_takeoff"]
    world = case.to_world(0.05)
    walk = replace(case.ground.settings, footprint_radius_m=0.19)
    for validator, start, end in ((check_takeoff, case.walk_xyz, case.fly_xyz),
                                  (check_land, case.fly_xyz, case.walk_xyz)):
        with pytest.raises(ValueError, match="cover the WALK footprint"):
            validator(world, start, end, walk_config=walk, limits=case.limits)


def test_slope_limit_catches_combined_rise_in_both_axes():
    case = CASES["nonvertical_airborne_leg"]
    world = case.to_world(0.05)
    grid = world.geometry
    x = (np.arange(grid.cols) + 0.5) * grid.resolution_m
    y = (np.arange(grid.rows) + 0.5) * grid.resolution_m
    elevation = 0.08 * (y[:, None] + x)
    world = WorldModel(grid, elevation, world.occupancy, frame_id=world.frame_id,
                       airspace=world.airspace)
    row, col = 20, 20
    point = (*grid.cell_to_xy(row, col), elevation[row, col])
    check = check_land(world, case.fly_xyz, point, walk_config=case.ground.settings,
                       limits=case.limits)
    assert (check.phase, check.reason) == ("ground_support", "slope_limit")


def test_invalid_waypoint_is_rejected():
    case = CASES["clear_takeoff"]
    with pytest.raises(ValueError, match="finite XYZ"):
        check_takeoff(case.to_world(0.05), case.walk_xyz, case.fly_xyz,
                      walk_config=case.ground.settings, limits=case.limits,
                      airborne_waypoints=((1.0, math.nan, 1.0),))
