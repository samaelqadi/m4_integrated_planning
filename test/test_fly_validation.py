"""Geometric and independent-oracle regressions for FLY validation."""

import math

import numpy as np
import pytest

from m4_planning_core.airspace import Airspace, VoxelGeometry, VoxelOccupancy
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region, check_point, check_segment
from m4_planning_core.fly_validation import check_fly_motion, check_fly_position
from m4_planning_core.test_rooms import AirRoom, check_probe, make_air_rooms
from m4_planning_core.world import GridGeometry, WorldModel


def voxel_world(blocked, fill=VoxelOccupancy.FREE):
    geometry = VoxelGeometry((5, 5, 5), 1.0, (0, 0, 0), "fixture")
    occupancy = np.full(geometry.shape_zyx, fill, dtype=np.int8)
    for voxel, code in blocked:
        occupancy[voxel] = code
    return WorldModel(GridGeometry(1, 1, 1.0), [[0.0]], [[0]],
                      frame_id=geometry.frame_id, airspace=Airspace(geometry, occupancy))


@pytest.mark.parametrize("point,clearance", [
    ((1.8, 2.5, 2.5), 0.2),
    ((1.8, 1.8, 2.5), math.hypot(0.2, 0.2)),
    ((1.8, 1.8, 1.8), math.hypot(0.2, 0.2, 0.2)),
])
def test_stationary_sphere_respects_euclidean_face_edge_and_corner_distance(point, clearance):
    world = voxel_world([((2, 2, 2), VoxelOccupancy.OCCUPIED)])
    assert check_fly_position(world, point, clearance - 2e-9).valid
    blocked = check_fly_position(world, point, clearance)
    assert (blocked.reason, blocked.blocking_voxel_zyx) == ("occupied", (2, 2, 2))


@pytest.mark.parametrize("end_z,distance", [(2.9, math.hypot(0.2, 0.2)),
                                           (1.8, math.hypot(0.2, 0.2, 0.2))])
def test_sweep_checks_edge_and_corner_grazing_between_clear_endpoints(end_z, distance):
    world = voxel_world([((2, 2, 2), VoxelOccupancy.OCCUPIED)])
    start_z = 2.1 if end_z == 2.9 else 1.8
    start, end = (1.3, 2.3, start_z), (2.3, 1.3, end_z)
    assert check_fly_position(world, start, distance).valid
    assert check_fly_position(world, end, distance).valid
    assert check_fly_motion(world, start, end, distance - 2e-9).valid
    assert check_fly_motion(world, start, end, distance).reason == "occupied"
    assert check_fly_motion(world, end, start, distance).reason == "occupied"


@pytest.mark.parametrize("code,reason", [(VoxelOccupancy.OCCUPIED, "occupied"),
                                         (VoxelOccupancy.UNKNOWN, "unknown")])
def test_free_endpoints_do_not_authorize_crossing_an_unavailable_voxel(code, reason):
    world = voxel_world([((2, 2, 2), code)])
    start, end = (0.5, 2.5, 2.5), (4.5, 2.5, 2.5)
    assert check_fly_position(world, start, 0.15).valid
    assert check_fly_position(world, end, 0.15).valid
    for a, b in ((start, end), (end, start)):
        result = check_fly_motion(world, a, b, 0.15)
        assert (result.reason, result.blocking_voxel_zyx) == (reason, (2, 2, 2))

    # A zero-radius diagonal touching just one corner is also a collision.
    assert check_fly_motion(world, (1, 3, 2), (3, 1, 2), 0).reason == reason


def test_outer_map_contact_and_unavailable_layers_are_rejected():
    world = voxel_world([])
    assert check_fly_motion(world, (1, 1, 0.15), (2, 2, 1), 0.15).reason == "outside_bounds"
    assert check_fly_motion(world, (1, 1, 0.16), (2, 2, 4.84), 0.15).valid
    assert check_fly_motion(world, (1, 1, 0.16), (2, 2, 4.85), 0.15).reason == "outside_bounds"
    assert check_fly_position(world, (0, 0, 0), 0).reason == "outside_bounds"
    assert check_fly_position(world, (-0.1, 1, 1), 0).reason == "outside_bounds"
    for no_air in (WorldModel(GridGeometry(1, 1, 1), [[4.0]], [[0]]),
                   voxel_world([], VoxelOccupancy.UNKNOWN), voxel_world([], VoxelOccupancy.OCCUPIED)):
        assert check_fly_position(no_air, (1, 1, 1), 0.15).reason == "airspace_unavailable"


@pytest.mark.parametrize("point,radius", [((1, 1), 0.15), ((1, 1, math.nan), 0.15),
                                          ((1, 1, 1), -1), ((1, 1, 1), math.inf)])
def test_invalid_fly_inputs_are_rejected(point, radius):
    with pytest.raises(ValueError):
        check_fly_position(voxel_world([]), point, radius)


@pytest.mark.parametrize("room", make_air_rooms(), ids=lambda room: room.name)
@pytest.mark.parametrize("resolution", [0.05, 0.5])
def test_stage2_rooms_against_independent_analytic_oracle(room, resolution):
    world = room.to_world(resolution)
    for probe in room.probes:
        radius = room.clearance_m if probe.clearance_m is None else probe.clearance_m
        oracle = check_probe(room, probe)
        assert oracle.reason == probe.expected
        for start, end in ((probe.start, probe.end), (probe.end, probe.start)):
            actual = check_fly_motion(world, start, end, radius)
            assert not actual.valid or oracle.valid, probe.name
            if resolution == 0.05:
                assert actual.valid == oracle.valid, probe.name
            for point in (start, end):
                actual = check_fly_position(world, point, radius)
                expected = check_point(room.space, point, radius)
                assert not actual.valid or expected.valid, (probe.name, point)
                if resolution == 0.05:
                    assert actual.valid == expected.valid, (probe.name, point)


def test_synthetic_voxelization_preserves_thin_unknowns_and_occupancy_precedence():
    bounds = Box((0, 0, 0), (1, 1, 1))
    unknown = Region("thin unknown", Box((0.49, 0.1, 0.1), (0.4900000001, 0.6, 0.2)))
    obstacle = Region("solid", Box((0.4, 0.1, 0.1), (0.5, 0.2, 0.2)))
    room = AirRoom("thin", AnalyticSpace(bounds, (obstacle,), (unknown,)), 0.15, ())
    world = room.to_world(0.25)
    assert world.airspace.occupancy[0, 0, 1] == VoxelOccupancy.OCCUPIED
    assert world.airspace.occupancy[0, 1, 1] == VoxelOccupancy.UNKNOWN
    assert world.airspace.occupancy[0, 1, 2] == VoxelOccupancy.FREE
    with pytest.raises(ValueError, match="exactly cover"):
        room.to_world(0.3)


def test_voxel_geometry_matches_independent_checker_for_deterministic_sweeps():
    world = voxel_world([((2, 2, 2), VoxelOccupancy.OCCUPIED),
                         ((1, 3, 1), VoxelOccupancy.UNKNOWN)])
    oracle_space = AnalyticSpace(
        Box((0, 0, 0), (5, 5, 5)),
        (Region("occupied", Box((2, 2, 2), (3, 3, 3))),),
        (Region("unknown", Box((1, 3, 1), (2, 4, 2))),),
    )
    rng = np.random.default_rng(31)
    for endpoints in rng.uniform(0.35, 4.65, size=(160, 2, 3)):
        start, end = map(tuple, endpoints)
        for radius in (0.0, 0.15, 0.3):
            assert check_fly_motion(world, start, end, radius).valid == check_segment(
                oracle_space, start, end, radius,
            ).valid
