"""WALK stationary footprints and half-open map boundary regressions."""

import math

import numpy as np
import pytest

from m4_planning_core.airspace import Airspace, VoxelGeometry
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region, check_point, segment_box_distance
from m4_planning_core.fly_validation import check_fly_position
from m4_planning_core.transition_fixtures import TEST_LIMITS
from m4_planning_core.transition_validation import check_land, check_takeoff
from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkBuildConfig
from m4_planning_core.world import GridGeometry, Occupancy, WorldModel


NEIGHBORS = (
    (1, 0), (1, 2), (0, 1), (2, 1), (0, 0), (0, 2), (2, 0), (2, 2),
)
MAPS = ((1.0, (0.0, 0.0)), (0.25, (4.0, 3.0)), (0.5, (-6.0, -3.0)))


@pytest.mark.parametrize("index", NEIGHBORS)
@pytest.mark.parametrize("unavailable", ["occupied", "unknown", "missing_elevation"])
@pytest.mark.parametrize("resolution,origin", MAPS)
def test_stationary_footprint_matches_analytic_contact_at_every_neighbor(
    index, unavailable, resolution, origin,
):
    row, col = index
    grid = GridGeometry(3, 3, resolution, *origin)
    elevation = np.zeros((3, 3))
    occupancy = np.zeros((3, 3), dtype=np.int8)
    if unavailable == "missing_elevation":
        elevation[index] = np.nan
    else:
        occupancy[index] = Occupancy[unavailable.upper()]
    world = WorldModel(grid, elevation, occupancy)
    boundary = Box(origin, tuple(value + 3 * resolution for value in origin))
    blocked = Region(unavailable, Box(
        (origin[0] + col * resolution, origin[1] + row * resolution),
        (origin[0] + (col + 1) * resolution, origin[1] + (row + 1) * resolution),
    ))
    space = (AnalyticSpace(boundary, (blocked,)) if unavailable == "occupied"
             else AnalyticSpace(boundary, unknown=(blocked,)))
    centre = grid.cell_to_xy(1, 1)
    tangent = segment_box_distance(centre, centre, blocked.box)
    for radius, expected in ((tangent - 4e-9, True), (tangent, False),
                             (tangent + 4e-9, False)):
        oracle = check_point(space, centre, radius)
        assert oracle.valid == expected
        builder = DeterministicWalkBuilder(WalkBuildConfig(radius, 0, 0, 1))
        actual = builder.check_state(world, *centre)
        assert actual.valid == oracle.valid
        if not expected:
            reason = ("footprint_elevation_unknown" if unavailable == "missing_elevation"
                      else "footprint_not_free")
            assert actual.reason == reason

    # This includes the original node-4 west-face counterexample on the unit grid.
    builder = DeterministicWalkBuilder(WalkBuildConfig(tangent, 0, 0, 1))
    graph = builder.build(world)
    assert 4 not in {node.id for node in graph.nodes}


def test_translating_map_and_near_clearance_positions_preserves_the_decisions():
    for origin in ((0.0, 0.0), (4.0, 3.0), (-6.0, -3.0)):
        x, y = origin
        world = WorldModel(GridGeometry(3, 3, 1.0, x, y), np.zeros((3, 3)),
                           [[0, 0, 0], [1, 0, 0], [0, 0, 0]])
        box = Box((x, y), (x + 3, y + 3))
        obstacle = Region("west cell", Box((x, y + 1), (x + 1, y + 2)))
        space = AnalyticSpace(box, (obstacle,))
        builder = DeterministicWalkBuilder(WalkBuildConfig(0.5, 0, 0, 1))
        for shift, expected in ((-4e-9, False), (0.0, False), (4e-9, True)):
            point = (x + 1.5 + shift, y + 1.5)
            assert check_point(space, point, 0.5).valid == expected
            assert builder.check_state(world, *point).valid == expected


@pytest.mark.parametrize("resolution,origin", ((1.0, (-1.0, 0.0)), (1.0, (0.0, -1.0)),
                                                (0.25, (4.0, 3.0)), (0.5, (-4.0, -3.0)),
                                                (0.25, (0.0, 0.0))))
@pytest.mark.parametrize("axis", [0, 1])
def test_lookup_and_zero_radius_walk_near_outer_faces(resolution, origin, axis):
    grid = GridGeometry(2, 2, resolution, *origin)
    world = WorldModel(grid, [[10.0, 20.0], [30.0, 40.0]], np.zeros((2, 2)))
    builder = DeterministicWalkBuilder(WalkBuildConfig(0, 50, 50, 1))
    upper = tuple(value + 2 * resolution for value in origin)
    space = AnalyticSpace(Box(origin, upper))
    lo, hi = origin[axis], upper[axis]
    for coordinate, index in ((math.nextafter(lo, -math.inf), None), (lo, 0),
                              (math.nextafter(lo, math.inf), 0),
                              (math.nextafter(hi, -math.inf), 1), (hi, None),
                              (math.nextafter(hi, math.inf), None)):
        point = [value + resolution / 2 for value in origin]
        point[axis] = coordinate
        assert check_point(space, tuple(point)).valid == (index is not None)
        if index is None:
            with pytest.raises(IndexError, match="outside the grid"):
                grid.xy_to_cell(*point)
            assert not builder.check_state(world, *point).valid
        else:
            rc = (0, index) if axis == 0 else (index, 0)
            assert grid.xy_to_cell(*point) == rc
            state = builder.check_state(world, *point)
            assert state.valid and state.ground_z_m == world.elevation_m[rc]


@pytest.mark.parametrize("axis", [0, 1])
def test_lookup_uses_geometric_internal_face_even_when_subtraction_rounds_up(axis):
    grid = GridGeometry(2, 2, 1.0, -1.0, -1.0)
    for coordinate, index in ((math.nextafter(0.0, -math.inf), 0), (0.0, 1),
                              (math.nextafter(0.0, math.inf), 1)):
        point = [-0.5, -0.5]
        point[axis] = coordinate
        assert grid.xy_to_cell(*point) == ((0, index) if axis == 0 else (index, 0))


@pytest.mark.parametrize("axis", [0, 1])
def test_nonzero_footprint_can_touch_the_outer_face_but_cannot_extend_beyond_it(axis):
    origin = (-2.0, 3.0)
    grid = GridGeometry(4, 4, 0.25, *origin)
    world = WorldModel(grid, np.zeros((4, 4)), np.zeros((4, 4)))
    radius = 0.125
    builder = DeterministicWalkBuilder(WalkBuildConfig(radius, 0, 0, 1))
    lo, hi = origin[axis], origin[axis] + 1.0
    for coordinate, expected in ((lo + radius, True), (hi - radius, True),
                                  (math.nextafter(lo + radius, -math.inf), False),
                                  (math.nextafter(hi - radius, math.inf), False)):
        point = [value + 0.5 for value in origin]
        point[axis] = coordinate
        assert builder.check_state(world, *point).valid == expected


def test_walk_fly_and_transitions_share_translated_metric_coordinates():
    grid = GridGeometry(4, 4, 0.25, -2.0, 3.0)
    voxels = VoxelGeometry((12, 8, 8), 0.125, (-2.0, 3.0, 0.0), "translated")
    airspace = Airspace(voxels, np.full(voxels.shape_zyx, Occupancy.FREE, dtype=np.int8))
    world = WorldModel(grid, np.zeros((4, 4)), np.zeros((4, 4)),
                       frame_id="translated", airspace=airspace)
    walk, fly = (-1.5, 3.5, 0.0), (-1.5, 3.5, 0.8)
    config = WalkBuildConfig(0.1, 0.0, 0.0, 1)
    assert grid.xy_to_cell(*walk[:2]) == (2, 2)
    assert voxels.xyz_to_voxel(fly) == (6, 4, 4)
    state = DeterministicWalkBuilder(config).check_state(world, *walk[:2])
    assert state.valid and state.ground_z_m == walk[2]
    assert check_fly_position(world, fly, TEST_LIMITS.clearance_m).valid
    assert check_fly_position(world, walk, TEST_LIMITS.clearance_m).reason == "outside_bounds"
    assert check_takeoff(world, walk, fly, walk_config=config, limits=TEST_LIMITS).valid
    assert check_land(world, fly, walk, walk_config=config, limits=TEST_LIMITS).valid
