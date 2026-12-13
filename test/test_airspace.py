"""Check voxel metadata, immutable occupancy and integration with WorldModel."""

import math

import numpy as np
import pytest

from m4_planning_core.airspace import Airspace, VoxelGeometry, VoxelOccupancy
from m4_planning_core.capabilities import WorldCapabilities, capabilities_for
from m4_planning_core.world import GridGeometry, WorldModel


def test_grid_indices_are_zyx_with_half_open_metric_faces():
    geometry = VoxelGeometry((3, 4, 6), 0.25, (-1.0, 2.0, -0.5), "map")
    assert geometry.upper_xyz_m == (0.5, 3.0, 0.25)
    assert geometry.xyz_to_voxel(geometry.origin_xyz_m) == (0, 0, 0)
    assert geometry.voxel_bounds((1, 2, 3)) == ((-0.25, 2.5, -0.25), (0.0, 2.75, 0.0))
    assert geometry.voxel_center((1, 2, 3)) == (-0.125, 2.625, -0.125)
    assert geometry.xyz_to_voxel(geometry.voxel_center((1, 2, 3))) == (1, 2, 3)
    assert geometry.xyz_to_voxel((0, 2.75, 0)) == (2, 3, 4)
    assert geometry.xyz_to_voxel((math.nextafter(0.5, -math.inf), 2.75, 0)) == (2, 3, 5)
    with pytest.raises(IndexError):
        geometry.xyz_to_voxel((0.5, 2.5, 0.0))
    with pytest.raises(IndexError):
        geometry.voxel_bounds((-1, 0, 0))
    with pytest.raises(ValueError):
        geometry.xyz_to_voxel((0.0, math.inf, 0.0))


@pytest.mark.parametrize("shape,resolution,origin,frame", [
    ((0, 1, 1), 0.1, (0, 0, 0), "map"),
    ((True, 1, 1), 0.1, (0, 0, 0), "map"),
    ((1, 1), 0.1, (0, 0, 0), "map"),
    ((1, 1, 1), 0.0, (0, 0, 0), "map"),
    ((1, 1, 1), math.inf, (0, 0, 0), "map"),
    ((1, 1, 1), 0.1, (0, 0, math.nan), "map"),
    ((1, 1, 1), 0.1, (0, 0, 0), " "),
    ((1, 1, 1), 0.1, (1e16, 0, 0), "map"),
    ((1, 1, 1), 1.1e308, (0, 0, 0), "map"),
])
def test_invalid_voxel_metadata_is_rejected(shape, resolution, origin, frame):
    with pytest.raises(ValueError):
        VoxelGeometry(shape, resolution, origin, frame)


@pytest.mark.parametrize("values", [[0, 1, -1], [[[0, 1, 255]]], [[[0, 1, -257]]],
                                    [[[0.0, 1.0, -1.0]]], [[[True, False, True]]]])
def test_voxel_shape_and_codes_are_checked_before_int8_conversion(values):
    geometry = VoxelGeometry((1, 1, 3), 1.0, (0, 0, 0), "map")
    with pytest.raises(ValueError):
        Airspace(geometry, values)


def test_occupancy_is_a_read_only_int8_snapshot():
    geometry = VoxelGeometry((1, 1, 3), 1.0, (0, 0, 0), "map")
    source = np.array([[[-1, 0, 1]]], dtype=np.int16)
    airspace = Airspace(geometry, source)
    source[0, 0, 1] = 1
    assert airspace.occupancy.dtype == np.int8
    assert airspace.occupancy.tolist() == [[[-1, 0, 1]]]
    assert airspace.has_known_free
    with pytest.raises(ValueError):
        airspace.occupancy[0, 0, 0] = VoxelOccupancy.FREE
    with pytest.raises(ValueError):
        airspace.occupancy.setflags(write=True)


@pytest.mark.parametrize("code,fly", [(VoxelOccupancy.UNKNOWN, False),
                                      (VoxelOccupancy.OCCUPIED, False),
                                      (VoxelOccupancy.FREE, True)])
def test_fly_capability_requires_known_free_evidence_in_the_same_metric_frame(code, fly):
    ground = GridGeometry(2, 2, 0.5, -1.0, 2.0)
    air_grid = VoxelGeometry((3, 4, 4), 0.25, (-1.0, 2.0, 0.0), "map")
    airspace = Airspace(air_grid, np.full(air_grid.shape_zyx, code))
    elevation = np.zeros((2, 2))
    occupancy = np.zeros((2, 2), dtype=np.int8)
    legacy = WorldModel(ground, elevation, occupancy)
    world = WorldModel(ground, elevation, occupancy, frame_id="map", airspace=airspace)
    assert capabilities_for(legacy) == WorldCapabilities(True, True, False)
    assert capabilities_for(world) == WorldCapabilities(True, True, fly)
    np.testing.assert_array_equal(world.elevation_m, legacy.elevation_m)
    np.testing.assert_array_equal(world.occupancy, legacy.occupancy)
    assert world.geometry is ground
    assert world.airspace is airspace
    for frame in (None, "different_map"):
        with pytest.raises(ValueError, match="same metric frame"):
            WorldModel(ground, elevation, occupancy, frame_id=frame, airspace=airspace)
