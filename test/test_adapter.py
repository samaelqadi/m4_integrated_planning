"""Check the input boundary with known units, categories, and bad inputs."""

from dataclasses import replace

from m4_planning_core.adapter import SyntheticMapAdapter
from m4_planning_core.synthetic import make_tiny_mapping_output
from m4_planning_core.world import Occupancy
import numpy as np
import pytest


def test_known_synthetic_observations_and_geometry():
    source = make_tiny_mapping_output()
    world = SyntheticMapAdapter().to_world(source)
    assert (world.geometry.rows, world.geometry.cols) == (2, 3)
    assert world.geometry.resolution_m == 0.5
    assert world.elevation_m[0, 1] == pytest.approx(0.15)
    assert np.isnan(world.elevation_m[1, 2])
    np.testing.assert_array_equal(world.occupancy, [[0, 1, 0], [0, 0, -1]])
    assert world.geometry.cell_to_xy(0, 1) == (0.75, 0.25)


def test_nonzero_origin_and_observation_independence():
    source = replace(make_tiny_mapping_output(), origin_x_m=-2.0, origin_y_m=3.0)
    source.height_cm[0, 0] = np.nan
    world = SyntheticMapAdapter().to_world(source)
    assert world.geometry.cell_to_xy(0, 0) == (-1.75, 3.25)
    assert np.isnan(world.elevation_m[0, 0])
    assert world.occupancy[0, 0] == Occupancy.FREE


def test_adapter_does_not_mutate_or_share_source_arrays():
    source = make_tiny_mapping_output()
    world = SyntheticMapAdapter().to_world(source)
    assert source.height_cm[0, 1] == 15.0
    assert source.occupancy_codes[0, 1] == 100
    source.height_cm[0, 1] = 900
    source.occupancy_codes[0, 1] = 0
    assert world.elevation_m[0, 1] == pytest.approx(0.15)
    assert world.occupancy[0, 1] == Occupancy.OCCUPIED


@pytest.mark.parametrize('code', [50, 0.5, np.nan, 255])
def test_invalid_codes_are_not_silently_classified(code):
    source = make_tiny_mapping_output()
    codes = source.occupancy_codes.astype(float)
    codes[0, 0] = code
    with pytest.raises(ValueError, match='codes'):
        SyntheticMapAdapter().to_world(replace(source, occupancy_codes=codes))


@pytest.mark.parametrize('height,codes', [
    (np.zeros(3), np.zeros(3)),
    (np.zeros((2, 3)), np.zeros((2, 2))),
    (np.zeros((0, 3)), np.zeros((0, 3))),
])
def test_invalid_shapes(height, codes):
    source = replace(make_tiny_mapping_output(), height_cm=height, occupancy_codes=codes)
    with pytest.raises(ValueError):
        SyntheticMapAdapter().to_world(source)


def test_invalid_height_and_resolution():
    source = make_tiny_mapping_output()
    source.height_cm[0, 0] = np.inf
    with pytest.raises(ValueError, match='infinity'):
        SyntheticMapAdapter().to_world(source)
    with pytest.raises(ValueError, match='resolution'):
        SyntheticMapAdapter().to_world(replace(make_tiny_mapping_output(), resolution_m=0))
