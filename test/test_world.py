import numpy as np
import pytest

from m4_planning_core import GridGeometry, Occupancy, WorldModel


def test_known_cell_centre():
    geometry = GridGeometry(3, 4, 0.1)
    assert geometry.cell_to_xy(1, 2) == pytest.approx((0.25, 0.15))


def test_nonzero_origin_and_all_centres_round_trip():
    geometry = GridGeometry(3, 4, 0.1, -2.0, 4.0)
    assert geometry.cell_to_xy(1, 2) == pytest.approx((-1.75, 4.15))
    for row in range(geometry.rows):
        for col in range(geometry.cols):
            assert geometry.xy_to_cell(*geometry.cell_to_xy(row, col)) == (row, col)


def test_half_open_bounds_and_containing_cell():
    geometry = GridGeometry(2, 2, 0.5)
    assert geometry.xy_to_cell(0.0, 0.0) == (0, 0)
    assert geometry.xy_to_cell(0.5, 0.5) == (1, 1)
    assert geometry.xy_to_cell(0.99, 0.2) == (0, 1)
    for x, y in [(-0.01, 0), (0, -0.01), (1, 0), (0, 1)]:
        with pytest.raises(IndexError):
            geometry.xy_to_cell(x, y)


@pytest.mark.parametrize("resolution", [0, -0.1, np.nan, np.inf])
def test_invalid_resolution(resolution):
    with pytest.raises(ValueError, match="resolution_m"):
        GridGeometry(2, 2, resolution)


@pytest.mark.parametrize("rows,cols", [(0, 2), (2, -1), (1.5, 2), (True, 2)])
def test_invalid_dimensions(rows, cols):
    with pytest.raises(ValueError):
        GridGeometry(rows, cols, 0.1)


def test_invalid_origin_position_and_indices():
    with pytest.raises(ValueError, match="origin"):
        GridGeometry(2, 2, 0.1, origin_x_m=np.nan)
    geometry = GridGeometry(2, 2, 0.1)
    with pytest.raises(ValueError):
        geometry.xy_to_cell(np.inf, 0)
    with pytest.raises(ValueError):
        geometry.cell_to_xy(0.5, 0)
    with pytest.raises(IndexError):
        geometry.cell_to_xy(2, 0)


def test_tiny_synthetic_world_preserves_observations():
    # Test-only 2 x 2 cells, each 0.5 m wide: a 1 x 1 m map.
    elevation = np.array([[0.0, 0.15], [0.0, np.nan]])
    occupancy = np.array([[Occupancy.FREE, Occupancy.OCCUPIED],
                          [Occupancy.FREE, Occupancy.UNKNOWN]])
    world = WorldModel(GridGeometry(2, 2, 0.5), elevation, occupancy)
    row, col = world.geometry.xy_to_cell(0.75, 0.25)
    assert world.elevation_m[row, col] == pytest.approx(0.15)
    assert world.occupancy[row, col] == Occupancy.OCCUPIED
    assert np.isnan(world.elevation_m[1, 1])
    assert world.occupancy[1, 1] == Occupancy.UNKNOWN
    elevation[0, 0] = 99
    occupancy[0, 0] = Occupancy.OCCUPIED
    assert world.elevation_m[0, 0] == 0
    assert world.occupancy[0, 0] == Occupancy.FREE
    with pytest.raises(ValueError):
        world.elevation_m[0, 0] = 1


@pytest.mark.parametrize("elevation,occupancy", [
    (np.zeros((1, 2)), np.zeros((2, 2))),
    (np.zeros((2, 2)), np.zeros((2, 1))),
])
def test_layer_shape_mismatch(elevation, occupancy):
    with pytest.raises(ValueError, match="shape"):
        WorldModel(GridGeometry(2, 2, 0.5), elevation, occupancy)


@pytest.mark.parametrize("value", [2, 0.5, np.nan])
def test_invalid_occupancy_is_rejected_before_integer_conversion(value):
    with pytest.raises(ValueError, match="occupancy"):
        WorldModel(GridGeometry(1, 1, 0.5), [[0]], [[value]])


def test_infinite_elevation_is_rejected():
    with pytest.raises(ValueError, match="infinity"):
        WorldModel(GridGeometry(1, 1, 0.5), [[np.inf]], [[0]])
