"""Validate metric room configuration and known wall/door observations."""

from dataclasses import asdict, replace
from pathlib import Path

from m4_planning_core.adapter import SyntheticMapAdapter
from m4_planning_core.room import load_room_config, make_room_mapping_output
from m4_planning_core.world import Occupancy
import numpy as np
import pytest
import yaml


CONFIG_PATH = Path(__file__).resolve().parents[1] / 'config' / 'room.yaml'


def test_configured_room_dimensions_wall_and_door():
    config = load_room_config(CONFIG_PATH)
    world = SyntheticMapAdapter().to_world(make_room_mapping_output(config))
    assert world.elevation_m.shape == (50, 50)
    occupied = world.occupancy == Occupancy.OCCUPIED
    np.testing.assert_allclose(world.elevation_m[occupied], 2.0)
    np.testing.assert_allclose(world.elevation_m[~occupied], 0.0)
    np.testing.assert_allclose(world.elevation_m[20:30, 24:26], 0.0)
    assert np.count_nonzero(world.occupancy == Occupancy.OCCUPIED) == 80
    for x, y, expected in [(2.45, 1.05, Occupancy.OCCUPIED),
                           (2.55, 3.05, Occupancy.OCCUPIED),
                           (2.45, 2.05, Occupancy.FREE),
                           (2.55, 2.95, Occupancy.FREE),
                           (0.05, 0.05, Occupancy.FREE)]:
        row, col = world.geometry.xy_to_cell(x, y)
        assert world.occupancy[row, col] == expected
    np.testing.assert_array_equal(world.occupancy[20:30, 24:26], np.zeros((10, 2)))


def test_shifted_origin_and_floor_height():
    config = replace(load_room_config(CONFIG_PATH), origin_x_m=-2.0, origin_y_m=3.0,
                     wall_x_min_m=0.4, wall_x_max_m=0.6,
                     doorway_y_min_m=5.0, doorway_y_max_m=6.0,
                     floor_elevation_m=0.25)
    world = SyntheticMapAdapter().to_world(make_room_mapping_output(config))
    assert world.geometry.cell_to_xy(0, 0) == pytest.approx((-1.95, 3.05))
    np.testing.assert_allclose(world.elevation_m[world.occupancy == Occupancy.FREE], 0.25)
    np.testing.assert_allclose(world.elevation_m[world.occupancy == Occupancy.OCCUPIED], 2.25)
    assert world.occupancy[0, 24] == Occupancy.OCCUPIED
    assert world.occupancy[20, 24] == Occupancy.FREE


def test_second_aligned_resolution():
    config = replace(load_room_config(CONFIG_PATH), resolution_m=0.05)
    world = SyntheticMapAdapter().to_world(make_room_mapping_output(config))
    assert world.occupancy.shape == (100, 100)
    assert np.count_nonzero(world.occupancy == Occupancy.OCCUPIED) == 320
    np.testing.assert_allclose(world.elevation_m[world.occupancy == Occupancy.OCCUPIED], 2.0)
    np.testing.assert_allclose(world.elevation_m[40:60, 48:52], 0.0)


@pytest.mark.parametrize('changes', [
    {'resolution_m': 0}, {'resolution_m': -0.1}, {'width_m': np.nan},
    {'height_m': True}, {'floor_elevation_m': 'flat'}, {'height_m': np.inf},
    {'width_m': 5.05}, {'wall_x_min_m': 2.45}, {'wall_x_max_m': 2.3},
    {'wall_x_min_m': -1}, {'wall_x_max_m': 6}, {'doorway_y_min_m': 3.1},
    {'doorway_y_max_m': 6}, {'doorway_y_min_m': 0},
    {'wall_height_m': 0}, {'wall_height_m': -1}, {'wall_height_m': np.inf},
])
def test_invalid_configuration_is_rejected(changes):
    with pytest.raises(ValueError):
        replace(load_room_config(CONFIG_PATH), **changes)


@pytest.mark.parametrize('content', ['', '- 1\n- 2', 'width_m: [', 'width_m: 5'])
def test_bad_yaml_or_missing_keys(tmp_path, content):
    path = tmp_path / 'bad.yaml'
    path.write_text(content)
    with pytest.raises(ValueError):
        load_room_config(path)


def test_unknown_configuration_key_is_rejected(tmp_path):
    values = asdict(load_room_config(CONFIG_PATH))
    values['robot_radius_m'] = 0.3
    path = tmp_path / 'unknown.yaml'
    path.write_text(yaml.safe_dump(values))
    with pytest.raises(ValueError, match='keys'):
        load_room_config(path)
