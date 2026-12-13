"""Check that capability flags follow observed map evidence."""

import pytest

from m4_planning_core.capabilities import WorldCapabilities, capabilities_for
from m4_planning_core.world import GridGeometry, WorldModel


@pytest.mark.parametrize("occupancy,elevation,expected", [
    ([[-1, -1]], [[float("nan"), float("nan")]], WorldCapabilities()),
    ([[1, -1]], [[float("nan"), float("nan")]],
     WorldCapabilities(ground_occupancy=True)),
    ([[-1, -1]], [[0.0, 0.1]], WorldCapabilities(terrain_elevation=True)),
    ([[0, -1]], [[0.0, float("nan")]],
     WorldCapabilities(ground_occupancy=True, terrain_elevation=True)),
])
def test_capabilities_for_2d_and_25d_worlds(occupancy, elevation, expected):
    world = WorldModel(GridGeometry(1, 2, 0.1), elevation, occupancy)
    assert capabilities_for(world) == expected
    assert world.occupancy.tolist() == occupancy
