"""A robot that cannot turn must still find a landing on a narrow visible far side of a floor gap."""
from dataclasses import replace

import numpy as np
import pytest

from examples.build_graph import SETTINGS, room, robot_config
from m4_planning_core.airspace import VoxelOccupancy
from m4_planning_core.graph import NodeMode
from m4_planning_core.tuned_profiles import tuned_generator
from m4_planning_core.world import Occupancy

LAUNCH = (.725, 1.475, 0., 0., NodeMode.WALK)


def gap_world():
    world = room(length_m=6., width_m=3., height_m=2.5)
    floor = np.array(world.occupancy, copy=True)
    air = np.array(world.airspace.occupancy, copy=True)
    floor[:] = Occupancy.FREE
    air[:] = VoxelOccupancy.FREE
    floor[[0, -1], :] = floor[:, [0, -1]] = Occupancy.OCCUPIED
    air[:, [0, -1], :] = air[:, :, [0, -1]] = VoxelOccupancy.OCCUPIED
    floor[1:-1, 44:68] = Occupancy.OCCUPIED            # gap from x=2.2 to 3.4
    floor[:, 88:] = Occupancy.UNKNOWN                  # far side seen only to x=4.4
    air[:, :, 44:] = VoxelOccupancy.UNKNOWN
    return replace(world, occupancy=floor, airspace=replace(world.airspace, occupancy=air))


@pytest.mark.parametrize("profile", ["I", "A", "F"])
def test_fixed_heading_landing_can_drive_on(profile):
    generator = tuned_generator("gap", robot_config(), SETTINGS, profile=profile, rotation_enabled=False)
    revision = generator.update_heading(gap_world(), map_revision=1, anchor=LAUNCH).revision
    landings = {target for _, target, motion in revision.edges.values()
                if motion.movement.value == "LAND" and motion.target[0] > 3.4 and motion.target[3] == LAUNCH[3]}
    assert any(source in landings and motion.movement.value == "FORWARD"
               for source, _, motion in revision.edges.values())
