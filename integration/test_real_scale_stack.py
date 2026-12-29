"""Exercise the real-size graph provider through V5 and the native planner."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from examples.build_graph import room, robot_config
from integration.stack import Stack
from m4_planning_core.airspace import VoxelOccupancy
from m4_planning_core.graph import NodeMode
from m4_planning_core.heading_lattice import HeadingMotion
from m4_planning_core.world import Occupancy


SETTINGS = Path(__file__).resolve().parents[1] / "config/profiles/real_scale.yaml"
LAUNCH = (.725, .875, 0., 0., NodeMode.WALK)


@pytest.mark.parametrize(("profile", "expected", "rotation"), [
    (None, "I", False), ("A", "A", True), ("F", "F", False),
])
def test_progressive_weighted_graph(profile, expected, rotation):
    full = room(length_m=3., width_m=2., height_m=1.5)
    floor = np.array(full.occupancy, copy=True)
    air = np.array(full.airspace.occupancy, copy=True)
    floor[:, 26:] = Occupancy.UNKNOWN
    air[:, :, 13:] = VoxelOccupancy.UNKNOWN
    partial = replace(full, occupancy=floor, airspace=replace(full.airspace, occupancy=air))
    stack = Stack("test-real-scale", "map", robot_config(), None, profile=profile,
                  profile_file=SETTINGS, rotation_cost_per_rad=.5, rotation_enabled=rotation)
    assert stack.generator._profile.value == expected
    stack.observe(partial, 1, 1, confirmed_pose=LAUNCH)
    first = stack.revision
    start = next(i for i, pose in first.states.items() if pose == LAUNCH)
    assert stack.feedback(stack.id, first.number, 1, 1, start)

    priced, _ = stack.observe(full, 2, 2, confirmed_pose=LAUNCH)
    current = stack.revision
    assert priced and current.number > first.number
    assert current.states[start] == LAUNCH
    assert stack._weights.keys() == current.edges.keys()
    assert any(motion.movement.value == "FLY" for _, _, motion in current.edges.values())
    assert set(stack._allowed) == {
        i for i, (_, _, motion) in current.edges.items()
        if motion.movement.value in ("FORWARD", "ROTATE")
    }
    assert any(motion.movement == HeadingMotion.ROTATE for _, _, motion in current.edges.values()) == rotation
    connected_headings = {start}
    for _, (src, dst, motion) in current.edges.items():
        if src == start and motion.movement == HeadingMotion.ROTATE:
            connected_headings.add(dst)
    target = next(dst for src, dst, motion in current.edges.values()
                  if src in connected_headings and motion.movement == HeadingMotion.FORWARD)
    assert stack.update_targets(stack.id, current.number, 2, 1, 1, {target})
    decision = stack.next()
    assert decision["status"] == "MOVE"
    command = decision["command"]
    ref = command["movements"][0]
    source, _, proposed = current.edges[ref["edge_id"]]
    assert source == start
    assert stack.resolve(stack.id, command["execution_id"], **ref) == proposed


def test_rotation_disabled_anchor_cannot_crawl_under_observed_overhead_obstacle():
    observed = room(length_m=3., width_m=2., height_m=1.5)
    air = np.array(observed.airspace.occupancy, copy=True)
    # A low beam spans the corridor. The ground occupancy remains unchanged.
    air[2, :, 11:12] = VoxelOccupancy.OCCUPIED
    blocked = replace(observed, airspace=replace(observed.airspace, occupancy=air))
    stack = Stack("beam", "map", robot_config(), None, profile_file=SETTINGS,
                  rotation_cost_per_rad=.5)
    stack.observe(blocked, 1, 1, confirmed_pose=LAUNCH)
    start = next(i for i, pose in stack.revision.states.items() if pose == LAUNCH)
    assert all(motion.target[0] < 1.1 for source, _, motion in stack.revision.edges.values()
               if source == start and motion.movement == HeadingMotion.FORWARD)
