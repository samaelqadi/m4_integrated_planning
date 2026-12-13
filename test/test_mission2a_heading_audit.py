"""Forged record and represented-raster regressions for Mission 2A."""

from dataclasses import replace
import math

import numpy as np
import pytest

from m4_planning_core.heading_lattice import (
    HeadingAttachment, HeadingEdge, HeadingMotion, build_heading_lattice, connect_heading_poses, heading_attachments,
)
from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator
from m4_planning_core.heading_reference import audit_attachment, audit_heading_graph
from m4_planning_core.mission1_environments import environments, region
from m4_planning_core.mission1_oracle import motion_verdict
from m4_planning_core.graph import MovementType
from m4_planning_core.world import Occupancy
from scripts.benchmark_mission1 import run_trial


def open_fixture():
    env = next(e for e in environments() if e.name == "open_room_development")
    world = env.observed_world()
    return env, world, build_heading_lattice(world, env.config.walk, headings=4)


@pytest.mark.parametrize("kind", ["missing", "alias_yaw", "backwards", "sideways", "cap", "moving_turn", "noop"])
def test_forged_attachment_is_rejected(kind):
    env, world, lattice = open_fixture()
    node = next(i for i, s in lattice.states.items() if (s.x_m, s.y_m, s.yaw_rad) == (1.0625, 1.0625, 0))
    state = lattice.states[node]
    endpoint, target, motion, cap = {
        "missing": (state, -1, None, .8),
        "alias_yaw": (replace(state, yaw_rad=math.pi/2), node, None, .8),
        "backwards": (replace(state, x_m=1.5625), node, HeadingMotion.FORWARD, .8),
        "sideways": (replace(state, y_m=1.5625), node, HeadingMotion.FORWARD, .8),
        "cap": (replace(state, x_m=.5625), node, HeadingMotion.FORWARD, .4),
        "moving_turn": (replace(state, x_m=.5625, yaw_rad=math.pi), node, HeadingMotion.ROTATE, .8),
        "noop": (state, node, HeadingMotion.ROTATE, .8),
    }[kind]
    assert audit_attachment(env, world, lattice, endpoint, HeadingAttachment(target, motion),
                            outgoing=True, max_distance_m=cap)


def test_raster_rejects_hidden_arc_even_when_physical_truth_and_masks_are_clear():
    env, world, lattice = open_fixture()
    nodes = {s.x_m: i for i,s in lattice.states.items() if s.y_m == 1.0625 and s.yaw_rad == 0}
    a, b = lattice.states[nodes[.5625]], lattice.states[nodes[1.0625]]
    cells = world.occupancy.copy()
    cells[world.geometry.xy_to_cell(.8125, 1.0625)] = Occupancy.UNKNOWN
    world = replace(world, occupancy=cells)
    assert motion_verdict(env, MovementType.WALK, (.5625,1.0625,0), (1.0625,1.0625,0)) is None
    link = HeadingAttachment(nodes[1.0625], HeadingMotion.FORWARD)
    assert audit_attachment(env, world, lattice, a, link, outgoing=True, max_distance_m=.8) == (
        "raster", "unknown")
    graph = replace(lattice, outgoing=lattice.outgoing | {
        nodes[.5625]: (HeadingEdge(nodes[1.0625], HeadingMotion.FORWARD, .5, 0),)})
    assert any(item["reason"] == "unknown" for item in audit_heading_graph(env, world, graph))


@pytest.mark.parametrize("unknown_height,expected", [(np.nan, "missing_elevation"), (.2, "uneven_support")])
def test_stationary_rotation_checks_actual_raster_height(unknown_height, expected):
    env, world, lattice = open_fixture()
    node = next(i for i,s in lattice.states.items()
                if (s.x_m,s.y_m,s.yaw_rad)==(1.0625,1.0625,0))
    state = lattice.states[node]
    terrain = world.elevation_m.copy()
    terrain[world.geometry.xy_to_cell(1.1875, 1.0625)] = unknown_height
    world = replace(world, elevation_m=terrain)
    link = HeadingAttachment(node, HeadingMotion.ROTATE)
    assert audit_attachment(env, world, lattice, replace(state, yaw_rad=math.pi/2), link,
                            outgoing=True, max_distance_m=0) == ("raster", expected)


def test_benchmark_filters_forged_attachment_and_records_finding(monkeypatch):
    from scripts import benchmark_mission1
    env, _, lattice = open_fixture()
    node = next(iter(lattice.states))
    monkeypatch.setattr(benchmark_mission1, "heading_attachments", lambda *a, **kw:
                        (HeadingAttachment(node, None),))
    result = run_trial(env, "h4")
    assert not result["passed"] and not result["queries"][0]["reachable"]
    assert any(x["record"] == "attachment" and x["category"] == "structure" for x in result["findings"])


def test_independent_audit_rejects_non_bin_state_and_zero_turn():
    env, world, lattice = open_fixture()
    node_id = next(iter(lattice.states))
    state = lattice.states[node_id]
    graph = replace(lattice, states=lattice.states | {node_id: replace(state, yaw_rad=.12)},
                    outgoing=lattice.outgoing | {
                        node_id: (HeadingEdge(node_id, HeadingMotion.ROTATE, 0, 0),)})
    reasons = {x["reason"] for x in audit_heading_graph(env, world, graph)}
    assert {"off-lattice position or yaw", "invalid in-place turn"} <= reasons


@pytest.mark.parametrize("outgoing", [True, False])
def test_off_row_sequence_preserves_poses_and_exact_bearing(outgoing):
    env, world, lattice = open_fixture()
    pose = HeadingGroundState(.5625, 1.0, 0, 0)
    node = next(i for i, s in lattice.states.items() if s == HeadingGroundState(1.0625, 1.0625, 0, 0))
    cap = math.hypot(.5, .0625)
    links = heading_attachments(world, lattice, pose, outgoing=outgoing, max_distance_m=cap)
    link = next(link for link in links if link.node_id == node)
    source, target = (pose, lattice.states[node]) if outgoing else (lattice.states[node], pose)
    first, forward, last = link.steps
    assert (first.motion, forward.motion, last.motion) == (HeadingMotion.ROTATE,
                                                            HeadingMotion.FORWARD,
                                                            HeadingMotion.ROTATE)
    assert first.source == source and last.target == target
    assert first.target == forward.source and forward.target == last.source
    bearing = math.atan2(target.y_m - source.y_m, target.x_m - source.x_m)
    assert forward.source.yaw_rad == forward.target.yaw_rad == bearing
    assert audit_attachment(env, world, lattice, pose, link, outgoing=outgoing, max_distance_m=cap) is None
    assert node not in {link.node_id for link in heading_attachments(
        world, lattice, pose, outgoing=outgoing, max_distance_m=math.nextafter(cap, 0)
    )}


def test_direct_forward_preserves_existing_alignment_tolerance():
    _, world, lattice = open_fixture()
    source = HeadingGroundState(.5625, 1.0625, 0, .75e-9)
    target = HeadingGroundState(1.0625, 1.0625, 0, 1.5e-9)
    steps = connect_heading_poses(world, HeadingGroundValidator(lattice.config),
                                  source, target, max_distance_m=.5)
    assert len(steps) == 1 and steps[0].motion is HeadingMotion.FORWARD
    assert (steps[0].source, steps[0].target) == (source, target)


def test_stationary_half_turn_is_a_single_attachment_action():
    env, world, lattice = open_fixture()
    node = next(i for i, s in lattice.states.items() if s == HeadingGroundState(1.0625, 1.0625, 0, 0))
    target = lattice.states[node]
    source = replace(target, yaw_rad=math.pi)
    steps = connect_heading_poses(world, HeadingGroundValidator(lattice.config),
                                  source, target, max_distance_m=0)
    assert len(steps) == 1 and steps[0].motion is HeadingMotion.ROTATE
    link = HeadingAttachment(node, steps[0].motion)
    assert audit_attachment(env, world, lattice, source, link, outgoing=True, max_distance_m=0) is None


@pytest.mark.parametrize("block,reason", [(Occupancy.OCCUPIED, "occupied"), (Occupancy.UNKNOWN, "unknown")])
def test_compound_translation_cannot_cross_blocked_or_unknown_raster(block, reason):
    env, world, lattice = open_fixture()
    pose = HeadingGroundState(.5625, 1.0, 0, 0)
    target = HeadingGroundState(1.5625, 1.0625, 0, 0)
    node = next(i for i, state in lattice.states.items() if state == target)
    cap = 1.1
    link = next(link for link in heading_attachments(
        world, lattice, pose, outgoing=True, max_distance_m=cap
    ) if link.node_id == node)
    cells = world.occupancy.copy()
    cells[world.geometry.xy_to_cell(1.0625, 1.0625)] = block
    world = replace(world, occupancy=cells)
    validator = HeadingGroundValidator(lattice.config)
    assert validator.check_state(world, pose) and validator.check_state(world, target)
    assert node not in {link.node_id for link in heading_attachments(
        world, lattice, pose, outgoing=True, max_distance_m=cap
    )}
    assert audit_attachment(env, world, lattice, pose, link, outgoing=True, max_distance_m=cap) == ("raster", reason)


def test_compound_audit_checks_physical_truth_even_if_raster_is_clear():
    env, world, lattice = open_fixture()
    pose = HeadingGroundState(.5625, 1.0, 0, 0)
    target = HeadingGroundState(1.5625, 1.0625, 0, 0)
    node = next(i for i, state in lattice.states.items() if state == target)
    link = next(link for link in heading_attachments(
        world, lattice, pose, outgoing=True, max_distance_m=1.1
    ) if link.node_id == node)
    wall = region("unrepresented wall", (1, .875), (1.125, 1.25))
    env = replace(env, ground_truth=replace(env.ground_truth, obstacles=(wall,)))
    assert audit_attachment(env, world, lattice, pose, link, outgoing=True, max_distance_m=1.1)[0] == "physical"


@pytest.mark.parametrize("kind", ["mixed", "order", "discontinuous", "destination", "nonfinite"])
def test_independent_audit_rejects_malformed_sequences(kind):
    env, world, lattice = open_fixture()
    pose = HeadingGroundState(.5625, 1.0, 0, 0)
    node = next(i for i, s in lattice.states.items() if s == HeadingGroundState(1.0625, 1.0625, 0, 0))
    link = next(link for link in heading_attachments(
        world, lattice, pose, outgoing=True, max_distance_m=.8
    ) if link.node_id == node)
    first, forward, last = link.steps
    if kind == "mixed":
        link = replace(link, motion=HeadingMotion.FORWARD)
    elif kind == "order":
        link = replace(link, steps=(first, last, forward))
    elif kind == "discontinuous":
        link = replace(link, steps=(first, replace(forward, source=pose), last))
    elif kind == "destination":
        link = replace(link, steps=(first, forward, replace(last, target=replace(last.target, yaw_rad=.2))))
    else:
        bad = replace(first.target)
        object.__setattr__(bad, "yaw_rad", math.inf)
        link = replace(link, steps=(replace(first, target=bad), forward, last))
    assert audit_attachment(env, world, lattice, pose, link, outgoing=True, max_distance_m=.8)[0] == "structure"


@pytest.mark.parametrize("yaw", [math.nan, math.inf, -math.inf])
def test_nonfinite_endpoint_fails_closed(yaw):
    env, world, lattice = open_fixture()
    node = next(iter(lattice.states))
    pose = replace(lattice.states[node])
    object.__setattr__(pose, "yaw_rad", yaw)
    assert not heading_attachments(world, lattice, pose, outgoing=True, max_distance_m=.8)
    assert audit_attachment(env, world, lattice, pose, HeadingAttachment(node, None),
                            outgoing=True, max_distance_m=.8) == ("structure", "non-finite pose")


def test_route_search_counts_attachment_actions_and_zero_cost_aliases():
    from scripts.benchmark_mission1 import _measure_route

    # The shortcut has fewer arcs and less distance, but equal attachment and lattice costs
    # would incorrectly favor it. The alias plus two lattice actions is the minimum.
    edges = [(0, 1, 1., "FORWARD", 0.), (1, 2, 0., "ROTATE", math.pi / 2)]
    starts = [(0, ()), (2, ((0., "ROTATE", .4), (.25, "FORWARD", 0.), (0., "ROTATE", -.4)))]
    result = _measure_route([0, 1, 2], edges, starts, [(2, ())], heading=True)
    assert (result["actions"], result["path_length_m"], result["rotations"]) == (2, 1., 1)
    result = _measure_route([2], [], starts[1:], [(2, ())], heading=True)
    assert (result["actions"], result["path_length_m"], result["rotations"], result["rotation_rad"]) == (
        3, .25, 2, .8)
