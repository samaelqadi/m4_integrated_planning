"""Check every fixture and the historical WALK clearance regressions."""

from pathlib import Path

import numpy as np
import pytest

from m4_planning_core.adapter import SyntheticMapAdapter
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region, check_segment
from m4_planning_core.capabilities import capabilities_for
from m4_planning_core.room import load_room_config, make_room_mapping_output
from m4_planning_core.test_rooms import GroundRoom, check_probe, make_air_rooms, make_ground_rooms
from m4_planning_core.walk_geometry_audit import audit_walk
from m4_planning_core.walk_graph import WalkBuildConfig
from m4_planning_core.world import Occupancy


CONFIG = Path(__file__).resolve().parents[1] / "config" / "room.yaml"
DOORWAY = load_room_config(CONFIG)
GROUND_ROOMS = make_ground_rooms(DOORWAY)
AIR_ROOMS = make_air_rooms()


@pytest.mark.parametrize("room", GROUND_ROOMS, ids=lambda room: room.name)
def test_ground_room_is_reproducible_and_matches_analytic_probes(room):
    rebuilt = {item.name: item for item in make_ground_rooms(DOORWAY)}[room.name]
    assert room == rebuilt
    world, second_world = room.to_world(), rebuilt.to_world()
    assert world.geometry == second_world.geometry
    assert world.geometry.resolution_m == room.resolution_m
    assert (world.geometry.origin_x_m, world.geometry.origin_y_m) == room.space.bounds.lower
    np.testing.assert_array_equal(world.occupancy, second_world.occupancy)
    np.testing.assert_array_equal(world.elevation_m, second_world.elevation_m)
    assert not capabilities_for(world).fly_clearance
    for probe in room.probes:
        assert check_probe(room, probe).reason == probe.expected, probe.name


@pytest.mark.parametrize("room", AIR_ROOMS, ids=lambda room: room.name)
def test_air_room_has_explicit_expected_3d_results(room):
    assert room in make_air_rooms()
    for probe in room.probes:
        forward = check_probe(room, probe)
        reverse = check_segment(room.space, probe.end, probe.start, room.clearance_m)
        assert forward.reason == reverse.reason == probe.expected, probe.name


@pytest.fixture(scope="module")
def audited_rooms():
    return {room.name: audit_walk(room) for room in GROUND_ROOMS}


@pytest.mark.parametrize("name", [
    "empty", "doorway", "solid_wall", "narrow_corridor", "thin_wall",
    "clearance_gap", "unknown_ground", "raised_platform", "ramp",
])
def test_legacy_graph_has_no_geometric_false_accepts_in_other_rooms(audited_rooms, name):
    _, audit = audited_rooms[name]
    assert audit.passed
    assert not audit.false_accepts
    assert not audit.metric_mismatches
    if name in {"raised_platform", "ramp"}:
        assert audit.false_rejects is None
        assert audit.comparable_edge_candidates is None
    elif name == "clearance_gap":
        assert audit.nodes == audit.edges == 0
        assert len(audit.false_rejects) == 28
        assert all(item.kind == "node" for item in audit.false_rejects)
    else:
        assert audit.false_rejects == ()


def test_disconnected_room_rejects_both_historical_clearance_failures(audited_rooms):
    room = next(room for room in GROUND_ROOMS if room.name == "disconnected")
    graph, audit = audited_rooms[room.name]
    assert audit.passed
    assert not audit.false_accepts
    assert not audit.false_rejects
    assert not audit.metric_mismatches
    assert (audit.nodes, audit.edges) == (8, 6)

    nodes = {node.id: node for node in graph.nodes}
    emitted = {frozenset((edge.source_id, edge.target_id)) for edge in graph.edges}
    historical_cases = (
        (68, 136, (1.125, 1.125, 0.0), (2.125, 2.125, 0.0)),
        (72, 132, (2.125, 1.125, 0.0), (1.125, 2.125, 0.0)),
    )
    for source_id, target_id, start, end in historical_cases:
        for node, expected in ((nodes[source_id], start), (nodes[target_id], end)):
            assert (node.x_m, node.y_m, node.z_m) == expected
        assert frozenset((source_id, target_id)) not in emitted
        result = check_segment(room.space, start[:2], end[:2], room.clearance_m)
        assert (result.reason, result.region) == ("obstacle", "grazing block")
        assert result.distance_m == pytest.approx(0.1767766952966369, abs=1e-12)
        assert result.distance_m < room.clearance_m

    sides = {node.id: node.x_m < 2.5 for node in graph.nodes}
    assert set(sides.values()) == {True, False}
    assert all(sides[edge.source_id] == sides[edge.target_id] for edge in graph.edges)


def test_doorway_reuses_original_map_and_has_a_door_crossing(audited_rooms):
    room = next(room for room in GROUND_ROOMS if room.name == "doorway")
    existing = SyntheticMapAdapter().to_world(make_room_mapping_output(DOORWAY))
    rebuilt = room.to_world()
    assert existing.geometry == rebuilt.geometry
    np.testing.assert_array_equal(rebuilt.occupancy, existing.occupancy)
    np.testing.assert_array_equal(rebuilt.elevation_m, existing.elevation_m)

    graph, audit = audited_rooms[room.name]
    nodes = {node.id: node for node in graph.nodes}
    assert any(nodes[edge.source_id].x_m < 2.5 < nodes[edge.target_id].x_m for edge in graph.edges)
    assert (audit.nodes, audit.edges) == (536, 1942)


def test_thin_wall_has_valid_endpoints_but_production_rejects_the_jump(audited_rooms):
    graph, _ = audited_rooms["thin_wall"]
    ids = {(node.x_m, node.y_m): node.id for node in graph.nodes}
    start, end = ids[(1.125, 1.125)], ids[(2.125, 1.125)]
    assert (start, end) not in {(edge.source_id, edge.target_id) for edge in graph.edges}


def test_corner_cut_blocked_by_a_single_orthogonal_cell():
    room = GroundRoom(
        "corner", AnalyticSpace(Box((0, 0), (1, 1)),
                                (Region("orthogonal cell", Box((0.5, 0), (1, 0.5))),)),
        0.5, WalkBuildConfig(0, 0, 0, 1), (),
    )
    graph, audit = audit_walk(room)
    assert {0, 3} <= {node.id for node in graph.nodes}
    assert (0, 3) not in {(edge.source_id, edge.target_id) for edge in graph.edges}
    assert check_segment(room.space, (0.25, 0.25), (0.75, 0.75)).reason == "obstacle"
    assert audit.passed


def test_unknown_footprint_and_room_limits_are_rejected(audited_rooms):
    unknown = next(room for room in GROUND_ROOMS if room.name == "unknown_ground").to_world()
    mask = unknown.occupancy == Occupancy.UNKNOWN
    assert np.count_nonzero(mask) == 32
    assert np.isnan(unknown.elevation_m[mask]).all()
    graph, _ = audited_rooms["unknown_ground"]
    assert all(not mask[node.row, node.col] for node in graph.nodes)

    empty, _ = audited_rooms["empty"]
    assert {(node.row, node.col) for node in empty.nodes} == {
        (row, col) for row in range(1, 15) for col in range(1, 15)
    }


def test_step_and_ramp_surfaces_keep_the_legacy_terrain_behavior(audited_rooms):
    platform, _ = audited_rooms["raised_platform"]
    assert {node.z_m for node in platform.nodes} == {0.0, 0.2}
    assert all(edge.delta_z_m == 0.0 for edge in platform.edges)
    ramp, _ = audited_rooms["ramp"]
    expected_slope = 0.1
    assert all(node.z_m == pytest.approx(expected_slope * node.x_m) for node in ramp.nodes)
    assert any(edge.delta_z_m > 0 for edge in ramp.edges)
