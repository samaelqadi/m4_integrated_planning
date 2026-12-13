"""Acceptance, independent geometry, and reproducibility tests for Stage 4."""

from dataclasses import replace
from itertools import combinations
import math
from pathlib import Path

import numpy as np
import pytest

from m4_planning_core.airspace import Airspace, VoxelOccupancy
from m4_planning_core.graph import DirectedGraph, Edge, MovementType, NodeMode
from m4_planning_core.graph_snapshot import GraphSnapshot
from m4_planning_core.multimodal import build_multimodal_graph
from m4_planning_core.room import load_room_config
from m4_planning_core.stage4_fixtures import make_multimodal_scenarios
from m4_planning_core.walk_graph import DeterministicWalkBuilder
from m4_planning_core.walk_graph_conversion import from_walk_graph
from m4_planning_core.world import GridGeometry, WorldModel
from scripts.audit_stage4_multimodal import audit_scenario


ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = {case.name: case for case in make_multimodal_scenarios(load_room_config(ROOT / "config/room.yaml"))}


def xyz(node):
    return node.x_m, node.y_m, node.z_m


@pytest.fixture(scope="module")
def builds():
    return {name: build_multimodal_graph(case.to_world(), case.config)
            for name, case in SCENARIOS.items()}


@pytest.fixture(scope="module")
def reports(builds):
    return {name: audit_scenario(case, builds[name]) for name, case in SCENARIOS.items()}


@pytest.mark.parametrize("name", SCENARIOS)
def test_existing_walk_graph_is_preserved_and_all_emitted_records_pass_oracle(name, builds, reports):
    result, report = builds[name], reports[name]
    case = SCENARIOS[name]
    legacy = from_walk_graph(DeterministicWalkBuilder(case.config.walk).build(case.to_world()))
    graph = result.graph
    walk = {key: node for key, node in graph.nodes.items() if node.mode is NodeMode.WALK}
    edges = {key: edge for key, edge in graph.edges.items() if edge.movement_type is MovementType.WALK}
    assert walk == legacy.nodes
    assert edges == legacy.edges
    assert report["passed"]
    assert report["false_accepts"] == report["metric_errors"] == []


@pytest.mark.parametrize("name", SCENARIOS)
def test_neighbors_match_brute_force_and_every_possible_staging_join_is_served(name, builds):
    build = builds[name]
    graph = build.graph
    fly = [node for node in graph.nodes.values() if node.mode is NodeMode.FLY]
    choices = {(a.id, b.id) for a, b in combinations(fly, 2)
               if math.dist(xyz(a), xyz(b)) <= build.config.fly_neighbor_radius_m}
    directed = choices | {(b, a) for a, b in choices}
    assert len({xyz(node) for node in fly}) == len(fly)
    assert {(arc.source_id, arc.target_id) for arc in build.fly_motions} == directed
    accepted = {(arc.source_id, arc.target_id) for arc in build.fly_motions if arc.check.valid}
    assert accepted == {(edge.source_id, edge.target_id) for edge in graph.edges.values()
                        if edge.movement_type is MovementType.FLY}
    for pair in build.staging_pairs:
        if not pair.usable:
            continue
        stage = next(node for node in fly if xyz(node) == pair.xyz_m)
        expected = {arc for arc in accepted if stage.id in arc}
        incident = graph.in_edges[stage.id] | graph.out_edges[stage.id]
        assert expected == {(graph.edges[key].source_id, graph.edges[key].target_id)
                            for key in incident
                            if graph.edges[key].movement_type is MovementType.FLY}


@pytest.mark.parametrize("name", SCENARIOS)
def test_repeated_builds_preserve_every_id_and_snapshot_byte(name, builds, tmp_path):
    case = SCENARIOS[name]
    first, second = builds[name], build_multimodal_graph(case.to_world(), case.config)
    assert first == second
    options = dict(graph_revision=2, map_id=name, map_revision=1)
    a, b = tmp_path / "first.json", tmp_path / "second.json"
    first.snapshot(**options).save(a)
    second.snapshot(**options).save(b)
    assert a.read_bytes() == b.read_bytes()
    loaded = GraphSnapshot.load(a)
    assert loaded.algorithm == "deterministic_multimodal_lattice"
    assert loaded.settings["config"]["fly_spacing_m"] == case.config.fly_spacing_m
    assert loaded.settings["transition_path"] == "vertical"
    assert loaded.to_graph() == first.graph


def test_empty_room_has_walk_and_fly_connectivity(reports):
    report = reports["empty"]
    assert report["weak_components_by_mode"] == {"WALK": 1, "FLY": 1}
    assert report["edges"]["WALK"] and report["edges"]["FLY"]


def test_solid_wall_has_a_valid_route_only_with_flight(reports, builds):
    demo = reports["solid_wall"]["demo"]
    graph = builds["solid_wall"].graph
    assert not demo["walk_only_reachable"]
    assert demo["multimodal_reachable"]
    assert {"TAKEOFF", "FLY", "LAND"} <= set(demo["route_modes"])
    current = demo["start_id"]
    for edge_id in demo["route_edge_ids"]:
        edge = graph.edges[edge_id]
        assert edge.source_id == current
        current = edge.target_id
    assert current == demo["goal_id"]


def test_overhead_and_unknown_scenarios_reject_between_endpoint_collisions(reports):
    assert reports["overhead"]["fly_motion_rejections"]["occupied"] > 0
    assert reports["unknown_airspace"]["fly_motion_rejections"]["unknown"] > 0
    assert reports["unknown_airspace"]["fly_sample_rejections"]["unknown"] > 0
    assert reports["unknown_airspace"]["weak_components_by_mode"]["FLY"] == 2


def test_ground_only_and_all_unknown_airspace_produce_only_walk(builds):
    base = SCENARIOS["ground_only"].to_world()
    air = SCENARIOS["empty"].to_world().airspace
    unknown = Airspace(air.geometry, np.full(air.occupancy.shape, VoxelOccupancy.UNKNOWN))
    with_unknown = WorldModel(base.geometry, base.elevation_m, base.occupancy,
                              frame_id=air.geometry.frame_id, airspace=unknown)
    expected = builds["ground_only"]
    actual = build_multimodal_graph(with_unknown, SCENARIOS["ground_only"].config)
    assert actual.graph == expected.graph
    for result in (actual, expected):
        assert not result.fly_available
        assert result.staging_pairs == result.fly_samples == result.fly_motions == ()
        assert all(node.mode is NodeMode.WALK for node in result.graph.nodes.values())


def test_asymmetric_pad_emits_only_takeoff_and_voxel_resolution_changes_connectivity(reports, builds):
    fine, coarse = reports["asymmetric_fine"], reports["asymmetric_coarse"]
    assert fine["demo"]["takeoff_arc"] and not fine["demo"]["land_arc"]
    assert fine["demo"]["staging_id"] not in fine["staging_without_fly_neighbor"]
    assert not coarse["demo"]["takeoff_arc"] and not coarse["demo"]["land_arc"]
    assert fine["nodes"]["FLY"] > coarse["nodes"]["FLY"]
    assert fine["edges"]["FLY"] > coarse["edges"]["FLY"]
    assert len(fine["false_rejects"]) < len(coarse["false_rejects"])
    assert tuple(sample.xyz_m for sample in builds["asymmetric_fine"].fly_samples) == tuple(
        sample.xyz_m for sample in builds["asymmetric_coarse"].fly_samples
    )


def test_staging_and_roundoff_coincident_fly_samples_share_a_node():
    seed = SCENARIOS["empty"].to_world()
    grid = GridGeometry(5, 5, 0.8)
    world = WorldModel(grid, np.zeros((5, 5)), np.zeros((5, 5)),
                       frame_id=seed.frame_id, airspace=seed.airspace)
    config = replace(SCENARIOS["empty"].config, staging_height_m=1.2,
                     walk=replace(SCENARIOS["empty"].config.walk, node_stride_cells=1))
    result = build_multimodal_graph(world, config)
    fly = [node for node in result.graph.nodes.values() if node.mode is NodeMode.FLY]
    assert len(fly) == 100
    assert len(result.staging_pairs) == 25
    assert all(pair.usable for pair in result.staging_pairs)
    assert any(sample.xyz_m[2] == 1.2000000000000002 for sample in result.fly_samples)
    assert any(node.z_m == 1.2 for node in fly)
    assert all(node.z_m != 1.2000000000000002 for node in fly)


def test_rejected_transition_pairs_do_not_create_staging_nodes():
    case = SCENARIOS["empty"]
    config = replace(case.config, staging_height_m=0.4)
    result = build_multimodal_graph(case.to_world(), config)
    assert result.staging_pairs and not any(pair.usable for pair in result.staging_pairs)
    assert any(pair.position.valid for pair in result.staging_pairs)
    assert sum(node.mode is NodeMode.FLY for node in result.graph.nodes.values()) == sum(
        sample.check.valid for sample in result.fly_samples
    )
    assert all(edge.movement_type in (MovementType.WALK, MovementType.FLY)
               for edge in result.graph.edges.values())


def test_analytic_audit_detects_an_inserted_unsafe_edge_even_if_structurally_valid(builds):
    result = builds["unknown_airspace"]
    motion = next(arc for arc in result.fly_motions if arc.check.reason == "unknown")
    a, b = (xyz(result.graph.nodes[key]) for key in (motion.source_id, motion.target_id))
    length = math.dist(a, b)
    dz = b[2] - a[2]
    horizontal = math.dist(a[:2], b[:2])
    invalid_edge = Edge(max(result.graph.edges) + 1, motion.source_id, motion.target_id,
                        MovementType.FLY, length, horizontal, dz, math.atan2(dz, horizontal))
    graph = DirectedGraph.from_records(result.graph.nodes.values(),
                                       (*result.graph.edges.values(), invalid_edge))
    report = audit_scenario(SCENARIOS["unknown_airspace"], replace(result, graph=graph))
    assert not report["passed"]
    assert {"edge": invalid_edge.id, "mode": "FLY", "reason": "unknown"} in report["false_accepts"]


@pytest.mark.parametrize("changes", [
    {"fly_spacing_m": 0},
    {"fly_neighbor_radius_m": math.inf},
    {"staging_height_m": -1},
    {"fly_clearance_m": 0.1},
])
def test_invalid_sampling_and_shared_clearance_parameters_are_rejected(changes):
    with pytest.raises(ValueError):
        replace(SCENARIOS["empty"].config, **changes)
