"""Acceptance and reproducibility tests for both Stage 5 samplers."""

from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import pytest

from m4_planning_core.airspace import Airspace, VoxelGeometry, VoxelOccupancy
from m4_planning_core.analytic_geometry import Box, segment_box_distance
from m4_planning_core.graph import MovementType, NodeMode
from m4_planning_core.graph_snapshot import GraphSnapshot
from m4_planning_core.prm import PrmMethod, build_prm_graph
from m4_planning_core.room import load_room_config
from m4_planning_core.stage5_fixtures import make_prm_scenarios, prm_config
from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkBuildConfig, WalkNode
from m4_planning_core.world import GridGeometry, WorldModel
from scripts.audit_stage5_prm import audit_prm, reachability_demo, sampling_counts


ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = {case.name: case for case in make_prm_scenarios(load_room_config(ROOT / "config/room.yaml"))}


@pytest.fixture(scope="module")
def builds():
    return {(name, method): build_prm_graph(case.to_world(), prm_config(case), method)
            for name, case in SCENARIOS.items() for method in PrmMethod}


@pytest.mark.parametrize("name", SCENARIOS)
@pytest.mark.parametrize("method", PrmMethod)
def test_sampling_and_independent_graph_audit_across_all_rooms(name, method, builds):
    case = SCENARIOS[name]
    result = builds[name, method]
    audit = audit_prm(case, result)
    assert audit["passed"] and audit["false_accepts"] == audit["metric_errors"] == []
    counts = sampling_counts(result)
    assert counts["walk_samples"]["attempts"] == result.config.walk_attempts
    assert counts["fly_samples"]["attempts"] == (result.config.fly_attempts if case.air else 0)
    for mode in ("walk_samples", "fly_samples"):
        samples = counts[mode]
        assert samples["attempts"] == samples["valid_attempts"] + samples["rejected_attempts"]
    assert counts["final_walk_nodes"] >= 2 and audit["edges"]["WALK"] > 0
    assert counts["final_walk_nodes"] == counts["walk_samples"]["unique_valid_positions"]
    assert counts["final_fly_nodes"] == (counts["fly_samples"]["unique_valid_positions"]
                                         + counts["additional_staging_nodes"])
    if case.air:
        assert counts["final_fly_nodes"] >= 2 and audit["edges"]["FLY"] > 0
        assert audit["edges"]["TAKEOFF"] > 0 and audit["edges"]["LAND"] > 0
    else:
        assert all(audit["edges"][mode] == 0 for mode in ("FLY", "TAKEOFF", "LAND"))
        assert not result.staging_pairs and not result.fly_available
    grid = result.ground_geometry
    assert any(xy != grid.cell_to_xy(*grid.xy_to_cell(*xy))
               for xy in (sample.xy_m for sample in result.walk_samples)
               if grid.origin_x_m <= xy[0] < grid.origin_x_m + grid.cols * grid.resolution_m
               and grid.origin_y_m <= xy[1] < grid.origin_y_m + grid.rows * grid.resolution_m)


@pytest.mark.parametrize("method", PrmMethod)
def test_solid_wall_traversal_uses_flight_and_asymmetric_staging_is_one_way(method, builds):
    solid = SCENARIOS["solid_wall"]
    route = reachability_demo(solid, builds[solid.name, method])
    assert route["walk_only_reachable"] is False
    assert route["multimodal_reachable"] is True
    assert {"TAKEOFF", "FLY", "LAND"} <= set(route["route_modes"])

    result = builds["asymmetric_fine", method]
    pair = next(pair for pair in result.staging_pairs if pair.takeoff.valid and not pair.land.valid)
    stage = next(node for node in result.graph.nodes.values()
                 if node.mode is NodeMode.FLY and (node.x_m, node.y_m, node.z_m) == pair.xyz_m)
    assert any(result.graph.edges[key].target_id == stage.id
               and result.graph.edges[key].movement_type is MovementType.TAKEOFF
               for key in result.graph.out_edges[pair.walk_id])
    assert all(not (result.graph.edges[key].target_id == pair.walk_id
                    and result.graph.edges[key].movement_type is MovementType.LAND)
               for key in result.graph.out_edges[stage.id])
    assert any(result.graph.edges[key].movement_type is MovementType.FLY
               for key in result.graph.out_edges[stage.id])


@pytest.mark.parametrize("method", PrmMethod)
def test_seeds_and_budgets_control_sequences_and_snapshot_bytes(method, tmp_path):
    case = SCENARIOS["empty"]
    world = case.to_world()
    config = prm_config(case, walk_attempts=8, fly_attempts=11)
    a = build_prm_graph(world, config, method)
    b = build_prm_graph(world, config, method)
    assert a == b
    larger = build_prm_graph(world, replace(config, walk_attempts=13, fly_attempts=15), method)
    assert larger.walk_samples[:8] == a.walk_samples
    assert larger.fly_samples[:11] == a.fly_samples
    alt = build_prm_graph(world, replace(config, seed=config.seed + 1), method)
    assert [sample.xy_m for sample in alt.walk_samples] != [sample.xy_m for sample in a.walk_samples]
    assert [sample.xyz_m for sample in alt.fly_samples] != [sample.xyz_m for sample in a.fly_samples]
    for path, build in ((tmp_path / "a.json", a), (tmp_path / "b.json", b)):
        build.snapshot(graph_revision=1, map_id=case.name, map_revision=1).save(path)
        loaded = GraphSnapshot.load(path)
        assert loaded.algorithm == method.value
        assert loaded.settings["config"]["seed"] == config.seed
        assert loaded.to_graph() == a.graph
    assert (tmp_path / "a.json").read_bytes() == (tmp_path / "b.json").read_bytes()


def test_two_real_samplers_produce_distinct_sequences(builds):
    assert builds["empty", PrmMethod.UNIFORM].walk_samples != builds["empty", PrmMethod.HALTON].walk_samples
    assert builds["empty", PrmMethod.UNIFORM].fly_samples != builds["empty", PrmMethod.HALTON].fly_samples


@pytest.mark.parametrize("method", PrmMethod)
def test_duplicate_attempts_share_one_ground_and_one_staging_node(method, monkeypatch):
    def candidates(method, budget, seed, lower, upper):
        point = (1.0, 1.0) if len(lower) == 2 else (1.0, 1.0, 0.9)
        return iter([point] * budget)

    monkeypatch.setattr("m4_planning_core.prm._candidates", candidates)
    case = SCENARIOS["empty"]
    result = build_prm_graph(case.to_world(), prm_config(case, walk_attempts=4, fly_attempts=3), method)
    counts = sampling_counts(result)
    assert counts["walk_samples"]["duplicate_valid_attempts"] == 3
    assert counts["fly_samples"]["duplicate_valid_attempts"] == 2
    assert counts["additional_staging_nodes"] == 0
    assert counts["final_nodes"] == 2
    assert counts["final_directed_edges"] == 2
    assert {edge.movement_type for edge in result.graph.edges.values()} == {
        MovementType.TAKEOFF, MovementType.LAND,
    }


@pytest.mark.parametrize("method", PrmMethod)
def test_zero_attempts_and_zero_accepted_samples_are_supported(method):
    case = SCENARIOS["solid_wall"]
    empty = build_prm_graph(case.to_world(), prm_config(case, walk_attempts=0, fly_attempts=0), method)
    assert not empty.graph.nodes and not empty.graph.edges
    demo = reachability_demo(case, empty)
    assert demo["status"] == "missing_endpoint_sample" and demo["multimodal_reachable"] is None

    grid = GridGeometry(2, 2, 0.1)
    voxels = VoxelGeometry((2, 2, 2), 0.1, (0.0, 0.0, 0.0), "tiny")
    air = Airspace(voxels, np.full(voxels.shape_zyx, VoxelOccupancy.FREE))
    tiny = WorldModel(grid, np.zeros((2, 2)), np.full((2, 2), -1), frame_id="tiny", airspace=air)
    blocked = build_prm_graph(tiny, prm_config(case, walk_attempts=4, fly_attempts=5), method)
    counts = sampling_counts(blocked)
    assert blocked.fly_available
    assert counts["walk_samples"]["rejected_attempts"] == 4
    assert counts["fly_samples"]["rejected_attempts"] == 5
    assert counts["final_nodes"] == counts["final_directed_edges"] == 0

    unknown = Airspace(voxels, np.full(voxels.shape_zyx, VoxelOccupancy.UNKNOWN))
    no_fly = WorldModel(grid, tiny.elevation_m, tiny.occupancy, frame_id="tiny", airspace=unknown)
    ground = build_prm_graph(no_fly, prm_config(case, walk_attempts=4, fly_attempts=5), method)
    assert len(ground.walk_samples) == 4 and not ground.fly_samples
    assert not ground.fly_available and not ground.graph.nodes


@pytest.mark.parametrize("method", PrmMethod)
def test_thin_unknown_motion_is_rejected_and_coarse_geometry_costs_links(method, builds):
    unknown = audit_prm(SCENARIOS["unknown_airspace"], builds["unknown_airspace", method])
    fine = audit_prm(SCENARIOS["asymmetric_fine"], builds["asymmetric_fine", method])
    coarse = audit_prm(SCENARIOS["asymmetric_coarse"], builds["asymmetric_coarse", method])
    assert unknown["fly_motion_rejections"]["unknown"] > 0
    assert coarse["edges"]["FLY"] < fine["edges"]["FLY"]
    assert len(coarse["false_rejects"]) > len(fine["false_rejects"])


@pytest.mark.parametrize("changes", [
    {"walk_attempts": -1}, {"fly_attempts": True}, {"seed": -1},
    {"walk_neighbor_radius_m": 0}, {"fly_neighbor_radius_m": math.inf},
])
def test_invalid_budget_seed_and_radii_are_rejected(changes):
    with pytest.raises(ValueError):
        replace(prm_config(SCENARIOS["empty"]), **changes)


def test_shared_walk_validator_checks_height_of_short_cell_crossing():
    world = WorldModel(GridGeometry(3, 3, 1), [[0,0,0],[0,0.2,0],[0,0,0]], [[0]*3]*3)
    a, b = (0.4, 1.61), (1.61, 0.4)
    assert segment_box_distance(a, b, Box((1, 1), (2, 2))) == 0
    source, target = WalkNode(10, 1, 0, *a, 0), WalkNode(11, 0, 1, *b, 0)
    strict = DeterministicWalkBuilder(WalkBuildConfig(0, 1.0, 0.05, 1))
    permissive = DeterministicWalkBuilder(WalkBuildConfig(0, 1.0, 0.25, 1))
    for start, end in ((source, target), (target, source)):
        assert not strict.check_motion(world, start, end)
        assert permissive.check_motion(world, start, end)
