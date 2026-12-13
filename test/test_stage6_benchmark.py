"""Tests for Stage 6 budget matching and independent graph evaluation."""

import math

from scipy.sparse.csgraph import dijkstra
import pytest

from m4_planning_core import multimodal, prm
from m4_planning_core.graph import NodeMode
from scripts.benchmark_stage6 import BUDGETS, calibrate, lattice_case, scenarios, snapshot_metrics
from scripts.benchmark_stage6_analysis import (
    checkpoint_rows, correctness, evaluate, ground_valid, probe_points, queries, sparse_graph,
)
from scripts.benchmark_stage6_report import describe, wilson
from m4_planning_core.stage5_fixtures import prm_config


@pytest.fixture(scope="module")
def cases():
    return {case.name: case for case in scenarios()}


def test_sparse_endpoint_can_coincide_and_still_preserves_direction():
    graph = sparse_graph([(0, 1, 0), (1, 2, 2.5)], 3)
    assert dijkstra(graph, indices=0)[2] == 2.5
    assert math.isinf(dijkstra(graph, indices=2)[0])


@pytest.mark.parametrize("method", list(prm.PrmMethod))
def test_matching_reaches_first_prefix_for_each_mode(cases, method):
    case = cases["empty"]
    world = case.to_world()
    budget = (8, 8)
    targets = (5, 5)
    draw = calibrate(case, world, method, 19, targets, budget)
    config = prm_config(case, walk_attempts=draw[0], fly_attempts=draw[1], seed=19)
    build = prm.build_prm_graph(world, config, method)
    assert sum(sample.check.valid for sample in build.walk_samples) == 5
    assert sum(sample.check.valid for sample in build.fly_samples) == 5
    assert build.walk_samples[-1].check.valid
    assert build.fly_samples[-1].check.valid
    assert calibrate(case, world, method, 19, (0, 0), budget) == (0, 0)


def test_queries_use_valid_shared_endpoints_without_mutating_graph(cases, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    (tmp_path / ".pytest_cache").mkdir()
    case = cases["solid_wall"]
    world = case.to_world()
    lattice = lattice_case(case, world, BUDGETS["medium"])
    build = multimodal.build_multimodal_graph(world, lattice.config)
    before = snapshot_metrics(build, case.name)
    points = probe_points(case)
    fixed = queries(case, points)
    assert all(start_mode == goal_mode == NodeMode.WALK and
               ground_valid(case, start, start) and ground_valid(case, goal, goal)
               for _, start, goal, start_mode, goal_mode, _ in fixed)
    results = evaluate(case, world, build, points, fixed)
    assert snapshot_metrics(build, case.name) == before
    assert correctness(lattice, build)["passed"]
    assert all(result["walk_length_m"] is None and result["multimodal_length_m"] is not None
               for result in results["queries"].values())
    assert all(result["temporary_nodes"] == 2 for result in results["queries"].values())


def test_terrain_oracle_distinguishes_step_from_ramp(cases):
    for name, can_cross in [("raised_platform", False), ("ramp", True)]:
        case = cases[name]
        assert ground_valid(case, (1.6, 2), (2.4, 2)) == can_cross
        lattice = lattice_case(case, case.to_world(), BUDGETS["medium"])
        assert correctness(lattice, multimodal.build_multimodal_graph(
            lattice.to_world(), lattice.config,
        ))["passed"]


def test_intervals_report_uncertainty_and_handle_missing_data():
    assert wilson(0, 0) is None
    low, high = wilson(30, 30)
    assert 0.88 < low < 0.90 and high == pytest.approx(1)
    assert describe([None]) is None
    stats = describe([0, 1, 2])
    assert stats["mean"] == stats["median"] == stats["sd"] == 1
    assert stats["mean_ci95"][0] < 1 < stats["mean_ci95"][1]


def test_checkpoint_discards_only_interrupted_last_record(tmp_path):
    path = tmp_path / "runs.jsonl"
    path.write_bytes(b'{"id": "complete"}\n{"id": ')
    assert checkpoint_rows(path, repair=True) == [{"id": "complete"}]
    assert path.read_bytes() == b'{"id": "complete"}\n'
