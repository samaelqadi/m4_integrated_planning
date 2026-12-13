"""Checks for Stage 7.1 sampling and radius calibration."""

import math

import numpy as np
import pytest

from m4_planning_core.prm import PrmMethod
from m4_planning_core.stage5_fixtures import prm_config
from m4_planning_core.world import GridGeometry, WorldModel
from scripts.benchmark_stage6 import scenarios


def test_area_and_sample_equations():
    from m4_planning_core.prm_calibration import (
        estimated_acceptance_probability, estimated_sampling_attempts, target_accepted_nodes,
    )

    assert target_accepted_nodes(1.5, 0.4) == 10
    assert estimated_acceptance_probability(1.5, 16.0) == pytest.approx(0.09375)
    assert estimated_sampling_attempts(10, 0.09375) == 107
    assert target_accepted_nodes(0, 0.4) == 0
    assert estimated_sampling_attempts(0, 0) == 0
    assert estimated_sampling_attempts(1, 0) is None
    assert estimated_acceptance_probability(0, 0) == 0
    with pytest.raises(ValueError):
        estimated_acceptance_probability(16, 1.5)
    with pytest.raises(ValueError):
        target_accepted_nodes(1, 0)


def test_original_radius_distinguishes_caps_and_impossible_degrees():
    from m4_planning_core.prm_calibration import original_radius

    result = original_radius(11, 10, 4, max_radius_m=2)
    assert result.status == "ok"
    assert result.radius_m == pytest.approx(math.sqrt(4 / math.pi))
    capped = original_radius(11, 10, 4, max_radius_m=1)
    assert capped.status == "max_radius_exceeded" and capped.radius_m is None
    assert capped.uncapped_radius_m == pytest.approx(result.radius_m)
    assert original_radius(5, 10, 6, max_radius_m=2).status == "impossible_degree"
    for n in (0, 1):
        assert original_radius(n, 10, 4, max_radius_m=2).status == "insufficient_nodes"
    assert original_radius(11, 0, 4, max_radius_m=2).status == "no_valid_area"


def test_shape_radius_inverts_corridor_probability_and_respects_cap():
    from m4_planning_core.prm_calibration import (
        estimate_ground_area, fit_shape_model, solve_shape_radius,
    )

    case = next(case for case in scenarios() if case.name == "narrow_corridor")
    area = estimate_ground_area(case.ground.to_world(), case.config.walk, spacing_m=0.02)
    assert area.sampling_area_m2 == 16
    assert area.valid_area_m2 == pytest.approx(1.5006, abs=0.06)
    model = fit_shape_model(area)
    # Independently integrated pair probabilities for a 0.41 m by 3.66 m rectangle.
    assert model.expected_degree(10, 0.8) == pytest.approx(9 * 0.381633, abs=0.06)
    assert model.expected_degree(10, 0.0) == 0
    result = solve_shape_radius(model, 10, 4, max_radius_m=1.1)
    assert result.status == "ok" and 0.8 < result.radius_m < 1.1
    assert model.expected_degree(10, result.radius_m) == pytest.approx(4, abs=2e-5)
    capped = solve_shape_radius(model, 10, 6, max_radius_m=1.1)
    assert capped.status == "max_radius_exceeded" and capped.radius_m is None
    assert capped.max_expected_degree == pytest.approx(9 * 0.505797, abs=0.06)
    assert solve_shape_radius(model, 9, 8, max_radius_m=1.1).radius_m is None


def test_empty_ground_has_no_shape_solution():
    from m4_planning_core.prm_calibration import (
        estimate_ground_area, fit_shape_model, solve_shape_radius,
    )
    case = next(case for case in scenarios() if case.name == "empty")
    world = WorldModel(GridGeometry(2, 2, 0.25), np.zeros((2, 2)), np.ones((2, 2), dtype=int))
    area = estimate_ground_area(world, case.config.walk, spacing_m=0.05)
    assert area.valid_area_m2 == 0
    assert solve_shape_radius(fit_shape_model(area), 5, 4, max_radius_m=1).status == "no_valid_area"


@pytest.mark.parametrize("method", list(PrmMethod))
def test_bounded_sampling_matches_existing_builder_and_keeps_nodes(method):
    from m4_planning_core.prm import build_prm_graph
    from m4_planning_core.prm_calibration import build_sampled_ground_prm, sample_walk_to_target

    case = next(case for case in scenarios() if case.name == "narrow_corridor")
    world = case.ground.to_world()
    config = prm_config(case, fly_attempts=0, seed=3)
    short = sample_walk_to_target(world, config.walk, method, 3, target=7, attempt_cap=1)
    assert short.status == "attempt_budget_exhausted" and len(short.samples) == 1
    sample = sample_walk_to_target(world, config.walk, method, 3, target=7, attempt_cap=220)
    assert sample.status == "target_reached" and len(sample.nodes) == 7
    assert len(sample.samples) == len(sample.nodes) + sample.rejected + sample.duplicates
    from dataclasses import replace
    config = replace(config, walk_attempts=len(sample.samples))
    baseline = build_prm_graph(world, config, method)
    reused = build_sampled_ground_prm(world, config, method, sample)
    assert reused.graph == baseline.graph
    assert reused.walk_samples == baseline.walk_samples
    wide = build_sampled_ground_prm(world, replace(config, walk_neighbor_radius_m=1.1), method, sample)
    assert wide.graph.nodes == reused.graph.nodes
    assert len(wide.graph.edges) >= len(reused.graph.edges)


def test_bounded_sampling_counts_duplicates_and_stops_at_unique_target():
    from m4_planning_core.prm_calibration import sample_walk_to_target

    case = next(case for case in scenarios() if case.name == "empty")
    sample = sample_walk_to_target(
        case.ground.to_world(), case.config.walk, PrmMethod.UNIFORM, 0,
        target=2, attempt_cap=4, candidates=iter([(0, 0), (1, 1), (1, 1), (2, 2)]),
    )
    assert sample.status == "target_reached"
    assert (len(sample.samples), len(sample.nodes), sample.rejected, sample.duplicates) == (4, 2, 1, 1)


def test_study_retains_infeasible_radii_and_sampling_shortfall(tmp_path):
    import csv

    from scripts.benchmark_stage7_1_calibration import run_study

    output = tmp_path / "study"
    run_study(output, configurations=(("narrow_corridor", 0.60, 8),), seeds=(0,),
              area_spacing_m=0.05, max_attempts=1)
    with (output / "runs.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))

    assert len(rows) == 6
    assert {row["sampling_status"] for row in rows} == {"attempt_budget_exhausted"}
    assert {row["actual_attempts"] for row in rows} == {"1"}
    calculated = [row for row in rows if row["radius_policy"] != "fixed"]
    assert all(row["radius_status"] == "insufficient_nodes" and row["radius_m"] == ""
               and row["walk_edges"] == "" for row in calculated)
    fixed = [row for row in rows if row["radius_policy"] == "fixed"]
    assert all(row["walk_edges"] == "0" and row["audit_passed"] == "True" for row in fixed)
    for name in ("degree_calibration.png", "corridor_queries.png"):
        assert (output / name).read_bytes().startswith(bytes.fromhex("89504e470d0a1a0a"))
