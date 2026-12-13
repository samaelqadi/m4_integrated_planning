"""Focused checks for the ground optimization comparison."""

from dataclasses import replace
import math

from m4_planning_core.heading_reference import audit_prm_candidate_policy
from m4_planning_core.mission1_environments import environments
from scripts.benchmark_mission1 import _build, _measure_route, run_trial
from m4_planning_core.prm_calibration import xyz_calibration_check
from scripts.benchmark_mission3a import sampling_plan


def development(family):
    return next(env for env in environments(splits=("development",)) if env.family == family)


def test_physical_objectives_trade_off_and_include_endpoint_actions():
    edges = [(0, 1, 1., "FORWARD", 0.), (2, 3, 2., "FORWARD", 0.)]
    starts = [(0, ((0., "ROTATE", -.8), (.25, "FORWARD", 0.))), (2, ())]
    goals = [(1, ()), (3, ((0., "ROTATE", .1),))]
    distance = _measure_route(range(4), edges, starts, goals, heading=True, objective="distance")
    rotation = _measure_route(range(4), edges, starts, goals, heading=True, objective="rotation")
    assert (distance["path_length_m"], distance["rotation_rad"], distance["actions"]) == (1.25, .8, 3)
    assert (rotation["path_length_m"], rotation["rotation_rad"], rotation["actions"]) == (2., .1, 2)
    assert rotation == _measure_route(reversed(range(4)), edges[::-1], starts[::-1], goals[::-1],
                                      heading=True, objective="rotation")


def test_reference_detects_missing_candidate_check_even_without_missing_edge():
    env = development("solid_wall")
    world = env.observed_world()
    build, _ = _build(env, world, "heading_uniform_backfill", 7,
                      {"walk_target_positions": 24, "walk_attempts": 40, "walk_candidate_check_budget": 8})
    assert not audit_prm_candidate_policy(env, world, build)
    rejected = next(m for m in build.walk_motions if not m.valid)
    broken = replace(build, walk_motions=tuple(m for m in build.walk_motions if m != rejected))
    assert audit_prm_candidate_policy(env, world, broken)


def test_sampling_budget_records_shortfall_and_xyz_can_change_neighborhoods():
    budget = sampling_plan(20, .25, 40)
    assert budget["expected_attempts"] == 80 and budget["attempt_cap"] == 40
    assert budget["planned_shortfall_probability"] > .9
    check = xyz_calibration_check([(0, 0, 0), (.8, 0, .08), (.4, 0, 0)], .8)
    assert (check["xy_directed_pairs"], check["xyz_directed_pairs"], check["xy_only_directed_pairs"]) == (6, 4, 2)


def test_common_benchmark_reports_two_routes_and_instrumentation():
    row = run_trial(development("open_room"), "h4", ground_comparison=True)
    query = row["queries"][0]
    assert row["passed"] and row["candidate_checks"] >= row["accepted_connections"] > 0
    assert row["peak_bytes"] > 0 and row["retained_graph_bytes"] > 0
    assert row["audit_s"] >= 0 and row["query_evaluation_s"] >= 0
    routes = query["routes"]
    assert routes["distance"]["path_length_m"] <= routes["rotation"]["path_length_m"]
    assert routes["rotation"]["rotation_rad"] <= routes["distance"]["rotation_rad"]
    assert all(math.isfinite(r["actions"]) for r in routes.values())
