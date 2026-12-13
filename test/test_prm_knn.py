"""Directed capped K-nearest WALK selection and independent auditing."""

from dataclasses import replace

import pytest

from m4_planning_core.prm import PrmMethod, WalkMotion, build_prm_graph
from m4_planning_core.prm_calibration import build_sampled_ground_prm, sample_walk_to_target
from m4_planning_core.stage5_fixtures import prm_config
from scripts.audit_stage5_prm import audit_prm
from scripts.benchmark_stage6 import scenarios


CASES = {case.name: replace(case, air=None) for case in scenarios()}


def build_at(room, positions, cap):
    case = CASES[room]
    world = case.to_world()
    config = replace(prm_config(case, fly_attempts=0, walk_attempts=len(positions)),
                     walk_neighbor_radius_m=cap, walk_max_candidate_neighbors=1)
    sample = sample_walk_to_target(world, config.walk, PrmMethod.UNIFORM, config.seed,
                                   target=len(positions), attempt_cap=len(positions),
                                   candidates=iter(positions))
    return case, build_sampled_ground_prm(world, config, PrmMethod.UNIFORM, sample)


def test_equal_distance_tie_breaks_by_node_id_without_adding_reverse_edges():
    case, build = build_at("empty", [(3, 1), (2, 1), (1, 1), (3, 3)], 1)
    actual = [(m.source_id, m.target_id, m.valid) for m in build.walk_motions]
    assert actual == [(0, 1, True), (1, 0, True), (2, 1, True)]
    assert len(build.graph.out_edges[3]) == len(build.graph.in_edges[3]) == 0
    assert build.config.settings()["walk_max_candidate_neighbors"] == 1
    assert audit_prm(case, build)["passed"]
    extra = replace(build, walk_motions=(*build.walk_motions, WalkMotion(1, 2, False)))
    assert not audit_prm(case, extra)["all_walk_knn_neighbors_checked"]
    assert not audit_prm(case, extra)["passed"]


def test_rejected_nearest_occupies_slot_and_both_selected_directions_are_checked():
    case, build = build_at("ground_only", [(1.5, 1), (2.2, 1), (2.8, 1)], 0.9)
    actual = {(m.source_id, m.target_id): m.valid for m in build.walk_motions}
    assert actual == {(0, 1): True, (1, 2): False, (2, 1): False}
    assert {(e.source_id, e.target_id) for e in build.graph.edges.values()} == {(0, 1)}
    assert audit_prm(case, build)["passed"]


@pytest.mark.parametrize("method", list(PrmMethod))
def test_existing_entry_point_uses_cap_and_k_with_same_sample_prefix(method):
    case = CASES["empty"]
    world = case.to_world()
    config = prm_config(case, fly_attempts=0, walk_attempts=45)
    radius = build_prm_graph(world, config, method)
    assert "walk_max_candidate_neighbors" not in radius.config.settings()
    config = replace(config, walk_max_candidate_neighbors=3)
    knn = build_prm_graph(world, config, method)
    assert knn == build_prm_graph(world, config, method)
    assert knn.graph.nodes == radius.graph.nodes
    assert len(knn.walk_motions) < len(radius.walk_motions)
    assert max(map(len, knn.graph.out_edges.values())) <= 3
    assert audit_prm(case, knn)["passed"]


@pytest.mark.parametrize("bad_k", [0, -1, 2.5, True])
def test_invalid_candidate_limits_are_rejected(bad_k):
    with pytest.raises(ValueError, match="walk_max_candidate_neighbors"):
        replace(prm_config(CASES["empty"]), walk_max_candidate_neighbors=bad_k)


def test_study_logs_paired_counts_memory_and_failed_queries(tmp_path):
    import csv

    from scripts.benchmark_stage8_knn import run_benchmark

    output = tmp_path / "pilot"
    run_benchmark(output, cases=(("solid_wall", 0.50, (4,)),), seeds=(0,), area_spacing_m=0.1)
    with (output / "runs.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 8
    for key in {row["sampler"] for row in rows}:
        pair = [row for row in rows if row["sampler"] == key]
        assert {row["policy"] for row in pair} == {"fixed_080", "fixed_110", "shape_k4", "knn_k4"}
        assert len({(row["accepted_n"], row["sample_sha256"], row["attachment_sha256"]) for row in pair}) == 1
        assert all(row["queries_reached"] == "0" and row["ground_0_length_m"] == "" for row in pair)
        assert all(int(row["graph_retained_bytes"]) > 0 and row["audit_passed"] == "True" for row in pair)
        assert all(int(row["strong_components"]) >= 2 for row in pair)
    with (output / "paired.csv").open(newline="") as stream:
        comparisons = list(csv.DictReader(stream))
    assert len(comparisons) == 6
    assert sum(row["closest_counts"] == "True" for row in comparisons) == 2
    assert all(row["jointly_reached"] == "0" for row in comparisons)



def test_study_keeps_unavailable_shape_radius_without_graph_metrics(tmp_path):
    import csv

    from scripts.benchmark_stage8_knn import run_benchmark

    output = tmp_path / "capped"
    run_benchmark(output, cases=(("narrow_corridor", 0.60, (4,)),), seeds=(0,), area_spacing_m=0.05)
    with (output / "runs.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    shape = [row for row in rows if row["family"] == "shape"]
    assert len(shape) == 2
    assert all(row["status"] == "max_radius_exceeded" and not row["walk_edges"] for row in shape)
    assert all(row["sampling_status"] == "target_reached" for row in rows)
    assert all(row["audit_passed"] == "True" for row in rows if row["family"] != "shape")
