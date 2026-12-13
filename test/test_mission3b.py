"""Focused optimization correctness and resumability checks."""

from dataclasses import replace
import json

from m4_planning_core.heading_lattice import HeadingMotion
from m4_planning_core.heading_reference import audit_heading_prm, audit_lattice_candidate_policy, snapshot_safety
from m4_planning_core.mission1_environments import environments
from scripts.benchmark_mission1 import _build, _measure_route
from scripts.optimize_ground_mission3b import recover_records, run_fixture


def open_room():
    return next(env for env in environments(splits=("development",)) if env.family == "open_room")


def test_lattice_audit_detects_removed_turn_and_missing_entire_position():
    env = open_room()
    world = env.observed_world()
    graph, _ = _build(env, world, "h8", 7, {})
    safety = snapshot_safety(env, world)
    assert not audit_lattice_candidate_policy(env, world, graph, safety=safety)
    node, edges = next(iter(graph.outgoing.items()))
    missing_turn = replace(graph, outgoing=graph.outgoing | {node: edges[1:]})
    assert audit_lattice_candidate_policy(env, world, missing_turn, safety=safety)[0]["reason"].endswith("turns incomplete")
    pose = graph.states[node]
    drop = {i for i, p in graph.states.items() if (p.x_m, p.y_m) == (pose.x_m, pose.y_m)}
    missing_point = replace(graph, states={i: p for i, p in graph.states.items() if i not in drop},
                            outgoing={i: e for i, e in graph.outgoing.items() if i not in drop},
                            physical_positions=graph.physical_positions - 1)
    assert audit_lattice_candidate_policy(env, world, missing_point, safety=safety)[0]["missing_count"] == 8


def test_prm_audit_detects_missing_rotation_even_if_group_remains_connected():
    env = open_room()
    world = env.observed_world()
    graph, _ = _build(env, world, "heading_halton_radius", 7, {})
    assert not audit_heading_prm(env, world, graph)
    source = next(i for i, edges in graph.outgoing.items()
                  if sum(e.motion is HeadingMotion.ROTATE for e in edges) == 2)
    edge = next(e for e in graph.outgoing[source] if e.motion is HeadingMotion.ROTATE)
    dest = edge.target_id
    omit = {source: tuple(e for e in graph.outgoing[source] if e.target_id != dest),
            dest: tuple(e for e in graph.outgoing[dest] if e.target_id != source)}
    forged = replace(graph, outgoing=graph.outgoing | omit)
    assert any("adjacent-bearing rotations" in f["reason"] for f in audit_heading_prm(env, world, forged))


def test_distance_tie_is_independent_of_primitive_order():
    small = 2. ** -53
    # The paths have exactly the same sum of represented primitive lengths,
    # including the endpoint link. Prefer the route with less rotation.
    edges = [(0, 1, small, "FORWARD", 0.), (1, 2, small, "FORWARD", 0.),
             (3, 4, small, "FORWARD", 0.), (4, 5, 1., "FORWARD", 0.)]
    starts = [(0, ((1., "FORWARD", 0.), (0., "ROTATE", .1))), (3, ((small, "FORWARD", 0.),))]
    result = _measure_route(range(6), edges, starts, [(2, ()), (5, ())],
                            heading=True, objective="distance")
    assert result["path_length_m"] == 1 + 2 * small
    assert result["rotation_rad"] == 0
    assert result["actions"] == 3


def test_resume_repairs_partial_final_line_and_reuses_effective_build(tmp_path):
    path = tmp_path / "trial.jsonl"
    task = (path, "coarse", open_room().name,
            [("h4", "fixed", {"stride": 4}), ("h4", "adaptive", {"stride": 4, "span_factor": 3.})], (7, 19))
    first = run_fixture(task)
    assert len(first) == 2
    assert first[1]["reused_from"] == first[0]["job_id"]
    with path.open("ab") as stream:
        stream.write(b'{"truncated"')
    assert run_fixture(task) == first
    assert recover_records(path) == [json.loads(line) for line in path.read_text().splitlines()]


def test_targeted_freeze_protects_coverage_and_uses_paired_pareto():
    from scripts.finalize_ground_mission3b import decision

    delta = {"lost": [], "gained": [], "quality_delta": {
        "distance": {"path_length_m": 0.0}, "rotation": {"rotation_rad": 0.0}},
        "resource_delta": {"graph_cpu_s": -.02, "retained_graph_bytes": -128}}
    assert decision(delta, safe=True, historical_loss=False, repaired=False)
    assert not decision(delta | {"lost": ["corridor"]}, safe=True, historical_loss=False, repaired=True)
    assert not decision(delta, safe=True, historical_loss=True, repaired=True)
    assert not decision(delta, safe=False, historical_loss=False, repaired=True)
    delta["quality_delta"]["distance"]["path_length_m"] = .03
    assert not decision(delta, safe=True, historical_loss=False, repaired=False)
    assert decision(delta, safe=True, historical_loss=False, repaired=True)
