"""Tests for the Mission 1 repository baseline and audit adapter."""

from dataclasses import replace

from m4_planning_core.graph import DirectedGraph, MovementType
from m4_planning_core.multimodal import _edge, build_multimodal_graph
from scripts.mission1_baseline import audit_position_graph, coverage_rows, repository_cases


def test_matrix_has_repository_hazards_and_future_algorithm_gaps():
    cases = repository_cases()
    rows = {row["environment"]: row for row in coverage_rows(cases)}
    assert rows["thin_wall"]["ground_grid"] == "available"
    assert rows["unknown_ground"]["heading_lattice_h4"] == "available"
    assert rows["ramp"]["heading_lattice_h4"] == "oracle_gap"
    assert rows["ground_only"]["flight_lattice"] == "not_applicable"
    assert rows["unknown_airspace"]["flight_lattice"] == "embedded"
    assert rows["overhead"]["heading_random_radius"] == "planned"
    assert rows["asymmetric_coarse"]["multimodal_halton"] == "available"
    assert rows["probe:unsupported_landing"]["takeoff_land_oracle"] == "probe"


def test_reference_detects_published_ground_arc_through_solid_wall():
    case = replace(repository_cases()["solid_wall"], air=None, asymmetric_walk_xyz=None)
    build = build_multimodal_graph(case.to_world(), case.config)
    source = min(build.graph.nodes.values(), key=lambda n: n.x_m)
    target = max(build.graph.nodes.values(), key=lambda n: n.x_m)
    forged = _edge(max(build.graph.edges, default=-1) + 1, source, target, MovementType.WALK)
    graph = DirectedGraph.from_records(build.graph.nodes.values(), (*build.graph.edges.values(), forged))
    assert not audit_position_graph(case, replace(build, graph=graph))["passed"]
