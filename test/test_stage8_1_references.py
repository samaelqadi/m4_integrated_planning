"""Small reference checks for the position-only PRM implementations."""

from dataclasses import replace
from itertools import combinations
import math
import os
import site

import numpy as np
import pytest
from scipy.spatial import cKDTree
from scipy.stats import qmc

from m4_planning_core.analytic_geometry import check_point
from m4_planning_core.graph import DirectedGraph, Node, NodeMode
from m4_planning_core.prm import PrmMethod, _candidates, _walk_arcs, build_prm_graph
from m4_planning_core.stage5_fixtures import prm_config
from scripts.audit_stage5_prm import audit_prm
from scripts.benchmark_stage6 import scenarios
from scripts.benchmark_stage6_analysis import attachments, evaluate, probe_points, queries


def test_boundary_ties_and_xyz_distance():
    points = [(0., 0., 0.), (1., 0., 0.), (-1., 0., 0.), (0., 0., np.nextafter(1., np.inf))]
    nodes = tuple(Node(i, *point, NodeMode.WALK) for i, point in enumerate(points))
    for radius in (np.nextafter(1., 0.), 1., np.nextafter(1., np.inf)):
        brute = {(a, b) for a, b in combinations(range(len(points)), 2)
                 if math.dist(points[a], points[b]) <= radius}
        assert cKDTree(points).query_pairs(radius) == brute
        actual = {(a.id, b.id) for a, b in _walk_arcs(nodes, radius, None)}
        assert actual == brute | {(b, a) for a, b in brute}
    assert [(a.id, b.id) for a, b in _walk_arcs(nodes, 1., 1)] == [(0, 1), (1, 0), (2, 0)]


def test_halton_radical_inverse_and_scrambled_stratification():
    plain = qmc.Halton(d=2, scramble=False).random(4)
    np.testing.assert_allclose(plain, [[0, 0], [.5, 1/3], [.25, 2/3], [.75, 1/9]])
    def samples(n, seed):
        return np.array(list(_candidates(PrmMethod.HALTON, n, np.random.SeedSequence(seed),
                                         (-3, 4), (5, 7))))
    points = samples(9, 7)
    assert (points >= (-3, 4)).all() and (points < (5, 7)).all()
    np.testing.assert_array_equal(points, samples(18, 7)[:9])
    assert not np.array_equal(points, samples(9, 8))
    unit = (points - (-3, 4)) / (8, 3)
    assert sorted(np.floor(unit[:8, 0] * 8)) == list(range(8))
    assert sorted(np.floor(unit[:, 1] * 9)) == list(range(9))


@pytest.fixture(params=["empty", "ground_only", "narrow_corridor"])
def trial(request):
    case = next(c for c in scenarios() if c.name == request.param)
    case = replace(case, air=None)
    return case, case.to_world()


@pytest.mark.parametrize("method", list(PrmMethod))
@pytest.mark.parametrize("k", [None, 4])
def test_reference_candidates_and_accepted_counts(trial, method, k):
    case, world = trial
    cfg = replace(prm_config(case, walk_attempts=40, fly_attempts=0),
                  walk_neighbor_radius_m=1.1, walk_max_candidate_neighbors=k)
    build = build_prm_graph(world, cfg, method)
    oracle = {s.xy_m for s in build.walk_samples
              if check_point(case.ground.space, s.xy_m, cfg.walk.footprint_radius_m).valid}
    assert len(build.walk_samples) == 40
    assert oracle == {(n.x_m, n.y_m) for n in build.graph.nodes.values()}
    nodes = list(build.graph.nodes.values())
    points = [(n.x_m, n.y_m, n.z_m) for n in nodes]
    tree = cKDTree(np.array(points).reshape(-1, 3))
    expected = set()
    for i, point in enumerate(points):
        nearest = sorted((math.dist(point, points[j]), nodes[j].id)
                         for j in tree.query_ball_point(point, 1.1) if j != i)
        expected.update((nodes[i].id, target) for _, target in nearest[:k])
    assert expected == {(m.source_id, m.target_id) for m in build.walk_motions}
    assert len(expected) == len(build.walk_motions)
    audit = audit_prm(case, build)
    assert audit["passed"] and not audit["false_accepts"]


def test_networkx_directed_reference(trial):
    if directory := os.environ.get("M4_REFERENCE_DEPS"):
        site.addsitedir(directory)
    nx = pytest.importorskip("networkx")
    case, world = trial
    cfg = replace(prm_config(case, walk_attempts=48, fly_attempts=0),
                  walk_neighbor_radius_m=1.1, walk_max_candidate_neighbors=4)
    build = build_prm_graph(world, cfg, PrmMethod.HALTON)
    graph = build.graph
    ref = nx.MultiDiGraph()
    ref.add_nodes_from(graph.nodes)
    ref.add_edges_from((e.source_id, e.target_id, e.id) for e in graph.edges.values())
    assert ref.is_directed() and ref.number_of_edges() == len(graph.edges)
    for node in graph.nodes:
        assert {key for _, _, key in ref.out_edges(node, keys=True)} == graph.out_edges[node]
        assert {key for _, _, key in ref.in_edges(node, keys=True)} == graph.in_edges[node]
        assert ref.out_degree(node) == len(graph.out_edges[node])
        assert ref.in_degree(node) == len(graph.in_edges[node])
    points = probe_points(case)
    anchors = queries(case, points)
    results = evaluate(case, world, build, points, anchors)
    assert results["weak_components"] == nx.number_weakly_connected_components(ref)
    assert results["strong_components"] == nx.number_strongly_connected_components(ref)
    assert results["isolated_nodes"] == nx.number_of_isolates(ref)
    for name, start, goal, start_mode, goal_mode, _ in anchors:
        connected = ref.copy()
        connected.add_nodes_from(("start", "goal"))
        connected.add_edges_from(("start", node) for node, _ in attachments(case, world, build, start, start_mode, True))
        connected.add_edges_from((node, "goal") for node, _ in attachments(case, world, build, goal, goal_mode, False))
        assert nx.has_path(connected, "start", "goal") == (results["queries"][name]["walk_length_m"] is not None)


def test_prm_audit_rejects_duplicate_published_walk_arc():
    case = next(c for c in scenarios() if c.name == "empty")
    world = case.ground.to_world()
    case = replace(case, air=None)
    build = build_prm_graph(world, prm_config(case, walk_attempts=40, fly_attempts=0), PrmMethod.UNIFORM)
    edges = list(build.graph.edges.values())
    duplicate = replace(edges[0], id=max(build.graph.edges) + 1)
    graph = DirectedGraph.from_records(build.graph.nodes.values(), [*edges, duplicate])
    assert not audit_prm(case, replace(build, graph=graph))["passed"]



def test_pythonrobotics_roadmap_only(monkeypatch):
    if directory := os.environ.get("M4_REFERENCE_DEPS"):
        site.addsitedir(directory)
    ref = pytest.importorskip("probabilistic_road_map")
    monkeypatch.setattr(ref, "MAX_EDGE_LEN", 1.1)
    monkeypatch.setattr(ref, "N_KNN", 4)
    case = replace(next(c for c in scenarios() if c.name == "empty"), air=None)
    world = case.to_world()
    cfg = replace(prm_config(case, walk_attempts=40, fly_attempts=0),
                  walk_neighbor_radius_m=1.1, walk_max_candidate_neighbors=4)
    build = build_prm_graph(world, cfg, PrmMethod.HALTON)
    nodes = list(build.graph.nodes.values())
    xy = [(n.x_m, n.y_m) for n in nodes]
    links = ref.generate_road_map(*zip(*xy), cfg.walk.footprint_radius_m, cKDTree([(-10, -10)]))
    expected = {(nodes[i].id, nodes[j].id) for i, neighbors in enumerate(links) for j in neighbors}
    assert expected == {(e.source_id, e.target_id) for e in build.graph.edges.values()}
    assert 0 < len(expected) <= 4 * len(nodes)

    # Their K counts successful neighbors, so a blocked nearest target frees a slot.
    monkeypatch.setattr(ref, "N_KNN", 1)
    blocked = ref.generate_road_map([1, 2, 1], [1, 1, 2.05], 0.1, cKDTree([(1.5, 1)]))
    assert blocked[0] == [2]



def test_ompl_grows_and_extracts_open_room_roadmap():
    from m4_planning_core.analytic_geometry import check_segment

    if directory := os.environ.get("M4_REFERENCE_DEPS"):
        site.addsitedir(directory)
    ob = pytest.importorskip("ompl.base")
    og = pytest.importorskip("ompl.geometric")
    case = next(c for c in scenarios() if c.name == "empty")
    geometry = case.ground.space
    radius = case.config.walk.footprint_radius_m
    space = ob.RealVectorStateSpace(2)
    bounds = ob.RealVectorBounds(2)
    bounds.setLow(radius)
    bounds.setHigh(4 - radius)
    space.setBounds(bounds)
    si = ob.SpaceInformation(space)
    si.setStateValidityChecker(lambda s: check_point(geometry, (s[0], s[1]), radius).valid)
    si.setup()
    planner = og.PRM(si)
    planner.setProblemDefinition(ob.ProblemDefinition(si))
    planner.setup()
    planner.growRoadmap(0.02)
    contents = ob.PlannerData(si)
    planner.getPlannerData(contents)
    points = [tuple(contents.getVertex(i).getState()[j] for j in range(2))
              for i in range(contents.numVertices())]
    arcs = {(i, j) for i in range(len(points)) for j in contents.getEdges(i)}
    assert len(points) > 1 and arcs and len(arcs) == contents.numEdges()
    assert all(check_point(geometry, point, radius).valid for point in points)
    assert all(i != j and check_segment(geometry, points[i], points[j], radius).valid for i, j in arcs)
    print(f"OMPL PlannerData: {len(points)} vertices, {len(arcs)} arcs")
