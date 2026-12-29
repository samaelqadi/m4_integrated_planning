"""Development truth checks and focused external references for Mission 1."""

from dataclasses import replace
import math
import os
import site

import numpy as np
import pytest
from scipy.spatial import cKDTree

from m4_planning_core.analytic_geometry import check_point, check_segment
from m4_planning_core.graph import MovementType
from m4_planning_core.mission1_environments import environments, region
from m4_planning_core.mission1_oracle import reference_motion, witness_verdict
from m4_planning_core.prm_calibration import original_radius, target_accepted_nodes
from scripts.benchmark_mission1 import EXPECTED_WITNESS, _build, planning_rows, run_trial


def by_name(name):
    return next(e for e in environments() if e.name == name)


def external(name):
    if directory := os.environ.get("M4_REFERENCE_DEPS"):
        site.addsitedir(directory)
    return pytest.importorskip(name)


def test_development_witnesses_and_held_out_matrix_are_separate():
    fixtures = list(environments())
    assert len({e.name for e in fixtures}) == len(fixtures)
    for e in fixtures:
        if e.split != "development":
            continue
        for q in e.queries:
            verdict = witness_verdict(e, q)
            assert (verdict[0] if verdict else None) == EXPECTED_WITNESS[q.expected], (e.name, q.name, verdict)
    matrix = list(planning_rows(fixtures, {("open_room_held_out", "grid"): "tested"}))
    assert all(r["status"] in ("held_out","not_applicable") for r in matrix if r["split"]=="held_out")
    backfill = [r for r in matrix if r["algorithm"] == "heading_halton_backfill"]
    assert backfill and all(r["implementation"] == "implemented" for r in backfill)
    assert all(r["status"] == "held_out" for r in backfill if r["split"] == "held_out")


def test_hidden_truth_cannot_leak_into_ground_or_air_inputs():
    partial = by_name("partial_room_development")
    no_debris = replace(partial, ground_truth=replace(partial.ground_truth, obstacles=()))
    first, second = partial.observed_world(), no_debris.observed_world()
    np.testing.assert_array_equal(first.occupancy, second.occupancy)
    np.testing.assert_array_equal(first.elevation_m, second.elevation_m)
    air = by_name("unknown_air_development")
    box = region("hidden beam", (1.875,1,.5), (2.125,2,1))
    altered = replace(air, air_truth=replace(air.air_truth, obstacles=(box,)))
    np.testing.assert_array_equal(air.observed_world().airspace.occupancy, altered.observed_world().airspace.occupancy)
    states = [by_name(f"blocked_reopened_{i}_development").observed_world().occupancy for i in range(3)]
    assert not np.array_equal(states[0], states[1])
    np.testing.assert_array_equal(states[0], states[2])


@pytest.mark.parametrize("name", ["multiroom", "uneven_surface", "partial_room", "ramp_slope"])
def test_scipy_candidate_and_networkx_reference_across_new_families(name):
    nx = external("networkx")
    e = by_name(name + "_development")
    build, cfg = _build(e, e.observed_world(), "halton_knn", 7, {"walk_max_candidate_neighbors":4})
    nodes = list(build.graph.nodes.values())
    coords = np.array([(n.x_m,n.y_m,n.z_m) for n in nodes])
    tree = cKDTree(coords)
    pairs = {(i,j) for i, a in enumerate(coords)
             for _,j in sorted((math.dist(a,coords[j]),j) for j in tree.query_ball_point(a,.8)
                               if j != i)[:4]}
    assert pairs == {(m.source_id,m.target_id) for m in build.walk_motions}
    ref = nx.DiGraph()
    ref.add_nodes_from(build.graph.nodes)
    ref.add_edges_from((edge.source_id,edge.target_id) for edge in build.graph.edges.values())
    result = run_trial(e, "halton_knn", options={"walk_max_candidate_neighbors":4})
    assert result["passed"]
    assert nx.number_strongly_connected_components(ref) == result["strong_components"]
    assert nx.number_weakly_connected_components(ref) == result["weak_components"]
    assert nx.number_of_isolates(ref) == result["isolates"]


def test_shapely_checks_flat_wall_and_open_door_witnesses():
    external("shapely")
    from shapely.geometry import LineString, box
    for name in ("solid_wall_development", "doorway_above_development"):
        e = by_name(name)
        q = e.queries[0]
        ray = LineString([p[:2] for p in q.waypoints])
        distance = min(ray.distance(box(*r.box.lower,*r.box.upper)) for r in e.ground_truth.obstacles)
        assert (distance > e.config.walk.footprint_radius_m) == (witness_verdict(e,q) is None)


def test_pythonrobotics_reference_wall_backfill():
    ref = external("probabilistic_road_map")
    from unittest.mock import patch
    e = by_name("solid_wall_development")
    points = [(1.65,1.5), (2.35,1.5), (1.65,.7), (2.35,.6)]
    wall = e.ground_truth.obstacles[0].box
    obstacle_tree = cKDTree([(x,y) for x in np.linspace(wall.lower[0],wall.upper[0],5)
                             for y in np.linspace(wall.lower[1],wall.upper[1],121)])
    expected = [[j for _,j in sorted((math.dist(a,b),j) for j,b in enumerate(points)
                 if i!=j and math.dist(a,b)<1.1 and check_segment(
                     e.ground_truth,a,b,e.config.walk.footprint_radius_m).valid)[:1]] for i,a in enumerate(points)]
    with patch.object(ref,"N_KNN",1), patch.object(ref,"MAX_EDGE_LEN",1.1):
        assert ref.generate_road_map(*zip(*points),e.config.walk.footprint_radius_m,obstacle_tree)==expected
    assert expected[0] == [2]


def test_ompl_reference_wall_no_exported_crossing():
    ob, og = external("ompl.base"), external("ompl.geometric")
    e = by_name("solid_wall_development")
    space = ob.RealVectorStateSpace(2)
    bounds = ob.RealVectorBounds(2)
    for i,(lo,hi) in enumerate(zip(e.ground_truth.bounds.lower,e.ground_truth.bounds.upper)):
        bounds.setLow(i,lo)
        bounds.setHigh(i,hi)
    space.setBounds(bounds)
    si = ob.SpaceInformation(space)
    radius = e.config.walk.footprint_radius_m
    si.setStateValidityCheckingResolution(.005)
    si.setStateValidityChecker(lambda p: check_point(e.ground_truth,(p[0],p[1]),radius).valid)
    si.setup()
    planner = og.PRM(si)
    planner.setProblemDefinition(ob.ProblemDefinition(si))
    planner.setup()
    for _ in range(3):
        planner.growRoadmap(.12)
        data = ob.PlannerData(si)
        planner.getPlannerData(data)
        if data.numEdges():
            break
    xy = [tuple(data.getVertex(i).getState()[j] for j in range(2)) for i in range(data.numVertices())]
    edges = [(i,j) for i in range(len(xy)) for j in data.getEdges(i)]
    assert edges and all(check_segment(e.ground_truth,xy[i],xy[j],radius).valid for i,j in edges)
    print(f"Mission 1 OMPL wall: {len(xy)} vertices, {len(edges)} directed adjacency records")


def test_calibration_equations_and_boundary_assumptions():
    from m4_planning_core.mission1_parameters import flight_sample_target, flight_radius

    assert target_accepted_nodes(4, .5) == 16
    assert flight_sample_target(8, .5) == 64
    for dimension, sparse_width in ((2,.125),(3,.0625)):
        n, target = 256, 12
        radius = (original_radius(n,1,target,max_radius_m=1).radius_m if dimension==2 else
                  flight_radius(1,n,target))
        dense = np.random.default_rng(7).random((n,dimension))
        narrow = dense.copy()
        narrow[:,-1] *= sparse_width
        efficiencies = []
        for points, volume in ((dense,1),(narrow,sparse_width)):
            r = (original_radius(n,volume,target,max_radius_m=1).radius_m if dimension==2 else
                 flight_radius(volume,n,target))
            count = 2*len(cKDTree(points).query_pairs(r))/n
            efficiencies.append(count)
        assert radius > 0 and efficiencies[1] < efficiencies[0] < target
