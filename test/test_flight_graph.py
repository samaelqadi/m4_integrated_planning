"""Mission 4 flight variant, observed-space and 3D calibration regressions."""

from dataclasses import replace
import math

import pytest

from m4_planning_core import flight_graph
from m4_planning_core.airspace import Airspace, VoxelOccupancy
from m4_planning_core.flight_calibration import adaptive_flight_parameters, estimate_flight_volume, fit_flight_shape
from m4_planning_core.flight_graph import FlightConfig, FlightMethod, build_flight_graph, flight_pose_key
from m4_planning_core.flight_reference import FlightReference, audit_flight
from m4_planning_core.graph import DirectedGraph, NodeMode
from m4_planning_core.mission1_environments import environments
from m4_planning_core.mission1_parameters import flight_radius
from scripts.benchmark_mission4 import assess, cases


@pytest.fixture(scope="module")
def panel():
    return {e.family:e for e in cases()}


@pytest.mark.parametrize("method", list(FlightMethod))
def test_unknown_band_is_never_a_route_and_generation_is_deterministic(panel, method):
    env = panel["unknown_air"]
    world = env.observed_world()
    query = env.queries[0]
    options = {"endpoints": (query.waypoints[0], query.waypoints[-1])} if method is FlightMethod.DIRECT else {}
    config = FlightConfig(.15, attempts=50, accepted_target=24)
    a = build_flight_graph(world, config, method, **options)
    b = build_flight_graph(world, config, method, **options)
    assert (a.graph, a.samples, a.motions) == (b.graph, b.samples, b.motions)
    result = assess(env, a, query, FlightReference(env, world, .15))
    assert not result["findings"] and not result["route"]["reachable"]
    assert all(flight_pose_key(node)[-1] is NodeMode.FLY for node in a.graph.nodes.values())
    assert a.snapshot(graph_revision=1).to_graph() == a.graph


def test_lattice_bypasses_a_blocked_direct_path_without_extra_shortcut(panel):
    env = panel["overhead_obstacle"]
    world = env.observed_world()
    query = env.queries[0]
    config = FlightConfig(.15, radius_m=.9)
    endpoints = query.waypoints[0], query.waypoints[-1]
    reference = FlightReference(env, world, .15)
    direct = build_flight_graph(world,config,FlightMethod.DIRECT,endpoints=endpoints)
    lattice = build_flight_graph(world,config,FlightMethod.LATTICE)
    d, l = (assess(env,b,query,reference) for b in (direct,lattice))
    assert not d["findings"] and not l["findings"]
    assert not d["route"]["reachable"] and l["route"]["reachable"]
    assert l["route"]["path_length_m"] > math.dist(*endpoints)
    assert l["route"]["actions"] > 1


def test_no_ground_clearance_fallback_when_airspace_absent():
    env = next(e for e in environments(splits=("development",)) if e.family == "open_room")
    world = env.observed_world()
    for method in FlightMethod:
        opts = {"endpoints": ((.5,.5,.5),(2.,.5,.5))} if method is FlightMethod.DIRECT else {}
        result = build_flight_graph(world,FlightConfig(.15),method,**opts)
        assert result.graph == DirectedGraph.from_records((),())


def test_backfill_checks_past_the_blocked_nearest_neighbor(monkeypatch,panel):
    env=panel["open_air"]
    world=env.observed_world()
    occupancy=world.airspace.occupancy.copy()
    g=world.airspace.geometry
    occupancy[g.xyz_to_voxel((.80,.51,.63))]=VoxelOccupancy.OCCUPIED
    world=replace(world,airspace=Airspace(g,occupancy))
    points=((.5,.5,.625),(1.125,.5,.625),(.5,1.25,.625))
    monkeypatch.setattr(flight_graph,"_candidates",lambda *args:iter(points))
    config=FlightConfig(.15,k=1,check_budget=2,radius_m=.9,attempts=3,accepted_target=3)
    for prefix in ("uniform","halton"):
        ordinary=build_flight_graph(world,config,prefix+"_knn")
        backfill=build_flight_graph(world,config,prefix+"_backfill")
        limited=build_flight_graph(world,replace(config,check_budget=1),prefix+"_backfill")
        assert [(m.target_id,m.check.valid) for m in ordinary.motions if m.source_id==0]==[(1,False)]
        assert [(m.target_id,m.check.valid) for m in backfill.motions if m.source_id==0]==[(1,False),(2,True)]
        assert limited.graph==ordinary.graph
        assert not audit_flight(backfill,FlightReference(env,world,.15))


def test_thin_volume_shape_corrects_sphere_degree_and_budget_reports_shortfall(panel):
    env=panel["ceiling_height"]
    volume=estimate_flight_volume(env.observed_world(),.15)
    shape=fit_flight_shape(volume)
    assert flight_radius(4*math.pi/3,2,1)==pytest.approx(1)
    plan=adaptive_flight_parameters(volume,shape,spacing_m=.5,target_degree=6,radius_cap_m=.6,attempt_cap=4)
    assert 0<volume.valid_m3<volume.sampled_m3
    assert plan["attempt_budget"]==4 and plan["modeled_shortfall_at_budget"]==1
    assert plan["shape_radius_m"] is None or plan["shape_radius_m"]<=.6

def test_verified_staging_pose_can_attach_to_flight_roadmap():
    from m4_planning_core.flight_graph import flight_query_links
    from m4_planning_core.graph import Node
    from m4_planning_core.multimodal import _staging_pairs

    env = next(e for e in environments(splits=("development",)) if e.family == "flight_assisted")
    world = env.observed_world()
    ground = Node(0,.625,1.5,0.,NodeMode.WALK)
    stage, = _staging_pairs(world,(ground,),env.config)
    assert stage.position.valid and stage.takeoff.valid and stage.land.valid
    build = build_flight_graph(world,FlightConfig(.15),FlightMethod.LATTICE)
    for outgoing in (True,False):
        links = flight_query_links(build,stage.xyz_m,outgoing=outgoing)
        assert any(check is None or check.valid for _,_,check in links)


def test_exact_roadmap_node_retains_other_in_range_attachments(panel):
    from m4_planning_core.flight_graph import flight_query_links
    from scripts.optimize_flight_mission5 import audit_query, links_and_route

    env = panel["open_air"]
    world = env.observed_world()
    graph = build_flight_graph(world, FlightConfig(.15), FlightMethod.LATTICE)
    source = next(iter(graph.graph.nodes.values()))
    pose = (source.x_m, source.y_m, source.z_m)
    for outgoing in (True, False):
        links = flight_query_links(graph, pose, outgoing=outgoing)
        assert (source.id, 0., None) in links
        assert any(verdict is not None and verdict.valid for _, _, verdict in links)
    query = replace(env.queries[0], waypoints=(pose, env.queries[0].waypoints[-1]))
    route, links, _, _ = links_and_route(graph, query)
    oracle = FlightReference(env, world, .15)
    assert not audit_query(graph, oracle, query, links, route)
    links[0] = ((source.id, 0., None),)
    assert audit_query(graph, oracle, query, links, route)


@pytest.mark.parametrize("budget", [None, math.inf, -1, True])
def test_backfill_check_budget_must_be_finite_integer(budget):
    with pytest.raises(ValueError, match="check_budget"):
        FlightConfig(.15, check_budget=budget)


def test_adaptive_lattice_adjusts_to_observed_thin_band(panel):
    from scripts.optimize_flight_mission5 import calibration_context, resolve

    env = panel["ceiling_height"]
    world = env.observed_world()
    flags = calibration_context(world, .15)
    empty = build_flight_graph(world, FlightConfig(.15, spacing_m=.8), FlightMethod.LATTICE)
    assert not empty.graph.nodes
    config, details = resolve(world, .15, FlightMethod.LATTICE, 7,
                              {"max_spacing":.8,"span_factor":2.,"ratio":1.5}, flags)
    assert config.spacing_m <= .8
    assert details["predicted_occupied_lattice_support"] > 0
    assert build_flight_graph(world, config, FlightMethod.LATTICE).graph.nodes
