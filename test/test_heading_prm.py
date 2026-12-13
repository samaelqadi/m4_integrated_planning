"""Focused tests for physical policies, sampled heading topology and the independent audit."""

from collections import Counter
from dataclasses import replace
import math

import pytest

from m4_planning_core import heading_prm, prm
from m4_planning_core.graph import NodeMode
from m4_planning_core.heading_lattice import HeadingMotion, heading_attachments
from m4_planning_core.heading_reference import audit_attachment, audit_heading_prm
from m4_planning_core.heading_validation import HeadingGroundState
from m4_planning_core.mission1_environments import environments
from m4_planning_core.world import Occupancy
from scripts import benchmark_mission1


@pytest.fixture(scope="module")
def development():
    return {e.family: e for e in environments(splits=("development",))
            if e.family in ("open_room", "solid_wall", "partial_room")}


def settings(env, **kwargs):
    config = env.config
    return replace(prm.PrmBuildConfig(
        walk=config.walk, walk_attempts=24, fly_attempts=0, walk_neighbor_radius_m=.8,
        fly_neighbor_radius_m=config.fly_neighbor_radius_m, fly_clearance_m=config.fly_clearance_m,
        staging_height_m=config.staging_height_m, takeoff=config.takeoff, land=config.land, seed=7,
    ), **kwargs)


def inject_samples(monkeypatch, positions):
    def sample(world, config, method):
        return prm.sample_walk_to_target(world, config.walk, method, config.seed,
                                         target=len(positions), attempt_cap=len(positions),
                                         candidates=iter(positions))
    monkeypatch.setattr(prm, "sample_prm_walk", sample)
    monkeypatch.setattr(heading_prm, "sample_prm_walk", sample)


def xy(pose):
    return pose.x_m, pose.y_m


@pytest.mark.parametrize("method", list(prm.PrmMethod))
@pytest.mark.parametrize("policy", ["radius", "knn", "backfill"])
def test_policies_share_deterministic_physical_samples_and_counts(development, method, policy):
    env = development["open_room"]
    world = env.observed_world()
    config = settings(env, walk_attempts=30, walk_target_positions=14,
                      walk_backfill=policy == "backfill", walk_candidate_check_budget=3,
                      walk_max_candidate_neighbors=None if policy == "radius" else 2)
    build = heading_prm.build_heading_prm(world, config, method)
    position_only = prm.build_prm_graph(world, config, method)
    assert build == heading_prm.build_heading_prm(world, config, method)
    assert {xy(p) for p in build.positions} == {xy(p) for p in position_only.graph.nodes.values()}
    assert build.physical_positions == 14
    assert build.sampling_attempts == len(position_only.walk_samples) <= 30
    assert build.walk_motions == position_only.walk_motions
    assert max(Counter(m.source_id for m in build.walk_motions).values()) <= (2 if policy == "knn" else 3)
    if policy != "radius":
        assert max(Counter(m.source_id for m in build.walk_motions if m.valid).values()) <= 2
    assert not audit_heading_prm(env, world, build)


def test_sample_target_stops_at_hard_attempt_cap(development):
    env = development["open_room"]
    config = settings(env, walk_attempts=3, walk_target_positions=20, walk_candidate_check_budget=0)
    build = heading_prm.build_heading_prm(env.observed_world(), config, prm.PrmMethod.HALTON)
    assert build.sampling_attempts == 3
    assert 0 < build.physical_positions <= 3
    assert len(build.states) == build.physical_positions
    assert not build.walk_motions and all(not edges for edges in build.outgoing.values())


@pytest.mark.parametrize("budget,backfill,expected", [
    (None, False, [(1, False)]),
    (1, True, [(1, False)]),
    (2, True, [(1, False), (2, True)]),
    (None, True, [(1, False), (2, True)]),
])
def test_blocked_nearest_only_backfills_when_policy_and_budget_allow(
        development, monkeypatch, budget, backfill, expected):
    env = development["solid_wall"]
    inject_samples(monkeypatch, [(1.65, 1.0), (2.30, 1.0), (1.65, 1.72), (1.45, 1.77)])
    config = settings(env, walk_max_candidate_neighbors=1, walk_backfill=backfill,
                      walk_candidate_check_budget=budget)
    world = env.observed_world()
    build = heading_prm.build_heading_prm(world, config, prm.PrmMethod.HALTON)
    assert [(m.target_id, m.valid) for m in build.walk_motions if m.source_id == 0] == expected
    assert prm.build_prm_graph(world, config, prm.PrmMethod.HALTON).walk_motions == build.walk_motions
    assert not audit_heading_prm(env, world, build)


def test_backfill_stops_at_physical_radius(development, monkeypatch):
    env = development["solid_wall"]
    inject_samples(monkeypatch, [(1.65, 1.), (2.30, 1.), (1.65, 1.72)])
    world = env.observed_world()
    config = settings(env, walk_max_candidate_neighbors=1, walk_backfill=True, walk_neighbor_radius_m=.7)
    build = heading_prm.build_heading_prm(world, config, prm.PrmMethod.UNIFORM)
    assert [(m.target_id, m.valid) for m in build.walk_motions if m.source_id == 0] == [(1, False)]


def test_capped_knn_forward_edges_do_not_imply_reverse_connections(development, monkeypatch):
    env = development["open_room"]
    inject_samples(monkeypatch, [(.5, .5), (1., .5), (1.5, .5)])
    world = env.observed_world()
    config = settings(env, walk_max_candidate_neighbors=1)
    build = heading_prm.build_heading_prm(world, config, prm.PrmMethod.UNIFORM)
    forward = {(xy(build.states[source]), xy(build.states[edge.target_id]))
               for source, edges in build.outgoing.items() for edge in edges if edge.motion is HeadingMotion.FORWARD}
    assert forward == {((.5, .5), (1., .5)), ((1., .5), (.5, .5)), ((1.5, .5), (1., .5))}
    assert not audit_heading_prm(env, world, build)


def test_heading_states_use_exact_directed_bearings_and_deduplicate(development, monkeypatch):
    env = development["open_room"]
    positions = [(.5, .5), (1., .5), (1.5, .5), (1.85, .725)]
    inject_samples(monkeypatch, positions)
    world = env.observed_world()
    build = heading_prm.build_heading_prm(world, settings(env, walk_neighbor_radius_m=1.05), prm.PrmMethod.UNIFORM)
    outgoing = build.outgoing
    assert len(set(build.states.values())) == len(build.states)
    east_id = next(i for i, p in build.states.items() if xy(p) == positions[0] and p.yaw_rad == 0)
    assert sum(e.motion is HeadingMotion.FORWARD for e in outgoing[east_id]) == 2
    for i, edges in outgoing.items():
        source = build.states[i]
        for edge in edges:
            target = build.states[edge.target_id]
            if edge.motion is HeadingMotion.FORWARD:
                bearing = math.atan2(target.y_m - source.y_m, target.x_m - source.x_m)
                assert source.yaw_rad == target.yaw_rad == (-math.pi if bearing == math.pi else bearing)
            else:
                assert xy(source) == xy(target) and edge.length_m == 0
    assert not audit_heading_prm(env, world, build)
    pose = HeadingGroundState(.55, .575, 0, .35)
    for outgoing in (True, False):
        links = heading_attachments(world, build, pose, outgoing=outgoing, max_distance_m=.8)
        assert links and any(link.steps for link in links)
        assert all(audit_attachment(env, world, build, pose, link, outgoing=outgoing,
                                    max_distance_m=.8) is None for link in links)


def test_rotation_ring_preserves_close_bearings_without_dense_edges(development, monkeypatch):
    env = development["open_room"]
    center = (2., 1.5)
    # Keep two distinct nearly west-facing bearings on the two sides of the wrap.
    positions = [center, (1.5, 1.5 - 1e-12), (1.5, 1.5 + 1e-12),
                 (2., 1.), (2., 2.), (2.5, 1.5)]
    inject_samples(monkeypatch, positions)
    world = env.observed_world()
    build = heading_prm.build_heading_prm(world, settings(env, walk_neighbor_radius_m=.51), prm.PrmMethod.HALTON)
    center_ids = [i for i, pose in build.states.items() if xy(pose) == center]
    assert len(center_ids) == 8
    for i in center_ids:
        assert sum(e.motion is HeadingMotion.ROTATE for e in build.outgoing[i]) == 2
    assert any(0 < abs(e.turn_rad) < 1e-9 for i in center_ids for e in build.outgoing[i])
    assert not audit_heading_prm(env, world, build)


@pytest.mark.parametrize("family,positions", [
    ("solid_wall", [(1.65, 1.), (2.30, 1.)]),
    ("partial_room", [(1.30, 1.5), (2.70, 1.5)]),
])
def test_unsafe_motion_is_rejected_and_independent_audit_detects_forgery(
        development, monkeypatch, family, positions):
    env = development[family]
    inject_samples(monkeypatch, positions)
    config = settings(env, walk_neighbor_radius_m=1.6)
    world = env.observed_world()
    build = heading_prm.build_heading_prm(world, config, prm.PrmMethod.UNIFORM)
    assert build.physical_positions == 2
    assert len(build.walk_motions) == 2 and not any(m.valid for m in build.walk_motions)
    assert not audit_heading_prm(env, world, build)

    clear_env = development["open_room"]
    forged = heading_prm.build_heading_prm(clear_env.observed_world(), config, prm.PrmMethod.UNIFORM)
    assert any(r["category"] == ("physical" if family == "solid_wall" else "observation")
               for r in audit_heading_prm(env, world, forged))
    occupancy = world.occupancy.copy() if family == "partial_room" else clear_env.observed_world().occupancy.copy()
    if family == "solid_wall":
        occupancy[world.geometry.xy_to_cell(2., 1.)] = Occupancy.OCCUPIED
    masked = replace(clear_env.observed_world(), occupancy=occupancy)
    assert any(r["category"] == "raster" for r in audit_heading_prm(clear_env, masked, forged))


@pytest.mark.parametrize("bad_record", ["nonfinite_yaw", "wrong_mode", "nonfinite_edge", "missing_target"])
def test_malformed_graph_is_rejected_before_route_search(development, monkeypatch, bad_record):
    env = development["open_room"]
    world = env.observed_world()
    build = heading_prm.build_heading_prm(world, settings(env), prm.PrmMethod.HALTON)
    node = next(i for i, edges in build.outgoing.items() if edges)
    if bad_record in ("nonfinite_yaw", "wrong_mode"):
        pose = replace(build.states[node])
        key, value = ("yaw_rad", math.nan) if bad_record == "nonfinite_yaw" else ("mode", NodeMode.FLY)
        object.__setattr__(pose, key, value)
        build = replace(build, states=build.states | {node: pose})
    else:
        edge, *remaining = build.outgoing[node]
        edge = replace(edge, length_m=math.inf) if bad_record == "nonfinite_edge" else replace(edge, target_id=-1)
        build = replace(build, outgoing=build.outgoing | {node: (edge, *remaining)})
    monkeypatch.setattr(benchmark_mission1, "build_heading_prm", lambda *args: build)
    trial = benchmark_mission1.run_trial(env, "heading_halton_radius")
    assert not trial["passed"] and not trial["queries"][0]["reachable"]
    assert any(f["category"] == "structure" for f in trial["findings"])
