"""Production Mapping-to-Cost integration through the approved profiles."""

from dataclasses import replace
import json
from pathlib import Path

import pytest

from m4_planning_core.generation import GraphGenerator, Profile, SamplingReport, TRANSITIONS, _ground_budget
from m4_planning_core.graph import MovementType, validate_graph
from m4_planning_core.graph_snapshot import GraphSnapshot
from m4_planning_core.heading_lattice import HeadingMotion
from m4_planning_core.multimodal_heading import Publisher
from scripts.benchmark_mission6 import Components, replay, verify_ids


def approved():
    return json.loads(Path("mission7_closure_package/final_profiles.json").read_text())


@pytest.mark.parametrize("profile",list(Profile))
def test_production_profile_matches_fresh_reference(profile):
    env=replay()[1]
    world=env.observed_world()
    recipes=approved()
    g=dict(recipes["profiles"][profile]["ground"])
    f=dict(recipes["profiles"][profile]["flight"])
    gn,fn=g.pop("algorithm"),f.pop("algorithm")
    ref=Components(env,world,{gn:g},{fn:f})
    graph,native_ground,native_flight,_,_=ref.full(gn,fn,43,TRANSITIONS,Publisher(),0)
    generator = (GraphGenerator("bridge",env.config,seed=43) if profile is Profile.DEFAULT else
                 GraphGenerator("bridge",env.config,profile=profile,seed=43))
    result=generator.update(world,map_revision=0)
    assert result.snapshot.algorithm==profile.value
    assert set(result.heading_revision.states.values())==set(graph.poses)
    assert {v[2] for v in result.heading_revision.edges.values()}==set(graph.motions)
    assert generator.current is result
    indexed=result.to_graph()
    validate_graph(indexed)
    for edge_id,(src,dst,motion) in result.heading_revision.edges.items():
        projected=indexed.edges[edge_id]
        assert projected.source_id==src and projected.target_id==dst
        assert edge_id in indexed.out_edges[src] and edge_id in indexed.in_edges[dst]
        if motion.movement is HeadingMotion.ROTATE:
            assert projected.movement_type is MovementType.WALK
            assert motion.turn_rad!=0 and projected.length_m==0
    assert any(edge.movement_type is MovementType.TAKEOFF for edge in indexed.edges.values())
    assert any(edge.movement_type is MovementType.LAND for edge in indexed.edges.values())
    if profile is Profile.VALIDATION_BASELINE:
        assert result.ground_sampling is result.flight_sampling is None
    else:
        g=result.ground_sampling
        f=result.flight_sampling
        assert g.accepted==native_ground.physical_positions and g.attempts==native_ground.sampling_attempts
        assert g.target==native_ground.settings.walk_target_positions
        assert g.attempt_budget==native_ground.settings.walk_attempts
        assert g.radius_m==native_ground.settings.walk_neighbor_radius_m
        assert f.accepted==len(native_flight.graph.nodes) and f.attempts==len(native_flight.samples)
        assert f.target==native_flight.config.accepted_target and f.attempt_budget==native_flight.config.attempts
        assert f.radius_m==native_flight.config.radius_m


def test_progressive_publication_noop_and_failed_frame(tmp_path):
    obscured,base,*_=replay()
    generator=GraphGenerator("bridge",base.config,seed=43)
    r0=generator.update(obscured.observed_world(),map_revision=10)
    world=base.observed_world()
    r1=generator.update(world,map_revision=11)
    assert r1.flight_sampling.target>r0.flight_sampling.target
    old,new=r0.heading_revision,r1.heading_revision
    verify_ids(old,new,(max(old.states),max(old.edges)))
    r2=generator.update(world,map_revision=12)
    assert r2.heading_revision.states is new.states and r2.heading_revision.edges is new.edges
    assert r2.snapshot.graph_revision==r1.snapshot.graph_revision and r2.snapshot.map_revision==12
    path=tmp_path/"bridge.json"
    r2.snapshot.save(path)
    assert GraphSnapshot.load(path)==r2.snapshot
    with pytest.raises(ValueError,match="map revision must increase"):
        generator.update(world,map_revision=12)
    assert generator.current is r2
    with pytest.raises(ValueError,match="airspace geometry changed"):
        generator.update(replace(world,airspace=None),map_revision=13)
    assert generator.current is None
    restored=generator.update(world,map_revision=14)
    assert restored.heading_revision.states==r2.heading_revision.states
    assert restored.heading_revision.edges==r2.heading_revision.edges


def test_attempt_ceiling_and_shortfall():
    assert _ground_budget(490,1)==384
    assert SamplingReport(490,384,384,384,1.3).shortfall==106


def test_ground_only_observation_returns_no_flight():
    env=replay()[1]
    result=GraphGenerator("floor",env.config).update(
        replace(env.observed_world(),airspace=None),map_revision=0)
    assert result.flight_sampling==SamplingReport(0,0,0,0,1.35)
    assert all(node.mode.value=="WALK" for node in result.snapshot.nodes)


def test_exhausted_attempts_are_reported_at_cost_boundary(monkeypatch):
    from m4_planning_core import generation

    env=replay()[1]
    # Exercise the exhausted-budget branch on a small observed map.
    monkeypatch.setattr(generation,"ATTEMPT_CEILING",1)
    result=GraphGenerator("bridge",env.config).update(env.observed_world(),map_revision=0)
    for report in (result.ground_sampling,result.flight_sampling):
        assert report.attempt_budget==report.attempts==1
        assert report.accepted<=1 and report.shortfall==report.target-report.accepted>0
