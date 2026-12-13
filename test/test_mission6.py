"""Focused safety, route and atomic maintenance regressions."""

from dataclasses import replace

import numpy as np
import pytest

from m4_planning_core import incremental_multimodal
from m4_planning_core.airspace import Airspace, VoxelOccupancy
from m4_planning_core.flight_calibration import estimate_flight_volume
from m4_planning_core.graph import MovementType
from m4_planning_core.multimodal_heading import Publisher, TransitionPolicy
from scripts.benchmark_mission6 import Components, evaluate, fixtures, maintainer, recipes, replay, verify_ids


def test_bridge_exposes_safe_transition_and_preserves_native_ground():
    env=fixtures()["flight_assisted_development"]
    world=env.observed_world()
    gp,fp,_=recipes()
    comp=Components(env,world,gp,fp)
    policy=TransitionPolicy()
    result,g,f,_,_=comp.full("h4","local_lattice",43,policy,Publisher(),0)
    assert any(m.movement is MovementType.TAKEOFF for m in result.motions)
    assert any(m.movement is MovementType.LAND for m in result.motions)
    assert not comp.audit(result,g,f,policy)
    queries,errors=evaluate(comp,result,g,f)
    assert not errors and not queries[0]["ground_only"]["reachable"]
    assert queries[0]["outcome"] == "reached_alternate_mode"
    assert queries[1]["shortest"]["reachable"] and not queries[1]["ground_only"]["reachable"]
    bad=replace(result,motions=tuple(e for e in result.motions if e.movement is not MovementType.LAND))
    assert comp.audit(bad,g,f,policy)


def test_vertical_transition_direction_limits_and_unknown_column():
    env=fixtures()["flight_assisted_development"]
    gp,fp,_=recipes()
    default=env.config
    env=replace(env,config=replace(default,land=replace(default.land,min_staging_height_m=1.1)))
    comp=Components(env,env.observed_world(),gp,fp)
    policy=TransitionPolicy()
    graph,g,f,_,_=comp.full("h4","local_lattice",43,policy,Publisher(),0)
    assert any(p.takeoff.valid for p in graph.pads)
    assert all(not p.land.valid for p in graph.pads)
    assert not comp.audit(graph,g,f,policy)
    p=next(p for p in graph.pads if p.takeoff.valid)
    world=comp.world
    grid=world.airspace.geometry
    occ=world.airspace.occupancy.copy()
    occ[grid.xyz_to_voxel((*p.fly[:2],.375))]=VoxelOccupancy.UNKNOWN
    world=replace(world,airspace=Airspace(grid,occ))
    comp=Components(env,world,gp,fp)
    graph,g,f,_,_=comp.full("h4","local_lattice",43,policy,Publisher(),0)
    blocked=next(q for q in graph.pads if q.fly==p.fly)
    assert not blocked.takeoff.valid and not blocked.land.valid
    assert not comp.audit(graph,g,f,policy)


@pytest.mark.parametrize("method", ["halton_radius", "uniform_backfill"])
def test_noop_failure_and_incremental_mask_match_fresh_build(monkeypatch, method):
    gp,fp,_=recipes()
    env,new,*_=replay()
    inputs=env.observed_world(),new.observed_world()
    inc=maintainer("h4",method,43,TransitionPolicy(),gp,fp,env)
    args=(env.config.walk,env.config.fly_clearance_m,env.config.takeoff,env.config.land)
    first=inc.update(inputs[0],*args,map_revision=0)
    second=inc.update(inputs[1],*args,map_revision=1)
    assert second.flight.config.accepted_target>first.flight.config.accepted_target
    assert second.flight.config.radius_m != first.flight.config.radius_m
    assert second.work["reused_safety"]>0
    fresh=estimate_flight_volume(inputs[1],args[1])
    assert np.array_equal(fresh.valid_xyz,second.context[0].valid_xyz)
    comp=Components(new,inputs[1],gp,fp)
    expect=comp.full("h4",method,43,TransitionPolicy(),Publisher(),0)[0]
    assert expect==second.graph
    verify_ids(first.revision,second.revision,(max(first.revision.states),max(first.revision.edges)))
    same=inc.update(inputs[1],*args,map_revision=2)
    assert same.work["noop"] and same.revision.number==second.revision.number
    with pytest.raises(ValueError,match="fixed ground frame"):
        inc.update(replace(inputs[1],airspace=None,frame_id="different"),*args,map_revision=3)
    assert inc.snapshot is None
    def publication_failure(*args, **kwargs):
        raise RuntimeError("test failure after staging")

    with monkeypatch.context() as patch:
        patch.setattr(incremental_multimodal, "compose", publication_failure)
        with pytest.raises(RuntimeError, match="test failure after staging"):
            inc.update(inputs[0],*args,map_revision=4)
    assert inc.snapshot is None
    restored=inc.update(inputs[1],*args,map_revision=5)
    assert restored.revision.map_revision==5
    assert restored.revision.states==same.revision.states
    assert restored.revision.edges==same.revision.edges
