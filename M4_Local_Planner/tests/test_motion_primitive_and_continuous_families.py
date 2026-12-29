from __future__ import annotations

from dataclasses import replace
import math
from types import SimpleNamespace

import pytest

import local_planner.algorithms as algorithms
from local_planner.algorithms import LocalPlanner, continuous_sample_paths
from local_planner.contracts import (Box, Capabilities, GlobalEdgeTicket, Mode,
                                     Movement, ObservationEvidence, Pose)
from local_planner.providers import SimMotionControl


def _case(edge_id=1):
    source=Pose(.6,2.0,0.0,0.0,Mode.WALK)
    target=Pose(5.4,2.0,0.0,0.0,Mode.WALK)
    ticket=GlobalEdgeTicket("primitive-test","map",1,1,1,edge_id,1,1,2,
                            Movement.FORWARD,source,target)
    obstacle=Box((2.25,1.55,-.4),(2.75,2.45,1.5),"middle_blocker")
    evidence=ObservationEvidence(ticket.graph_id,ticket.frame_id,ticket.map_revision,
        1,1,0,(Box((0.0,0.0,-1.0),(6.0,4.0,2.0),"known_free"),),
        (obstacle,),(),(),(.01,.01,.01),.02)
    capabilities=Capabilities(provider_revision=1,modes=frozenset({Mode.WALK}),
        movement_types=frozenset({Movement.FORWARD,Movement.ROTATE}),
        max_speed_mps=((Mode.WALK,.95),),
        max_acceleration_mps2=((Mode.WALK,.70),),
        max_yaw_rate_radps=((Mode.WALK,.85),),
        max_slope_rad=((Mode.WALK,.22),),
        footprint_radius_m=((Mode.WALK,.16),),can_stop=True,can_rotate=True,
        can_hover=False,can_reverse=False,modified_trajectory_authorized=True)
    return ticket,evidence,capabilities


class _Quote:
    def __init__(self):
        self.calls=[]

    def quote(self,trajectory):
        self.calls.append(trajectory)
        return sum(trajectory.durations_s)+.01*trajectory.segment_count


def _detour(ticket):
    return (ticket.source.xyz(),(1.25,1.0,0.0),(4.7,1.0,0.0),ticket.target.xyz())


@pytest.mark.parametrize("selected_m4", [False, True])
def test_motion_primitive_search_reaches_common_v5_and_motion_control_pipeline(selected_m4):
    ticket,evidence,capabilities=_case()
    motion=SimMotionControl(capabilities)
    quote=_Quote()
    planner=(LocalPlanner.for_m4(motion,quote) if selected_m4
             else LocalPlanner("motion_primitive_search",motion,quote))
    if selected_m4:
        assert planner.params == {"reuse_segment_checks":True,"longest_prefix_first":True,
                                  "dynamic_wait_enabled":True}

    decision=planner.plan(ticket,evidence,ticket.source)

    assert decision["kind"]=="EXECUTE"
    trajectory=decision["trajectory"]
    assert trajectory.parent_ticket==ticket
    assert trajectory.poses[0]==ticket.source
    assert trajectory.poses[-1].xyz()==ticket.target.xyz()
    assert quote.calls and planner.counters["v5_quote_requests"]>0
    assert planner.counters["primitive_search_calls"]==1
    assert planner.counters["primitive_state_expansions"]>0
    assert planner.counters["primitive_output_paths"]>0
    accepted=motion.authorize(ticket,trajectory,evidence,ticket.source)
    assert accepted.accepted


def test_motion_primitive_connector_checks_actual_start_yaw_then_translates_at_turned_yaw(monkeypatch):
    ticket, evidence, capabilities = _case()
    source = replace(ticket.source, yaw_rad=.2)
    target = Pose(source.x_m + .3, source.y_m + .15, 0., 0., Mode.WALK)
    ticket = replace(ticket, source=source, target=target)
    calls = []

    def record_segment(a, b, duration, *_args, start_s):
        calls.append((a, b, duration, start_s))
        return True

    monkeypatch.setattr(algorithms, "segment_evidence_safe", record_segment)
    request = SimpleNamespace(ticket=ticket, evidence=evidence, confirmed_pose=source,
                              primitive_max_expansions=1, primitive_max_candidates=1)
    assert algorithms.motion_primitive_paths(request, capabilities, {})
    turned_yaw = math.atan2(target.y_m - source.y_m, target.x_m - source.x_m)
    turn, translation = calls[:2]
    assert turn[0] == source
    assert turn[1].yaw_rad == pytest.approx(turned_yaw)
    assert translation[0] == turn[1]
    assert translation[1].yaw_rad == pytest.approx(turned_yaw)
    assert translation[3] == pytest.approx(turn[2])


def test_continuous_samples_are_reproducible_and_ticket_bound():
    ticket,evidence,capabilities=_case()
    request=SimpleNamespace(ticket=ticket,evidence=evidence,
        confirmed_pose=ticket.source,master_seed=433455,
        continuous_rng_arm="continuous_trajectory_sampling",
        continuous_sample_count=32,continuous_spread_m=.65)
    first=continuous_sample_paths(request,capabilities,{})
    second=continuous_sample_paths(request,capabilities,{})
    other_ticket,other_evidence,_=_case(edge_id=2)
    other=continuous_sample_paths(SimpleNamespace(ticket=other_ticket,
        evidence=other_evidence,confirmed_pose=other_ticket.source,master_seed=433455,
        continuous_rng_arm="continuous_trajectory_sampling",continuous_sample_count=32,
        continuous_spread_m=.65),capabilities,{})

    assert first==second
    assert len(first)==32
    assert first!=other

    motion=SimMotionControl(capabilities)
    quote=_Quote()
    planner=LocalPlanner("continuous_trajectory_sampling",motion,quote,
        params={"master_seed":433455,"continuous_sample_count":32})
    decision=planner.plan(ticket,evidence,ticket.source)
    assert decision["kind"]=="EXECUTE"
    assert decision["trajectory"].parent_ticket==ticket
    assert planner.counters["continuous_rng_streams"]==1
    assert planner.counters["continuous_seeded_samples"]==32
    assert planner.counters["v5_quote_requests"]>0
    assert quote.calls
    assert motion.authorize(ticket,decision["trajectory"],evidence,ticket.source).accepted


@pytest.mark.parametrize(("method","expected_order"),[
    ("primitive_then_continuous_sampling",
     ("motion_primitive_search","continuous_trajectory_sampling")),
    ("continuous_sampling_then_primitive",
     ("continuous_trajectory_sampling","motion_primitive_search")),
    ("deterministic_sampling_then_primitive",
     ("deterministic_trajectory_sampling","motion_primitive_search")),
    ("primitive_then_deterministic_sampling",
     ("motion_primitive_search","deterministic_trajectory_sampling")),
])
def test_both_fallback_orders_continue_after_motion_control_rejection(
        monkeypatch,method,expected_order):
    ticket,evidence,capabilities=_case()
    motion=SimMotionControl(capabilities)
    real_authorize=motion.authorize
    authorization_calls=0

    def reject_first_authorization(*args,**kwargs):
        nonlocal authorization_calls
        authorization_calls+=1
        result=real_authorize(*args,**kwargs)
        if authorization_calls==1:
            return replace(result,accepted=False,token=None,
                           reason="focused first-stage rejection")
        return result

    monkeypatch.setattr(motion,"authorize",reject_first_authorization)
    quote=_Quote()
    calls=[]

    def stages(name,request,provider,counters):
        calls.append(name)
        return [_detour(ticket)]

    monkeypatch.setattr(algorithms,"strategy_paths",stages)
    planner=LocalPlanner(method,motion,quote)
    decision=planner.plan(ticket,evidence,ticket.source)

    assert calls==list(expected_order)
    assert decision["kind"]=="EXECUTE"
    assert decision["source"]=="local_alternative:"+expected_order[1]
    assert authorization_calls==2
    assert planner.counters["fallback_stage_calls"]==2
    assert planner.counters["fallback_stage_provider_rejected"]==1
    assert planner.counters["fallback_selected_"+expected_order[1]]==1
    assert len(quote.calls)==2
