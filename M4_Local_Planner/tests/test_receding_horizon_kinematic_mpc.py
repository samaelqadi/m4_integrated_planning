from __future__ import annotations

from dataclasses import replace

from local_planner.algorithms import LocalPlanner
from local_planner.contracts import (Box, Capabilities, GlobalEdgeTicket, Mode,
                                     Movement, ObservationEvidence, Pose)
from local_planner.motion_models import (MotionControlInput,
                                         SyntheticKinematicMotionModel)
from local_planner.providers import SimMotionControl


class _Quote:
    def __init__(self):
        self.calls=[]

    def quote(self,trajectory):
        self.calls.append(trajectory)
        return 1.0+sum(trajectory.durations_s)+.01*trajectory.segment_count


class _RecordingModel(SyntheticKinematicMotionModel):
    def __init__(self):
        super().__init__()
        self.predictions=[]

    def rollout(self,*args,**kwargs):
        prediction=super().rollout(*args,**kwargs)
        self.predictions.append(prediction)
        return prediction


def _walk_case(*, edge_id=1, execution_id=1, graph_revision=1, map_revision=1,
               source=None):
    source=source or Pose(.6,2.0,0.0,0.0,Mode.WALK)
    target=Pose(5.4,2.0,0.0,0.0,Mode.WALK)
    ticket=GlobalEdgeTicket("mpc-test","map",graph_revision,map_revision,
        execution_id,edge_id,1,1,2,Movement.FORWARD,source,target)
    evidence=ObservationEvidence(ticket.graph_id,ticket.frame_id,ticket.map_revision,
        map_revision,map_revision,0,(Box((0.0,0.0,-1.0),(6.0,4.0,2.0),"free"),),
        (Box((2.25,1.55,-.4),(2.75,2.45,1.5),"blocker"),),(),(),
        (.01,.01,.01),.02)
    capabilities=Capabilities(provider_revision=1,modes=frozenset({Mode.WALK}),
        movement_types=frozenset({Movement.FORWARD,Movement.ROTATE}),
        max_speed_mps=((Mode.WALK,.95),),
        max_acceleration_mps2=((Mode.WALK,.70),),
        max_yaw_rate_radps=((Mode.WALK,.85),),
        max_slope_rad=((Mode.WALK,.22),),
        footprint_radius_m=((Mode.WALK,.16),),can_stop=True,can_rotate=True,
        can_hover=False,can_reverse=False,modified_trajectory_authorized=True)
    return ticket,evidence,capabilities


def test_synthetic_model_variants_are_explicit_and_capability_bounded():
    ticket,_,capabilities=_walk_case()
    model=SyntheticKinematicMotionModel()
    nominal=model.limits(Mode.WALK,capabilities,"nominal")
    slow_speed=model.limits(Mode.WALK,capabilities,"speed_minus_25_percent")
    fast_speed=model.limits(Mode.WALK,capabilities,"speed_plus_25_percent")
    slow_accel=model.limits(Mode.WALK,capabilities,"acceleration_minus_25_percent")
    fast_accel=model.limits(Mode.WALK,capabilities,"acceleration_plus_25_percent")
    assert nominal.max_speed_mps==.76
    assert abs(slow_speed.max_speed_mps-.57)<1e-12
    assert fast_speed.max_speed_mps==capabilities.speed(Mode.WALK)
    assert abs(slow_accel.max_acceleration_mps2-.21)<1e-12
    assert abs(fast_accel.max_acceleration_mps2-.35)<1e-12

    control=MotionControlInput((nominal.max_acceleration_mps2,0,0),0)
    lag=model.rollout(ticket,capabilities,(control,control),dt_s=.5,
                      variant="one_step_response_lag")
    assert lag.parent_ticket==ticket
    assert lag.model_name=="synthetic_no_drag_point_mass"
    assert lag.poses[1].xyz()==ticket.source.xyz()  # first command is delayed
    assert lag.poses[2].x_m>lag.poses[1].x_m
    assert lag.sample_times_s==(0,.5,1.0)


def test_mpc_submits_ticket_bound_first_prefix_through_v5_and_motion_control():
    ticket,evidence,capabilities=_walk_case()
    motion=SimMotionControl(capabilities)
    quote=_Quote()
    model=_RecordingModel()
    planner=LocalPlanner("receding_horizon_kinematic_mpc",motion,quote,
        params={"mpc_horizon_steps":4,"mpc_beam_width":12},
        motion_model_provider=model)

    decision=planner.plan(ticket,evidence,ticket.source)

    assert decision["kind"]=="EXECUTE"
    trajectory=decision["trajectory"]
    assert trajectory.parent_ticket==ticket
    assert trajectory.poses[0]==ticket.source
    assert trajectory.poses[-1].xyz()!=ticket.target.xyz()
    assert trajectory.segment_count>=1
    assert decision["source"]=="local_alternative:receding_horizon_kinematic_mpc"
    assert planner.counters["mpc_model_rollouts"]>0
    assert planner.counters["mpc_rollout_swept_checks"]>0
    assert planner.counters["mpc_first_action_candidates"]>0
    assert model.counters["rollout_calls"]>0
    assert model.counters["simulated_control_steps"]>0
    assert model.counters["limit_queries"]>0
    assert quote.calls and quote.calls[0].parent_ticket==ticket
    assert any(trajectory.poses[-1]==prediction.poses[1] and
               trajectory.durations_s==(prediction.sample_times_s[1],)
               for prediction in model.predictions)
    assert motion.authorize(ticket,trajectory,evidence,ticket.source).accepted


def test_confirmed_feedback_restarts_horizon_from_new_ticket_and_pose():
    ticket,evidence,capabilities=_walk_case()
    motion=SimMotionControl(capabilities)
    quote=_Quote()
    planner=LocalPlanner("receding_horizon_kinematic_mpc",motion,quote,
        params={"mpc_horizon_steps":4,"mpc_beam_width":12},
        motion_model_provider=SyntheticKinematicMotionModel())

    first=planner.plan(ticket,evidence,ticket.source)
    assert first["kind"]=="EXECUTE"
    result=motion.execute(first["attempt_id"],first["authorization"],
                          first["trajectory"])
    assert result.confirmed_pose is not None
    assert result.confirmed_pose!=ticket.source
    assert motion.accept_feedback(result)

    next_ticket,next_evidence,_=_walk_case(edge_id=2,execution_id=2,
        graph_revision=2,map_revision=2,source=result.confirmed_pose)
    second=planner.plan(next_ticket,next_evidence,result.confirmed_pose)

    assert second["kind"]=="EXECUTE"
    assert second["trajectory"].parent_ticket==next_ticket
    assert second["trajectory"].poses[0]==result.confirmed_pose
    assert second["trajectory"].poses[-1]!=result.confirmed_pose
    assert planner.counters["mpc_search_calls"]==2
    assert motion.authorize(next_ticket,second["trajectory"],next_evidence,
                            result.confirmed_pose).accepted


def test_missing_model_provider_fails_closed_on_unsafe_direct_ticket():
    ticket,evidence,capabilities=_walk_case()
    planner=LocalPlanner("receding_horizon_kinematic_mpc",
                         SimMotionControl(capabilities),_Quote())

    decision=planner.plan(ticket,evidence,ticket.source)

    assert decision["kind"]=="GLOBAL_REPLAN"
    assert "provider is absent" in decision["reason"]
    assert planner.counters["mpc_provider_missing"]==1


def test_mpc_prefix_requires_supplied_stop_capability():
    ticket,evidence,capabilities=_walk_case()
    capabilities=replace(capabilities,can_stop=False)
    planner=LocalPlanner("receding_horizon_kinematic_mpc",
        SimMotionControl(capabilities),_Quote(),
        motion_model_provider=SyntheticKinematicMotionModel())

    decision=planner.plan(ticket,evidence,ticket.source)

    assert decision["kind"]=="GLOBAL_REPLAN"
    assert "requires supplied stop capability" in decision["reason"]
    assert planner.counters["mpc_stop_capability_rejects"]==1


def test_mpc_campaign_keeps_model_provider_operations_separate():
    from local_planner.campaign import run_mission
    from scripts.local_ticket_pilot import _build_cases

    item=next(case for case in _build_cases("development") if case.level==2)
    result=run_mission(item.case,"receding_horizon_kinematic_mpc",False)

    assert result["motion_model_provider_operations"]["rollout_calls"]>0
    assert "motion_model.rollout_calls" in result["per_decision_operation_counts"]
    assert "rollout_calls" not in result["local_operations"]


def test_flight_model_rollout_stays_3d_and_uses_flight_capabilities():
    source=Pose(0.0,0.0,1.0,0.0,Mode.FLY)
    target=Pose(3.0,1.0,2.0,0.0,Mode.FLY)
    ticket=GlobalEdgeTicket("mpc-flight","map",1,1,1,4,1,1,2,
        Movement.FLY,source,target)
    capabilities=Capabilities(provider_revision=1,modes=frozenset({Mode.FLY}),
        movement_types=frozenset({Movement.FLY}),
        max_speed_mps=((Mode.FLY,1.2),),
        max_acceleration_mps2=((Mode.FLY,.8),),
        max_yaw_rate_radps=((Mode.FLY,.7),),
        max_slope_rad=((Mode.FLY,0.0),),
        footprint_radius_m=((Mode.FLY,.12),),can_stop=True,can_rotate=False,
        can_hover=True,can_reverse=True,modified_trajectory_authorized=True)
    model=SyntheticKinematicMotionModel()
    limits=model.limits(Mode.FLY,capabilities,"nominal")
    control=MotionControlInput((limits.max_acceleration_mps2,0,
                                limits.max_acceleration_mps2),0)
    prediction=model.rollout(ticket,capabilities,(control,control),dt_s=.5)
    assert prediction.parent_ticket==ticket
    assert prediction.poses[-1].z_m>source.z_m
    assert prediction.poses[-1].x_m>source.x_m
    assert prediction.poses[-1].mode is Mode.FLY
    for a,b in zip(prediction.poses,prediction.poses[1:]):
        assert ((sum((b.xyz()[j]-a.xyz()[j])**2 for j in range(3)))**.5
                <= limits.max_speed_mps*.5+1e-9)
