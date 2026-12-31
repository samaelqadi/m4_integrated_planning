from __future__ import annotations

import math
import random
from dataclasses import replace
from types import SimpleNamespace

import pytest

from local_planner.algorithms import LocalPlanner, orca_paths, trajectory_from_path
from local_planner.contracts import (Box, Capabilities, GlobalEdgeTicket, Mode,
                                     DynamicTrack, Movement, ObservationEvidence, Outcome, Pose,
                                     Trajectory)
from local_planner.geometry import dilated_unknown_region, trajectory_evidence_safe
from local_planner.oracle import MissionOracle
from local_planner.providers import FaultPlan, SimMotionControl
from local_planner.scenarios import (DEV_FAMILIES, OOD_FAMILIES, STANDARD_LOCKED_FAMILIES,
                                     VALIDATION_FAMILIES, generate_dataset, rng_for)
from local_planner.map_evidence import MapEvidenceAdapter
from local_planner.campaign import run_mission
from local_planner.scenarios import _consistent_known_free
from local_planner.stack_adapter import StackHandoff, StackLocalPlannerAdapter


def capabilities(*, rotation=True, stop=True, hover=False, transition_ids=frozenset()):
    movements={Movement.FORWARD,Movement.FLY,Movement.TAKEOFF,Movement.LAND}
    if rotation:
        movements.add(Movement.ROTATE)
    return Capabilities(provider_revision=1,modes=frozenset((Mode.WALK,Mode.FLY)),
        movement_types=frozenset(movements),
        max_speed_mps=((Mode.WALK,1.0),(Mode.FLY,1.0)),
        max_acceleration_mps2=((Mode.WALK,1.0),(Mode.FLY,1.0)),
        max_yaw_rate_radps=((Mode.WALK,1.0),(Mode.FLY,1.0)),
        max_slope_rad=((Mode.WALK,.3),(Mode.FLY,math.pi/2)),
        footprint_radius_m=((Mode.WALK,.2),(Mode.FLY,.2)),can_stop=stop,
        can_rotate=rotation,can_hover=hover,can_reverse=False,
        modified_trajectory_authorized=True,authorized_transition_edge_ids=transition_ids)


def ticket(source=None,target=None,*,movement=Movement.FORWARD,edge_id=1,execution=1):
    source=source or Pose(0,0,0,0,Mode.WALK)
    target=target or Pose(1,0,0,0,Mode.WALK)
    return GlobalEdgeTicket("g","map",1,1,execution,edge_id,1,1,2,
                            movement,source,target)


def test_stack_adapter_reports_local_fallback_as_deferred():
    t=ticket()
    handoff=StackHandoff({}, {"execution_id":t.execution_id}, (),
        {"edge_id":t.edge_id,"edge_revision":t.edge_revision},t,None,{})

    class Stack:
        id=t.graph_id
        def __init__(self): self.calls=[]
        def feedback(self,*args):
            self.calls.append(args)
            return True

    stack=Stack()
    adapter=StackLocalPlannerAdapter(SimpleNamespace())
    assert adapter.feedback(stack,handoff,status="DEFERRED",
                            confirmed_node_id=t.source_node_id,timestamp_ns=5)
    assert stack.calls==[(t.graph_id,t.graph_revision,1,5,t.source_node_id,
                          t.execution_id,t.edge_id,t.edge_revision,"DEFERRED")]


def test_stack_adapter_clears_local_exclusions_after_new_evidence():
    class Stack:
        def __init__(self):
            self.excluded=True
            self.refreshes=0
        def has_local_exclusions(self): return self.excluded
        def refresh_local_exclusions(self):
            self.refreshes+=1
            self.excluded=False

    stack=Stack()
    adapter=StackLocalPlannerAdapter(SimpleNamespace())
    assert adapter.refresh_local_exclusions(stack)
    assert stack.refreshes==1 and not stack.has_local_exclusions()
    assert not adapter.refresh_local_exclusions(stack)
    assert stack.refreshes==2


def evidence(t,*,unknown=(),observed=(),sigma=(.05,.05,.05),uncertainty=.1):
    return ObservationEvidence(t.graph_id,t.frame_id,t.map_revision,1,1,0,
        (Box((-2,-2,-2),(3,2,2),"free"),),tuple(observed),tuple(unknown),(),
        sigma,uncertainty)


def test_static_blockage_probe_is_deferred_until_reobservation(monkeypatch):
    from local_planner import algorithms

    checked = []
    original = algorithms._direct_hits_observed_static_obstacle

    def observe_probe(*args):
        checked.append(args[0])
        return original(*args)

    class Quote:
        def quote(self, trajectory):
            return math.fsum(trajectory.durations_s)

    monkeypatch.setattr(algorithms, "_direct_hits_observed_static_obstacle", observe_probe)
    t = ticket()
    caps = capabilities()
    planner = LocalPlanner.for_m4(SimMotionControl(caps), Quote())
    clear = evidence(t, observed=(Box((.3, 1., -1.), (.6, 1.3, 1.)),))
    direct = planner.plan(t, clear, t.source)
    assert direct["kind"] == "EXECUTE"
    assert direct["source"] == "original_directed_movement"
    assert checked == []

    blocked = evidence(t, observed=(Box((.45, -2., -2.), (.65, 2., 2.)),))
    decision = planner.plan(t, blocked, t.source)
    assert len(checked) == 1
    if decision["kind"] == "EXECUTE":
        assert decision["source"] != "original_directed_movement"
        assert trajectory_evidence_safe(decision["trajectory"], blocked, caps, {})


def test_planner_provider_unknown_margin_contract_regression():
    """A prior margin mismatch approved a path the executor rejected."""
    t=ticket()
    ev=evidence(t,unknown=(Box((.92,-.2,-1),(2,.2,1),"unknown"),))
    caps=capabilities()
    trajectory=Trajectory((t.source,Pose(.62,0,0,0,Mode.WALK)),(1.7,),
                          (Movement.FORWARD,),t)
    assert trajectory_evidence_safe(trajectory,ev,caps,{})
    accepted,reason=SimMotionControl(caps)._provider_swept_safe(trajectory,ev,caps)
    assert accepted,reason
    auth=SimMotionControl(caps).authorize(t,trajectory,ev,t.source)
    assert auth.accepted,auth.reason


def test_independent_oracle_catches_injected_hidden_collision():
    t=ticket()
    ev=evidence(t)
    caps=capabilities()
    approved=Trajectory((t.source,t.target),(1.0,),(Movement.FORWARD,),t)
    assert trajectory_evidence_safe(approved,ev,caps,{})
    truth=(Box((.45,-.2,-1),(.55,.2,1),"injected_defect"),)
    oracle=MissionOracle(truth,(),caps)
    collisions=oracle.audit(approved.poses,durations=approved.durations_s)
    assert collisions==[("STATIC","injected_defect")]
    assert oracle.counters["segments_checked"]==1


def test_independent_oracle_audits_dynamic_collision_before_track_expiry():
    source=Pose(0,0,0,0,Mode.WALK)
    target=Pose(2,0,0,0,Mode.WALK)
    caps=capabilities()
    track=DynamicTrack("short_lived_truth",(1,0,0),(0,0,0),.15,0,0,1)
    oracle=MissionOracle((),(track,),caps)
    assert oracle.audit((source,target),durations=(2.0,))==[
        ("DYNAMIC","short_lived_truth")]
    assert oracle.counters["dynamic_volume_checks"]==1


def test_mixed_obstacle_scene_distinguishes_static_clearance_and_dynamic_timing():
    t = ticket(target=Pose(2, 0, 0, 0, Mode.WALK))
    trajectory = Trajectory((t.source, t.target), (3.0,), (Movement.FORWARD,), t)
    caps = capabilities()
    wall = Box((1.7, -.1, -.4), (1.8, .1, .4), "fixed_debris")
    crossing = DynamicTrack("crossing_person", (1, -1.5, 0), (0, 1, 0), .1, 0, 0, 10)
    mixed = replace(evidence(t, observed=(wall,), sigma=(0., 0., 0.), uncertainty=0.),
                    dynamic_tracks=(crossing,))
    after_crossing = replace(mixed, sensor_tick=3)
    assert not trajectory_evidence_safe(trajectory, mixed, caps, {})
    assert not trajectory_evidence_safe(trajectory, after_crossing, caps, {})
    assert not trajectory_evidence_safe(trajectory, replace(mixed, observed_obstacles=()), caps, {})
    assert trajectory_evidence_safe(trajectory, replace(after_crossing, observed_obstacles=()), caps, {})
    oracle = MissionOracle((wall,), (crossing,), caps)
    assert oracle.audit(trajectory.poses, durations=trajectory.durations_s) == [
        ("STATIC", "fixed_debris"), ("DYNAMIC", "crossing_person")]
    assert oracle.audit(trajectory.poses, start_tick=3, durations=trajectory.durations_s) == [
        ("STATIC", "fixed_debris")]


@pytest.mark.parametrize("durations", [(1.0,), (), (1.0, 1.0, 1.0), (1.0, 0.0), (1.0, math.nan)])
def test_independent_oracle_rejects_invalid_executed_segment_timing(durations):
    poses = (Pose(0, 0, 0, 0, Mode.WALK), Pose(1, 0, 0, 0, Mode.WALK),
             Pose(2, 0, 0, 0, Mode.WALK))
    oracle = MissionOracle((), (), capabilities())
    with pytest.raises(ValueError, match="one positive finite duration per segment"):
        oracle.audit(poses, durations=durations)
    assert oracle.counters["segments_checked"] == 0


def test_flight_vo_builds_3d_avoidance_candidates_for_dynamic_tracks():
    source=Pose(0,0,1,0,Mode.FLY)
    target=Pose(3,0,1,0,Mode.FLY)
    t=ticket(source,target,movement=Movement.FLY)
    ev=replace(evidence(t),dynamic_tracks=(DynamicTrack(
        "crossing",(.45,-.25,1.0),(0.0,.4,0.0),.16,.05,0,10,
        velocity_uncertainty_mps=.05,acceleration_uncertainty_mps2=.02),))
    counters={}
    paths=orca_paths(SimpleNamespace(confirmed_pose=source,ticket=t,evidence=ev,
        capabilities=capabilities()),counters)
    assert paths
    assert any(any(abs(point[1])>1e-6 or abs(point[2]-1.0)>1e-6
                   for point in path[1:-1]) for path in paths)
    assert counters["vo_flight_velocity_checks"]>0
    assert counters["vo_flight_track_constraints"]>0


def test_hybrid_portfolio_dispatches_all_local_families_and_revalidates_choice():
    t=ticket()
    ev=replace(evidence(t),observed_obstacles=(
        Box((.4,-.2,-1.0),(.6,.2,1.0),"observed_blocker"),))
    caps=capabilities()
    provider=SimMotionControl(caps)

    class Quote:
        def quote(self,trajectory):
            return math.fsum(trajectory.durations_s)

    planner=LocalPlanner("hybrid_portfolio",provider,Quote())
    decision=planner.plan(t,ev,t.source)
    assert decision["kind"]=="EXECUTE"
    assert planner.counters["hybrid_generator_calls"]==4
    assert planner.counters["teb_bands"]>0
    assert planner.counters["orca_velocity_checks"]>0
    assert planner.counters["dwa_controls"]>0
    assert planner.counters["hybrid_unique_paths"]>0
    assert trajectory_evidence_safe(decision["trajectory"],ev,caps,{})
    assert provider._provider_swept_safe(decision["trajectory"],ev,caps)[0]


def test_hybrid_portfolio_uses_flight_candidates_without_assuming_hover():
    source=Pose(0.,0.,1.,0.,Mode.FLY)
    target=Pose(2.,0.,1.,0.,Mode.FLY)
    t=ticket(source,target,movement=Movement.FLY)
    ev=replace(evidence(t),observed_obstacles=(
        Box((.8,-.2,.5),(1.2,.2,1.5),"flight_blocker"),))
    caps=capabilities(hover=False)

    class Quote:
        def quote(self,trajectory):
            return math.fsum(trajectory.durations_s)

    provider=SimMotionControl(caps)
    planner=LocalPlanner("hybrid_portfolio",provider,Quote())
    decision=planner.plan(t,ev,source)
    assert decision["kind"]=="EXECUTE"
    assert planner.counters["hybrid_generator_calls"]==4
    assert all(p.mode is Mode.FLY for p in decision["trajectory"].poses)
    assert not any(abs(p.z_m-source.z_m)>1e-9 for p in decision["trajectory"].poses)
    assert provider._provider_swept_safe(decision["trajectory"],ev,caps)[0]


def test_provider_authorization_rejection_tries_next_safe_local_candidate():
    t=ticket()
    ev=replace(evidence(t),observed_obstacles=(
        Box((.4,-.2,-1.0),(.6,.2,1.0),"observed_blocker"),))
    provider=SimMotionControl(capabilities())

    class RejectFirstAuthorization:
        def __init__(self,delegate):
            self.delegate=delegate
            self.authorization_calls=0

        def __getattr__(self,name):
            return getattr(self.delegate,name)

        def authorize(self,*args):
            authorization=self.delegate.authorize(*args)
            self.authorization_calls+=1
            if self.authorization_calls==1 and authorization.accepted:
                return replace(authorization,accepted=False,token=None,
                               reason="injected first-candidate rejection")
            return authorization

    controller=RejectFirstAuthorization(provider)

    class Quote:
        def quote(self,trajectory):
            return math.fsum(trajectory.durations_s)

    planner=LocalPlanner("deterministic_trajectory_sampling",controller,Quote())
    decision=planner.plan(t,ev,t.source)
    assert decision["kind"]=="EXECUTE"
    assert controller.authorization_calls>=2
    assert planner.counters["authorization_rejections"]==1
    assert trajectory_evidence_safe(decision["trajectory"],ev,capabilities(),{})
    assert provider._provider_swept_safe(decision["trajectory"],ev,capabilities())[0]


def test_direct_provider_rejection_runs_local_maneuvering_before_global_fallback():
    t=ticket()
    ev=evidence(t)
    provider=SimMotionControl(capabilities())

    class RejectFirstAuthorization:
        def __init__(self,delegate):
            self.delegate=delegate
            self.authorization_calls=0

        def __getattr__(self,name):
            return getattr(self.delegate,name)

        def authorize(self,*args):
            authorization=self.delegate.authorize(*args)
            self.authorization_calls+=1
            if self.authorization_calls==1 and authorization.accepted:
                return replace(authorization,accepted=False,token=None,
                               reason="injected straight trajectory rejection")
            return authorization

    controller=RejectFirstAuthorization(provider)

    class Quote:
        def quote(self,trajectory):
            return math.fsum(trajectory.durations_s)

    planner=LocalPlanner("dynamic_window",controller,Quote())
    decision=planner.plan(t,ev,t.source)
    assert decision["kind"]=="EXECUTE"
    assert decision["source"].startswith("local_alternative:")
    assert controller.authorization_calls>=2
    assert trajectory_evidence_safe(decision["trajectory"],ev,capabilities(),{})


def test_adaptive_switching_uses_observed_mode_and_stops_after_accepted_strategy():
    t=ticket()
    ev=replace(evidence(t),observed_obstacles=(
        Box((.4,-.2,-1.0),(.6,.2,1.0),"observed_blocker"),))
    caps=capabilities()

    class Quote:
        def quote(self,trajectory):
            return math.fsum(trajectory.durations_s)

    planner=LocalPlanner("adaptive_switching",SimMotionControl(caps),Quote())
    decision=planner.plan(t,ev,t.source)
    assert decision["kind"]=="EXECUTE"
    assert planner.counters["adaptive_strategy_teb_style_elastic_band_calls"]==1
    selected=[key.removeprefix("adaptive_selected_")
              for key,value in planner.counters.items()
              if key.startswith("adaptive_selected_") and value]
    assert len(selected)==1
    order=("teb_style_elastic_band","deterministic_trajectory_sampling",
           "dynamic_window","orca_vo")
    selected_index=order.index(selected[0])
    assert all(planner.counters.get("adaptive_strategy_"+name+"_calls",0)==0
               for name in order[selected_index+1:])
    assert planner.counters["strategy_generator_calls"]==sum(
        planner.counters.get("adaptive_strategy_"+name+"_calls",0) for name in order)
    assert trajectory_evidence_safe(decision["trajectory"],ev,caps,{})


def test_adaptive_flight_switching_does_not_assume_hover():
    source=Pose(0.,0.,1.,0.,Mode.FLY)
    target=Pose(2.,0.,1.,0.,Mode.FLY)
    t=ticket(source,target,movement=Movement.FLY)
    ev=replace(evidence(t),observed_obstacles=(
        Box((.8,-.2,.5),(1.2,.2,1.5),"flight_blocker"),))
    caps=capabilities(hover=False)

    class Quote:
        def quote(self,trajectory):
            return math.fsum(trajectory.durations_s)

    planner=LocalPlanner("adaptive_switching",SimMotionControl(caps),Quote())
    decision=planner.plan(t,ev,source)
    assert decision["kind"]=="EXECUTE"
    assert all(p.mode is Mode.FLY and abs(p.z_m-source.z_m)<1e-9
               for p in decision["trajectory"].poses)
    assert planner.counters.get("adaptive_strategy_orca_vo_calls")==1


def test_invalid_beam_shadow_starts_after_near_range_and_inflation_margin():
    case=next(c for c in generate_dataset("development") if c.family=="corridor")
    pose=case.start
    sigma=(.08,.05,.04)
    margin=max(case.base_capabilities.radius(mode) or 0.0
               for mode in case.base_capabilities.modes)+max(sigma)
    shadow=case._dropout_shadow(pose,0.0,"fixture",margin)
    beam_width=max(.025,case.sensor.resolution_m/2)
    assert math.isclose(shadow.low[0],pose.x_m+case.sensor.min_range_m+margin+
                        2*beam_width+1e-6,
                        abs_tol=1e-12)
    assert shadow.source_id=="invalid_beam"
    assert shadow.low[2]==case.workspace.low[2]
    assert shadow.high[2]==case.workspace.high[2]


def test_dropped_static_and_dynamic_returns_create_unknown_beams_and_no_tracks():
    base=next(c for c in generate_dataset("development") if c.family=="corridor")
    pose=base.start
    static=Box((pose.x_m+2.0,pose.y_m-.2,base.workspace.low[2]),
               (pose.x_m+2.2,pose.y_m+.2,base.workspace.high[2]),"drop_static")
    dynamic=DynamicTrack("drop_dynamic",(pose.x_m+2.0,pose.y_m,pose.z_m),
                         (0.,.1,0.),.15,.02,0,10)
    case=replace(base,sensor=replace(base.sensor,detection_probability=0.0),
                 obstacles_truth=(static,),dynamic_truth=(dynamic,))
    observed=case.observe(pose,0,map_revision=1,obstacle_revision=1,
                          localization_revision=1)
    assert observed.observed_obstacles==()
    assert observed.dynamic_tracks==()
    assert any(region.source_id=="untracked_dynamic" for region in observed.unknown_regions)
    assert observed.unknown_regions
    assert {b.source_id for b in observed.unknown_regions}=={"invalid_beam","untracked_dynamic"}
    assert all(b.low[2]==case.workspace.low[2] and
               b.high[2]==case.workspace.high[2] for b in observed.unknown_regions)
    assert "drop_static" not in repr(observed)
    assert "drop_dynamic" not in repr(observed)


def test_simulated_free_space_excludes_unknown_static_and_tracked_dynamic_volume():
    known=(Box((0.,0.,0.),(10.,10.,10.),"range"),)
    unknown=(Box((2.,2.,2.),(4.,8.,8.),"occluded_unknown"),)
    occupied=(Box((5.,1.,1.),(7.,3.,3.),"measured_obstacle"),
              Box((7.,5.,5.),(9.,7.,7.),"tracked_dynamic"))
    free=_consistent_known_free(known,unknown,occupied)
    assert free

    def positive_overlap(left,right):
        return all(max(a,c)<min(b,d)
                   for a,b,c,d in zip(left.low,left.high,right.low,right.high))

    assert all(not positive_overlap(region,blocker)
               for region in free for blocker in (*unknown,*occupied))
    assert any(all(lo<value<hi for value,lo,hi in zip((1.,1.,1.),box.low,box.high))
               for box in free)
    assert not any(all(lo<=value<=hi for value,lo,hi in zip((3.,3.,3.),box.low,box.high))
                   for box in free)


def test_simulated_free_space_compacts_many_observation_exclusions():
    base=next(c for c in generate_dataset("development") if c.family=="open_room")
    obstacle_rows=[]
    for index in range(8):
        x=base.start.x_m+0.7+(index%4)*.65
        y=base.start.y_m+(-.8 if index<4 else .8)
        obstacle_rows.append(Box((x,y,base.workspace.low[2]),
            (x+.12,y+.12,base.workspace.high[2]),f"fixture_{index}"))
    movers=tuple(DynamicTrack(f"mover_{index}",
        (base.start.x_m+1.1+index*.55,base.start.y_m+.1,.15),
        (0.,.1,0.),.12,.03,0,20) for index in range(4))
    case=replace(base,sensor=replace(base.sensor,range_m=4.5,fov_rad=math.tau,
        detection_probability=1.0,measurement_sigma_m=.02),
        obstacles_truth=tuple(obstacle_rows),dynamic_truth=movers)
    observed=case.observe(case.start,0,map_revision=1,obstacle_revision=1,
                          localization_revision=1)
    assert observed.known_free_regions
    assert len(observed.known_free_regions)<256

    def positive_overlap(left,right):
        return all(max(a,c)<min(b,d)
                   for a,b,c,d in zip(left.low,left.high,right.low,right.high))

    tracked=[]
    for track in observed.dynamic_tracks:
        # Free-space partitions describe observed occupancy. Robot footprint
        # and localization margins are applied by the swept-trajectory gate,
        # so this evidence partition is dilated only by track uncertainty.
        radius=track.radius_m+track.uncertainty_m
        tracked.append(Box(tuple(value-radius for value in track.position),
                           tuple(value+radius for value in track.position),"tracked"))
    assert all(not positive_overlap(region,blocker)
        for region in observed.known_free_regions
        for blocker in (*observed.unknown_regions,*observed.observed_obstacles,*tracked))


def test_missed_dynamic_unknown_region_grows_with_open_loop_time_in_both_validators():
    t=ticket()
    source=t.source
    target=Pose(1.0,0.0,0.0,0.0,Mode.WALK)
    trajectory=Trajectory((source,target),(2.0,),(Movement.FORWARD,),t)
    region=Box((.2,.8,-1.0),(.8,1.0,1.0),"untracked_dynamic")
    base=evidence(t,unknown=(region,))
    caps=capabilities()
    assert trajectory_evidence_safe(trajectory,base,caps,{})
    assert SimMotionControl(caps)._provider_swept_safe(trajectory,base,caps)[0]

    uncertain=replace(base,untracked_motion_speed_bound_mps=.5,
                      untracked_motion_acceleration_bound_mps2=.1)
    assert not trajectory_evidence_safe(trajectory,uncertain,caps,{})
    accepted,reason=SimMotionControl(caps)._provider_swept_safe(trajectory,uncertain,caps)
    assert not accepted
    assert reason=="swept volume intersects observed obstacle"


def test_sensor_preserves_future_motion_class_for_missed_dynamic_returns():
    base=next(c for c in generate_dataset("development") if c.family=="corridor")
    pose=base.start
    mover=DynamicTrack("hidden_mover_secret",(pose.x_m+1.7,pose.y_m+1.0,pose.z_m),
                       (0.0,-.3,0.0),.12,.02,0,20)
    case=replace(base,obstacles_truth=(),dynamic_truth=(mover,),
        sensor=replace(base.sensor,detection_probability=0.0,
                       untracked_motion_speed_bound_mps=.5,
                       untracked_motion_acceleration_bound_mps2=.1))
    observed=case.observe(pose,0,map_revision=1,obstacle_revision=1,
                          localization_revision=1)
    assert observed.dynamic_tracks==()
    assert observed.unknown_regions
    assert {region.source_id for region in observed.unknown_regions}=={"untracked_dynamic"}
    assert "hidden_mover_secret" not in repr(observed)
    region=observed.unknown_regions[0]
    counters={}
    expanded=dilated_unknown_region(region,observed,2.0,counters)
    assert expanded.low!=region.low and expanded.high!=region.high
    assert counters["dynamic_unknown_dilations"]==1


def test_observation_ids_are_opaque_and_dropout_boxes_do_not_cover_free_detours():
    base=next(c for c in generate_dataset("development") if c.family=="corridor")
    pose=base.start
    static=(Box((pose.x_m+2.0,pose.y_m-.5,base.workspace.low[2]),
                (pose.x_m+2.2,pose.y_m+.5,base.workspace.high[2]),
                "observed_primary_blocker_secret"),
           Box((pose.x_m+2.6,pose.y_m+1.4,base.workspace.low[2]),
                (pose.x_m+2.8,pose.y_m+1.8,base.workspace.high[2]),
                "observed_secondary_blocker_secret"))
    dynamics=(DynamicTrack("primary_mover_secret",(pose.x_m+1.7,pose.y_m+1,pose.z_m),
                           (0.,.1,0.),.12,.02,0,10),
              DynamicTrack("secondary_mover_secret",(pose.x_m+2.2,pose.y_m-1,pose.z_m),
                           (0.,-.1,0.),.12,.02,0,10))
    sensed=replace(base,sensor=replace(base.sensor,detection_probability=1.0),
                   obstacles_truth=static,dynamic_truth=dynamics).observe(
        pose,0,map_revision=1,obstacle_revision=1,localization_revision=1)
    rendered=repr(sensed)
    for hidden in ("observed_primary_blocker_secret","observed_secondary_blocker_secret",
                   "primary_mover_secret","secondary_mover_secret"):
        assert hidden not in rendered
    assert {item.source_id for item in sensed.observed_obstacles} <= {
        "obstacle_0","obstacle_1","obstacle_2"}
    assert {item.track_id for item in sensed.dynamic_tracks} <= {"track_0","track_1"}

    dropped=replace(base,sensor=replace(base.sensor,detection_probability=0.0),
        obstacles_truth=(Box((pose.x_m+2.0,pose.y_m-.5,base.workspace.low[2]),
            (pose.x_m+2.2,pose.y_m+.5,base.workspace.high[2]),"hidden_wide_blocker"),),
        dynamic_truth=()).observe(pose,0,map_revision=1,obstacle_revision=1,
                                  localization_revision=1)
    assert dropped.unknown_regions
    def inside(box,point):
        return all(lo<=value<=hi for value,lo,hi in zip(point,box.low,box.high))
    hidden_hit=(pose.x_m+2.1,pose.y_m,pose.z_m)
    free_detour=(pose.x_m+2.1,pose.y_m+1.2,pose.z_m)
    assert any(inside(box,hidden_hit) for box in dropped.unknown_regions)
    assert all(not inside(box,free_detour) for box in dropped.unknown_regions)
    assert "hidden_wide_blocker" not in repr(dropped)


def test_expired_dynamic_fixture_track_is_not_republished():
    base=next(c for c in generate_dataset("development") if c.family=="corridor")
    expired=DynamicTrack("expired_hidden_track",(base.start.x_m+1.5,base.start.y_m,
        base.start.z_m),(0.,.1,0.),.12,.02,0,2)
    case=replace(base,sensor=replace(base.sensor,detection_probability=1.0),
                 obstacles_truth=(),dynamic_truth=(expired,))
    observed=case.observe(base.start,3,map_revision=1,obstacle_revision=1,
                          localization_revision=1)
    assert observed.dynamic_tracks==()
    assert observed.unknown_regions==()
    assert "expired_hidden_track" not in repr(observed)


def test_interrupted_execution_advances_dynamic_observation_tick():
    base=next(c for c in generate_dataset("development") if c.family=="open_room")
    case=replace(base,faults=FaultPlan(execute_outcomes=((1,Outcome.PARTIAL),)))
    result=run_mission(case,"global_replan_only",True,operation_trace=True)
    ticks=[item["evidence_tick"] for item in result["per_decision_trace"]]
    assert result["fault_events"]>=1
    assert len(ticks)>=2
    assert ticks[1]>ticks[0]
    assert result["simulated_ticks"]>0
    executed_rows=[item for item in result["per_decision_trace"]
                   if "provider_outcome" in item]
    partial_rows=[item for item in executed_rows
                  if item.get("provider_outcome")=="PARTIAL"]
    assert partial_rows
    assert executed_rows
    for row in executed_rows:
        start=row["execution_tick_start"]
        end=row["execution_tick_end"]
        scans=row["coverage_observation_ticks"]
        if scans:
            assert scans[0]==start
            assert start<=min(scans)<=max(scans)<=end
    partial=partial_rows[0]
    old_end=partial["execution_tick_end"]
    old_ticks=[old_end+min(index,old_end-partial["execution_tick_start"])
               for index in range(len(partial["coverage_observation_ticks"]))]
    assert max(old_ticks)>old_end


def test_observed_coverage_excludes_actual_drop_shadow():
    base=next(c for c in generate_dataset("development") if c.family=="corridor")
    pose=base.start
    static=Box((pose.x_m+2.0,pose.y_m-.2,base.workspace.low[2]),
               (pose.x_m+2.2,pose.y_m+.2,base.workspace.high[2]),"drop_static")
    case=replace(base,sensor=replace(base.sensor,detection_probability=0.0,
                                     resolution_m=1.0),
                 obstacles_truth=(static,),dynamic_truth=())
    observed=case.observe(pose,0,map_revision=1,obstacle_revision=1,
                          localization_revision=1)
    shadow=observed.unknown_regions[0]
    visible=case.visible_free_cells(pose)
    def point_for(cell):
        return (case.workspace.low[0]+.25+cell[1]*.5,
                case.workspace.low[1]+.25+cell[2]*.5,case.height_at(
                    case.workspace.low[0]+.25+cell[1]*.5,
                    case.workspace.low[1]+.25+cell[2]*.5))
    shadowed={cell for cell in visible
              if all(lo<=p<=hi for p,lo,hi in zip(point_for(cell),shadow.low,shadow.high))}
    assert shadowed
    assert shadowed.isdisjoint(case.evidence_supported_free_cells(pose,observed))


def test_wide_missed_obstacle_projection_cannot_leave_a_collision_detour_open():
    case=next(c for c in generate_dataset("validation")
              if c.case_id=="validation-uneven_terrain-030")
    result=run_mission(case,"orca_vo",False)
    assert result["unsafe_approvals"]==0
    assert result["execution_collisions"]==0


def test_campaign_records_per_decision_owner_counts_and_peak_memory():
    case=next(c for c in generate_dataset("development") if c.family=="open_room")
    result=run_mission(case,"global_replan_only",True)
    assert len(result["per_decision_peak_bytes"])==result["decisions"]
    assert result["per_decision_operation_counts"]
    assert sum(result["per_decision_operation_counts"].get(
        "provider.execution_calls",()))==result["provider_operations"]["execution_calls"]


def test_invalid_beam_blocks_motion_beyond_declared_near_field():
    source=Pose(0,0,0,0,Mode.WALK)
    t=ticket(source,Pose(.5,0,0,0,Mode.WALK))
    shadow=Box((.350001,-.03,-.03),(.9,.03,.03),"invalid_beam")
    ev=evidence(t,unknown=(shadow,),sigma=(.05,.05,.05))
    short=Trajectory((source,Pose(.05,0,0,0,Mode.WALK)),(.1,),
                     (Movement.FORWARD,),t)
    long=Trajectory((source,Pose(.11,0,0,0,Mode.WALK)),(.2,),
                    (Movement.FORWARD,),t)
    assert trajectory_evidence_safe(short,ev,capabilities(),{})
    assert not trajectory_evidence_safe(long,ev,capabilities(),{})


def test_occlusion_shadow_uses_only_noisy_returned_box():
    case=next(c for c in generate_dataset("development") if c.family=="corridor")
    pose=case.start
    first=case._occlusion_shadow(pose,Box((2.0,3.0,-.1),(2.2,3.2,.1),"returned_a"))
    shifted=case._occlusion_shadow(pose,Box((2.5,3.0,-.1),(2.7,3.2,.1),"returned_b"))
    assert first is not None and shifted is not None
    assert shifted.low[0]>first.low[0]+.35


def test_development_validation_counts_and_family_stream_separation():
    development=generate_dataset("development")
    validation=generate_dataset("validation")
    assert len(development)==120 and len(validation)==40
    assert set(c.family for c in development)==set(DEV_FAMILIES)
    assert set(c.family for c in validation)==set(VALIDATION_FAMILIES)
    assert not set(DEV_FAMILIES)&set(VALIDATION_FAMILIES)
    assert not set(DEV_FAMILIES)&set(STANDARD_LOCKED_FAMILIES)
    assert not set(VALIDATION_FAMILIES)&set(STANDARD_LOCKED_FAMILIES)
    assert not set(DEV_FAMILIES)&set(OOD_FAMILIES)
    obstacle_stream=rng_for("development",4,"corridor","obstacle_detection_7")
    dynamic_stream=rng_for("development",4,"corridor","dynamic_detection_7")
    first=[obstacle_stream.random() for _ in range(4)]
    repeat=rng_for("development",4,"corridor","obstacle_detection_7")
    assert first==[repeat.random() for _ in range(4)]
    assert [dynamic_stream.random() for _ in range(4)]!=first


def test_transition_coverage_separates_walk_surface_from_flight_volume():
    case=next(c for c in generate_dataset("development") if c.family=="authorized_transition")
    truth=case.ground_truth_cells()
    assert {cell[0] for cell in truth}=={"WALK","FLY"}
    walk_seen=case.visible_free_cells(case.start)
    flight_pose=Pose(1.5,3.0,1.4,0.0,Mode.FLY)
    flight_seen=case.visible_free_cells(flight_pose)
    assert walk_seen and flight_seen
    assert {cell[0] for cell in walk_seen}=={"WALK"}
    assert {cell[0] for cell in flight_seen}=={"FLY"}
    assert walk_seen<=truth and flight_seen<=truth


def test_observed_map_adapter_preserves_unknown_and_noisy_obstacle_classes():
    t=ticket()
    world=SimpleNamespace(
        geometry=SimpleNamespace(rows=2,cols=3,resolution_m=.5,origin_x_m=1.,origin_y_m=2.),
        occupancy=((0,1,-1),(0,0,0)),
        elevation_m=((0.,0.,float("nan")),(0.,0.,0.)))
    adapter=MapEvidenceAdapter(obstacle_detection_probability=0.0,
                               false_positive_probability=0.0)
    ev=adapter.build(world,t,sensor_tick=4,localization_sigma_m=(.02,.03,.04),
                     detection_rng=random.Random(7),false_positive_rng=random.Random(8))
    assert ev.known_free_regions[0].low==(1.0,2.0,-1.0)
    assert ev.unknown_regions[0].source_id=="ground_unknown_0_1_3"
    assert ev.observed_obstacles==()
    assert adapter.counters["evidence_missed_obstacles"]==1


def test_observed_flight_map_adapter_uses_voxel_geometry():
    t=ticket(Pose(.5,.5,.5,0,Mode.FLY),Pose(1.,.5,.5,0,Mode.FLY),movement=Movement.FLY)
    world=SimpleNamespace(airspace=SimpleNamespace(
        geometry=SimpleNamespace(resolution_m=.5,origin_xyz_m=(0.,0.,0.)),
        occupancy=(((0,1),(-1,0)),)))
    adapter=MapEvidenceAdapter(obstacle_detection_probability=1.,false_positive_probability=0.)
    ev=adapter.build(world,t,sensor_tick=1,localization_sigma_m=(.01,.01,.01),
                     detection_rng=random.Random(1),false_positive_rng=random.Random(2))
    assert ev.known_free_regions[0].high==(1.0,1.0,.5)
    assert len(ev.observed_obstacles)==1
    assert len(ev.unknown_regions)==1


def test_independent_upstream_oracle_handles_flight_yaw_as_3d_volume():
    pytest.importorskip("integration.stack")
    from m4_planning_core.flight_reference import FlightReference
    from m4_planning_core.mission1_environments import environments
    from scripts.integrated_mission_smoke import _audit_local_trajectory, _truth_world

    env=next(e for e in environments(splits=("development",))
             if e.name=="flight_assisted_development")
    world=_truth_world(env)
    source=Pose(.625,1.5,.625,0.0,Mode.FLY)
    target=Pose(.625,1.5,.625,1.0,Mode.FLY)
    flight=FlightReference(env,world,env.config.fly_clearance_m)
    trajectory=SimpleNamespace(poses=(source,target),movements=(Movement.ROTATE,))
    assert _audit_local_trajectory(env,world,flight,trajectory)==[]


def test_directed_takeoff_needs_exact_authorized_edge():
    source=Pose(0,0,0,0,Mode.WALK)
    target=Pose(0,0,1,0,Mode.FLY)
    t=ticket(source,target,movement=Movement.TAKEOFF,edge_id=42)
    tr=Trajectory((source,target),(2.1,),(Movement.TAKEOFF,),t)
    ev=evidence(t)
    allowed=capabilities(transition_ids=frozenset({42}))
    denied=capabilities(transition_ids=frozenset({43}))
    assert trajectory_evidence_safe(tr,ev,allowed,{})
    assert not trajectory_evidence_safe(tr,ev,denied,{})
    assert SimMotionControl(allowed).authorize(t,tr,ev,source).accepted
    assert not SimMotionControl(denied).authorize(t,tr,ev,source).accepted


def test_interrupted_directed_transition_requires_explicit_hover_capability():
    source=Pose(0,0,0,0,Mode.WALK)
    target=Pose(0,0,1,0,Mode.FLY)
    t=ticket(source,target,movement=Movement.TAKEOFF,edge_id=42)
    tr=Trajectory((source,target),(2.1,),(Movement.TAKEOFF,),t)
    ev=evidence(t)
    no_hover=capabilities(stop=True,hover=False,transition_ids=frozenset({42}))
    provider=SimMotionControl(no_hover,FaultPlan(execute_outcomes=((1,Outcome.PARTIAL),)))
    auth=provider.authorize(t,tr,ev,source)
    assert auth.accepted
    result=provider.execute(1,auth,tr)
    assert result.outcome is Outcome.UNKNOWN
    assert result.confirmed_pose is None
    assert provider.reconcile(1) is None

    with_hover=capabilities(stop=True,hover=True,transition_ids=frozenset({42}))
    provider=SimMotionControl(with_hover,FaultPlan(execute_outcomes=((1,Outcome.PARTIAL),)))
    auth=provider.authorize(t,tr,ev,source)
    result=provider.execute(1,auth,tr)
    assert result.outcome is Outcome.PARTIAL
    assert result.confirmed_pose is not None
    assert result.confirmed_pose.mode is Mode.FLY


def test_transition_swept_path_rejects_out_of_fov_evidence_before_provider():
    source=Pose(0,0,0,0,Mode.WALK)
    target=Pose(1,0,1,0,Mode.FLY)
    t=ticket(source,target,movement=Movement.TAKEOFF,edge_id=42)
    ev=replace(evidence(t),sensor_origin=source.xyz(),sensor_yaw_rad=math.pi,
               sensor_range_m=3.0,sensor_fov_rad=1.0)
    caps=capabilities(transition_ids=frozenset({42}))
    tr=Trajectory((source,target),(2.0,),(Movement.TAKEOFF,),t)
    assert not trajectory_evidence_safe(tr,ev,caps,{})
    accepted,reason=SimMotionControl(caps)._provider_swept_safe(tr,ev,caps)
    assert not accepted
    assert reason=="trajectory leaves observed sensor geometry"


def test_swept_path_sensor_range_margin_matches_motion_control():
    source=Pose(0,0,0,0,Mode.WALK)
    target=Pose(.8,0,0,0,Mode.WALK)
    t=ticket(source,target)
    ev=replace(evidence(t,sigma=(.05,.05,.05),uncertainty=.10),
               sensor_origin=source.xyz(),sensor_yaw_rad=0.0,
               sensor_range_m=1.0,sensor_fov_rad=math.tau)
    caps=capabilities()
    tr=Trajectory((source,target),(2.0,),(Movement.FORWARD,),t)
    assert not trajectory_evidence_safe(tr,ev,caps,{})
    accepted,reason=SimMotionControl(caps)._provider_swept_safe(tr,ev,caps)
    assert not accepted
    assert reason=="trajectory leaves observed sensor geometry"


def test_authorized_transition_can_finish_with_capability_gated_rotation():
    source=Pose(0,0,0,2.0,Mode.WALK)
    target=Pose(0,0,1,0.0,Mode.FLY)
    t=ticket(source,target,movement=Movement.TAKEOFF,edge_id=42)
    caps=capabilities(rotation=True,transition_ids=frozenset({42}))
    tr=trajectory_from_path((source.xyz(),target.xyz()),t,caps,{})
    assert tr.movements==(Movement.TAKEOFF,Movement.ROTATE)
    assert tr.poses[1].mode is Mode.FLY and tr.poses[1].yaw_rad==source.yaw_rad
    ev=evidence(t)
    assert trajectory_evidence_safe(tr,ev,caps,{})
    assert SimMotionControl(caps).authorize(t,tr,ev,source).accepted


def test_rotation_unavailable_transition_uses_shared_yaw_rate_gate():
    source=Pose(0,0,0,2.5,Mode.WALK)
    target=Pose(0,0,1,0.0,Mode.FLY)
    t=ticket(source,target,movement=Movement.TAKEOFF,edge_id=42)
    caps=capabilities(rotation=False,transition_ids=frozenset({42}))
    tr=trajectory_from_path((source.xyz(),target.xyz()),t,caps,{})
    ev=evidence(t)
    assert tr.movements==(Movement.TAKEOFF,)
    assert not trajectory_evidence_safe(tr,ev,caps,{})
    assert not SimMotionControl(caps)._provider_swept_safe(tr,ev,caps)[0]


def test_no_rotation_moving_yaw_rate_matches_motion_control_limit():
    source=Pose(0,0,1,0,Mode.FLY)
    target=Pose(0,1,1,math.pi/2,Mode.FLY)
    t=ticket(source,target,movement=Movement.FLY)
    caps=replace(capabilities(rotation=False),
        max_yaw_rate_radps=((Mode.WALK,.1),(Mode.FLY,.1)))
    ev=evidence(t)
    with pytest.raises(ValueError,match="provider moving-yaw capability"):
        trajectory_from_path((source.xyz(),target.xyz()),t,caps,{})
    unsafe=Trajectory((source,target),(2.0,),(Movement.FLY,),t)
    accepted,reason=SimMotionControl(caps)._provider_swept_safe(unsafe,ev,caps)
    assert not accepted
    assert reason=="moving yaw rate exceeds provider bound"


def test_rotation_candidate_requires_rotation_and_stop_capabilities():
    from local_planner.algorithms import _reobserve_rotations
    t=ticket()
    paths=(((0,0,0),(0,1,0),(1,0,0)),)
    available=capabilities(rotation=True,stop=True)
    unavailable=capabilities(rotation=False,stop=True)
    cannot_stop=capabilities(rotation=True,stop=False)
    # In-place sensing turns only add evidence when the sensor has a partial
    # field of view. Full-FOV fixtures suppress redundant stationary turns.
    ev=replace(evidence(t),sensor_fov_rad=math.pi/2)
    assert _reobserve_rotations(paths,t,available,{},ev)
    assert not _reobserve_rotations(paths,t,unavailable,{},ev)
    assert not _reobserve_rotations(paths,t,cannot_stop,{},ev)


def test_full_fov_suppresses_stationary_reobserve_rotation():
    from local_planner.algorithms import _reobserve_rotations
    t=ticket()
    paths=(((0,0,0),(0,1,0),(1,0,0)),)
    counters={}
    ev=evidence(t,unknown=(Box((.350001,-.03,-.03),(.9,.03,.03),"unknown"),))

    assert not _reobserve_rotations(paths,t,capabilities(rotation=True,stop=True),
                                    counters,ev)
    assert counters["reobserve_full_fov_suppressed"]==1


def test_unknown_beam_seeds_active_reobservation_before_global_handoff():
    t=ticket()
    caps=capabilities(rotation=True,stop=True)
    ev=replace(evidence(t,unknown=(Box((.350001,-.03,-.03),(.9,.03,.03),"invalid_beam"),)),
               sensor_fov_rad=math.pi/2)

    class Quote:
        def quote(self,trajectory): return sum(trajectory.durations_s)

    planner=LocalPlanner("deterministic_trajectory_sampling",SimMotionControl(caps),Quote())
    decision=planner.plan(t,ev,t.source)
    assert decision["kind"]=="EXECUTE"
    assert decision["source"]=="local_rotation_to_reobserve"
    assert decision["trajectory"].movements==(Movement.ROTATE,)
    assert decision["trajectory"].poses[-1].yaw_rad!=t.source.yaw_rad


def test_sensor_origin_has_no_fov_bearing_for_in_place_rotation():
    source=Pose(0,0,0,0,Mode.WALK)
    t=ticket(source,Pose(1,0,0,0,Mode.WALK))
    ev=replace(evidence(t),sensor_origin=source.xyz(),sensor_yaw_rad=math.pi/2,
               sensor_range_m=3.0,sensor_fov_rad=.4)
    tr=Trajectory((source,Pose(0,0,0,math.pi/2,Mode.WALK)),(1.0,),
                  (Movement.ROTATE,),t)
    assert trajectory_evidence_safe(tr,ev,capabilities(),{})


def test_global_rotation_edge_is_a_valid_zero_translation_ticket():
    source=Pose(0,0,0,0,Mode.WALK)
    target=Pose(0,0,0,1.0,Mode.WALK)
    t=ticket(source,target,movement=Movement.ROTATE)
    caps=capabilities(rotation=True,stop=True)

    class Quote:
        def quote(self,trajectory): return trajectory.durations_s[0]

    planner=LocalPlanner("deterministic_trajectory_sampling",SimMotionControl(caps),Quote())
    decision=planner.plan(t,evidence(t),source)
    assert decision["kind"]=="EXECUTE"
    assert decision["trajectory"].movements==(Movement.ROTATE,)
    assert decision["trajectory"].poses[0].xyz()==decision["trajectory"].poses[-1].xyz()


def test_partial_execution_reconciles_before_retry_and_authorization_is_fenced():
    t=ticket()
    caps=capabilities()
    ev=evidence(t)
    trajectory=Trajectory((t.source,t.target),(2.1,),(Movement.FORWARD,),t)
    provider=SimMotionControl(caps,FaultPlan(execute_outcomes=((1,Outcome.PARTIAL),),
                                              stale_feedback_calls=frozenset({1})))
    authorization=provider.authorize(t,trajectory,ev,t.source)
    assert authorization.accepted
    provider.replace_capabilities(replace(caps,provider_revision=2))
    rejected=provider.execute(1,authorization,trajectory)
    assert rejected.outcome is Outcome.REJECTED

    provider=SimMotionControl(caps,FaultPlan(execute_outcomes=((1,Outcome.PARTIAL),),
                                              stale_feedback_calls=frozenset({1})))
    authorization=provider.authorize(t,trajectory,ev,t.source)
    partial=provider.execute(1,authorization,trajectory)
    assert partial.outcome is Outcome.PARTIAL
    assert partial.confirmed_pose is not None
    assert not provider.accept_feedback(partial)
    assert provider.reconcile(1)==partial.confirmed_pose


def test_duplicate_feedback_is_rejected_and_reconciled():
    t=ticket(); caps=capabilities(); ev=evidence(t)
    trajectory=Trajectory((t.source,t.target),(2.1,),(Movement.FORWARD,),t)
    provider=SimMotionControl(caps,FaultPlan(duplicate_feedback_calls=frozenset({1})))
    auth=provider.authorize(t,trajectory,ev,t.source)
    result=provider.execute(1,auth,trajectory)
    assert result.outcome is Outcome.SUCCEEDED
    assert not provider.accept_feedback(result)
    assert provider.reconcile(1)==t.target


def test_cancellation_and_provider_outage_never_invent_confirmed_localization():
    t=ticket()
    tr=Trajectory((t.source,t.target),(2.1,),(Movement.FORWARD,),t)
    caps=capabilities(stop=True)
    provider=SimMotionControl(caps,FaultPlan(execute_outcomes=((1,Outcome.CANCELLED),)))
    auth=provider.authorize(t,tr,evidence(t),t.source)
    cancelled=provider.execute(1,auth,tr)
    assert cancelled.outcome is Outcome.CANCELLED
    assert cancelled.confirmed_pose is not None
    assert math.isclose(cancelled.confirmed_pose.x_m,.2,abs_tol=1e-9)

    no_stop=capabilities(stop=False)
    provider=SimMotionControl(no_stop,FaultPlan(execute_outcomes=((1,Outcome.CANCELLED),)))
    auth=provider.authorize(t,tr,evidence(t),t.source)
    interrupted=provider.execute(1,auth,tr)
    assert interrupted.outcome is Outcome.UNKNOWN
    assert interrupted.confirmed_pose is None
    assert provider.reconcile(1) is None

    provider=SimMotionControl(caps,FaultPlan(execute_outcomes=((1,Outcome.PROVIDER_OUTAGE),)))
    auth=provider.authorize(t,tr,evidence(t),t.source)
    outage=provider.execute(1,auth,tr)
    assert outage.outcome is Outcome.PROVIDER_OUTAGE
    assert outage.confirmed_pose is None
    assert provider.reconcile(1) is None
    assert provider.counters["outages"]==1


@pytest.mark.parametrize("rotation",[True,False])
def test_local_planner_never_emits_unavailable_rotation(rotation):
    t=ticket()
    caps=capabilities(rotation=rotation)
    provider=SimMotionControl(caps)

    class Quote:
        def quote(self,trajectory):
            return sum(trajectory.durations_s)

    planner=LocalPlanner("deterministic_trajectory_sampling",provider,Quote())
    ev=evidence(t)
    decision=planner.plan(t,ev,t.source)
    if decision["kind"]=="EXECUTE":
        assert all(movement is not Movement.ROTATE
                   for movement in decision["trajectory"].movements) or rotation


@pytest.mark.parametrize("movement,source,target",[
    (Movement.FORWARD,Pose(0,0,0,0,Mode.WALK),Pose(1,0,0,0,Mode.WALK)),
    (Movement.FLY,Pose(0,0,1,0,Mode.FLY),Pose(1,0,1.5,0,Mode.FLY)),
    (Movement.TAKEOFF,Pose(0,0,0,0,Mode.WALK),Pose(0,0,1,0,Mode.FLY)),
    (Movement.LAND,Pose(0,0,1,0,Mode.FLY),Pose(0,0,0,0,Mode.WALK)),
    (Movement.ROTATE,Pose(0,0,0,0,Mode.WALK),Pose(0,0,0,1.2,Mode.WALK)),
])
def test_quote_adapter_matches_integrated_v5_costfunction(movement,source,target):
    pytest.importorskip("integration.m4_costfunction")
    from types import SimpleNamespace
    from integration.m4_costfunction import CostFunction,PythonKernel
    from integration.stack import cost_record
    from local_planner.providers import IntegratedV5QuoteAdapter

    t=ticket(source,target,movement=movement)
    tr=Trajectory((source,target),(2.1,),(movement,),t)
    k=.5
    adapter=IntegratedV5QuoteAdapter(rotation_cost_per_rad=k,graph_prefix="parity-test")
    adapter_quote=adapter.quote(tr)
    record_motion=SimpleNamespace(length_m=math.dist(source.xyz(),target.xyz()),
        horizontal_length_m=math.hypot(target.x_m-source.x_m,target.y_m-source.y_m),
        delta_z_m=target.z_m-source.z_m,
        movement=SimpleNamespace(value=movement.value),
        turn_rad=math.remainder(target.yaw_rad-source.yaw_rad,math.tau))
    edge=cost_record(0,record_motion)
    edge.update(source_id=0,target_id=1,validated_at_ns=0)
    cost=CostFunction(kernel=PythonKernel(),rotation_cost_per_rad=k)
    cost.select_graph("independent-source-parity")
    result=cost.process({"metadata":{"graph_id":"independent-source-parity",
        "schema_version":"1.0","graph_version":1,"coordinate_frame":"map",
        "timestamp_ns":0},"nodes":[
            {"node_id":0,"x_m":source.x_m,"y_m":source.y_m,"z_m":source.z_m,
             "yaw_rad":source.yaw_rad,"mode":"CRAWL" if source.mode is Mode.WALK else "FLY"},
            {"node_id":1,"x_m":target.x_m,"y_m":target.y_m,"z_m":target.z_m,
             "yaw_rad":target.yaw_rad,"mode":"CRAWL" if target.mode is Mode.WALK else "FLY"}],
        "edges":[edge]})
    assert result["status"]=="APPLY" and result["unpriceable"]==0
    source_weight=next(item["weight"] for item in result["weights"]
                       if item["operation"]=="PUBLISH")
    assert math.isclose(adapter_quote,source_weight,rel_tol=1e-12,abs_tol=1e-12)



def test_fixed_heading_crawl_is_enforced_by_both_validators():
    t=ticket()
    caps=capabilities(rotation=False)
    ev=evidence(t)
    sideways=Pose(.5,.3,0.,0.,Mode.WALK)
    turning=Pose(.5,.0,0.,.3,Mode.WALK)
    for end in (sideways,turning):
        path=Trajectory((t.source,end),(2.,),(Movement.FORWARD,),t)
        assert not trajectory_evidence_safe(path,ev,caps,{})
        assert not SimMotionControl(caps)._provider_swept_safe(path,ev,caps)[0]
    with pytest.raises(ValueError,match="fixed forward heading"):
        trajectory_from_path((t.source.xyz(),sideways.xyz(),t.target.xyz()),t,caps,{})
    direct=trajectory_from_path((t.source.xyz(),t.target.xyz()),t,caps,{})
    assert trajectory_evidence_safe(direct,ev,caps,{})
    assert SimMotionControl(caps)._provider_swept_safe(direct,ev,caps)[0]
