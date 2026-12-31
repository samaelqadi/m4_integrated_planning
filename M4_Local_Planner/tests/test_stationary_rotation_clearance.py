"""Certify rotating body clearance without accepting contact or uncertainty."""
from dataclasses import replace
import math
import random

from local_planner.contracts import Box, Mode, ObservationEvidence, Pose
from local_planner.geometry import envelope_evidence_safe, _stationary_rotation_clear
from local_planner.oracle import _static_separation, _pose_at
from local_planner.scenarios import M4_DRAWING_GEOMETRY


def test_maze_ambiguous_rotation_has_positive_continuous_clearance():
    a=Pose(5.023406349782382,1.1639082066967712,0.,-3.0413736824939073,Mode.WALK)
    b=replace(a,yaw_rad=-0.9866960532290299)
    box=Box((4.75,1.5,-1.),(5.,1.625,.45),'wall')
    e=ObservationEvidence('g','map',1,1,1,0,(Box((0.,0.,-1.),(7.,6.,1.)),),(box,),
        localization_sigma_m=(.007115741108208258,.005373160382571696,.009380647673857927),
        obstacle_uncertainty_m=.025)
    body=M4_DRAWING_GEOMETRY.rolling
    counters={}
    assert envelope_evidence_safe(a,b,body,2.,e,counters,start_s=0.)

    # Increasing uncertainty or moving a wall inward must still reject the sweep.
    assert not envelope_evidence_safe(a,b,body,2.,replace(e,obstacle_uncertainty_m=.04),{},start_s=0.)
    wall=Box((4.75,1.42,-1.),(5.05,1.625,.45),'wall')
    assert not envelope_evidence_safe(a,b,body,2.,replace(e,observed_obstacles=(wall,)),{},start_s=0.)


def test_rotation_certificate_never_clears_sampled_contact():
    rng=random.Random(433455)
    body=M4_DRAWING_GEOMETRY.rolling
    origin=(0.,0.,0.)
    for _ in range(400):
        x,y=(rng.uniform(-.45,.45) for _ in range(2))
        box=Box((x,y,-.1),(x+.08,y+.08,.5))
        margin=(.01,.01,.01)
        expanded=Box(tuple(a-b for a,b in zip(box.low,margin)),tuple(a+b for a,b in zip(box.high,margin)))
        yaw=rng.uniform(-math.pi,math.pi)
        turn=rng.uniform(-math.pi,math.pi)
        if _stationary_rotation_clear(origin,body,yaw,yaw+turn,box,margin,{}):
            a=Pose(*origin,yaw,Mode.WALK)
            b=replace(a,yaw_rad=yaw+turn)
            assert all(_static_separation(body,*_pose_at(a,b,turn,i/500),expanded)>0.0 for i in range(501))


def test_corner_refinement_is_used_only_when_broad_phase_is_ambiguous():
    a=Pose(0.,0.,0.,0.,Mode.WALK)
    b=replace(a,yaw_rad=.1)
    box=Box((.2,.22,-.1),(.24,.26,.5))
    e=ObservationEvidence('g','map',1,1,1,0,(Box((-2.,-2.,-1.),(2.,2.,1.)),),(box,))
    body=M4_DRAWING_GEOMETRY.rolling
    counters={}
    assert envelope_evidence_safe(a,b,body,1.,e,counters,start_s=0.)
    assert counters['rotation_clearance_certificates']>0
    assert not envelope_evidence_safe(a,b,body,1.,replace(e,obstacle_uncertainty_m=.02),{},start_s=0.)


def test_trapped_rotation_uses_authorized_escape_heading_without_executing_probe():
    from local_planner.algorithms import LocalPlanner
    from local_planner.contracts import Capabilities, GlobalEdgeTicket, Movement
    from local_planner.providers import SimMotionControl, IntegratedV5QuoteAdapter
    from local_planner.stack_adapter import classify_execution_feedback
    a=Pose(5.374757657555467,1.3060831013486263,0.,0.5179300143447966,Mode.WALK)
    b=replace(a,yaw_rad=-2.863602750177457)
    walls=(Box((5.5,1.625,-1.),(6.625,1.875,.45)),Box((4.75,1.5,-1.),(5.,5.375,.45)))
    e=ObservationEvidence('g','map',1,1,1,0,(Box((0.,0.,-1.),(7.,6.,1.)),),walls,
                          localization_sigma_m=(.005,.005,.005),obstacle_uncertainty_m=.025)
    caps=Capabilities(provider_revision=1,modes=frozenset({Mode.WALK}),
        movement_types=frozenset({Movement.FORWARD,Movement.ROTATE}),
        max_speed_mps=((Mode.WALK,1.5),),max_acceleration_mps2=((Mode.WALK,1.5),),
        max_yaw_rate_radps=((Mode.WALK,1.2),),max_slope_rad=((Mode.WALK,.6),),
        footprint_radius_m=((Mode.WALK,.15),),can_stop=True,can_rotate=True,can_hover=False,
        can_reverse=False,modified_trajectory_authorized=True,robot_geometry=M4_DRAWING_GEOMETRY)
    ticket=GlobalEdgeTicket('g','map',1,1,1,1,1,1,2,Movement.ROTATE,a,b)
    provider=SimMotionControl(caps)
    planner=LocalPlanner.for_m4(provider,IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5))
    decision=planner.plan(ticket,e,a)
    assert decision['kind']=='EXECUTE' and decision['source']=='rotation_escape_prefix'
    trajectory=decision['trajectory']
    assert all(p.xyz()==a.xyz() for p in trajectory.poses)
    assert trajectory.poses[-1]!=b
    result=provider.execute(decision['attempt_id'],decision['authorization'],trajectory)
    assert classify_execution_feedback(ticket,result,result.confirmed_pose).status=='STOPPED_EARLY'
    # Higher uncertainty can make the currently confirmed position uncertified.
    assert planner.plan(ticket,replace(e,localization_sigma_m=(.012,.012,.012)),a)['kind']=='GLOBAL_REPLAN'
    # Preserve the previously qualified mixed-mode global handoff when flight
    # is explicitly present in the capability snapshot.
    mixed=replace(caps,modes=frozenset({Mode.WALK,Mode.FLY}),
                  movement_types=frozenset({Movement.FORWARD,Movement.ROTATE,Movement.FLY}))
    mixed_planner=LocalPlanner.for_m4(SimMotionControl(mixed),IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5))
    assert mixed_planner.plan(ticket,e,a)['kind']=='GLOBAL_REPLAN'


def test_explicit_observation_waypoint_retains_native_ticket_and_feedback():
    from local_planner.algorithms import LocalPlanner
    from local_planner.contracts import Capabilities, GlobalEdgeTicket, Movement
    from local_planner.providers import SimMotionControl, IntegratedV5QuoteAdapter
    from local_planner.stack_adapter import classify_execution_feedback
    a=Pose(1.,1.,0.,0.,Mode.WALK)
    b=Pose(2.,1.,0.,0.,Mode.WALK)
    waypoint=(1.4,1.3,0.)
    e=ObservationEvidence('g','map',1,1,1,0,(Box((0.,0.,-1.),(4.,4.,1.)),),())
    caps=Capabilities(provider_revision=1,modes=frozenset({Mode.WALK}),
        movement_types=frozenset({Movement.FORWARD,Movement.ROTATE}),
        max_speed_mps=((Mode.WALK,1.5),),max_acceleration_mps2=((Mode.WALK,1.5),),
        max_yaw_rate_radps=((Mode.WALK,1.2),),max_slope_rad=((Mode.WALK,.6),),
        footprint_radius_m=((Mode.WALK,.15),),can_stop=True,can_rotate=True,can_hover=False,
        can_reverse=False,modified_trajectory_authorized=True,robot_geometry=M4_DRAWING_GEOMETRY)
    ticket=GlobalEdgeTicket('g','map',1,1,1,1,1,1,2,Movement.FORWARD,a,b)
    provider=SimMotionControl(caps,support_validator=lambda _:True)
    planner=LocalPlanner.for_m4(provider,IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5))
    decision=planner.plan(ticket,e,a,observation_waypoint=waypoint)
    assert decision['kind']=='EXECUTE' and decision['trajectory'].parent_ticket==ticket
    assert decision['trajectory'].poses[-1].xyz()==waypoint
    result=provider.execute(decision['attempt_id'],decision['authorization'],decision['trajectory'])
    assert classify_execution_feedback(ticket,result,result.confirmed_pose).status=='STOPPED_EARLY'
    denied=LocalPlanner.for_m4(SimMotionControl(caps,support_validator=lambda _:False),
                               IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5))
    assert denied.plan(ticket,e,a,observation_waypoint=waypoint)['kind']=='GLOBAL_REPLAN'
    guarded=planner.plan(ticket,e,a,observation_waypoint=(*waypoint,-.4))
    assert guarded['kind']=='EXECUTE' and guarded['trajectory'].poses[-1].xyz()==waypoint
    assert guarded['trajectory'].poses[-1].yaw_rad==-.4
    from local_planner.contracts import ObservationManeuverRequest
    retreat=Pose(1.1,1.3,0.,-math.pi,Mode.WALK)
    intent=ObservationManeuverRequest(Pose(*waypoint,-math.pi,Mode.WALK),retreat)
    rotation_ticket=replace(ticket,movement=Movement.ROTATE,target=replace(a,yaw_rad=.5))
    modified=planner.plan(rotation_ticket,e,a,observation_waypoint=intent)
    assert modified['kind']=='EXECUTE' and modified['trajectory'].parent_ticket==rotation_ticket
    assert any(p.xyz()==waypoint for p in modified['trajectory'].poses)
    assert modified['trajectory'].poses[-1].xyz()==retreat.xyz()
    assert modified['trajectory'].poses[-1].yaw_rad==-math.pi
    roundtrip=ObservationManeuverRequest(Pose(*waypoint,-math.pi,Mode.WALK),a)
    returned=planner.plan(rotation_ticket,e,a,observation_waypoint=roundtrip)
    assert returned['kind']=='EXECUTE' and returned['trajectory'].poses[-1]==a


def test_partial_rotation_feedback_is_canonical_at_heading_wrap():
    from local_planner.contracts import GlobalEdgeTicket,Movement,Trajectory
    from local_planner.providers import SimMotionControl
    a=Pose(1.,1.,0.,math.pi-.1,Mode.WALK)
    b=replace(a,yaw_rad=-math.pi+.1)
    ticket=GlobalEdgeTicket('g','map',1,1,1,1,1,1,2,Movement.ROTATE,a,b)
    path=Trajectory((a,b),(1.,),(Movement.ROTATE,),ticket)
    p,_=SimMotionControl._at_progress(path,.5)
    assert -math.pi<=p.yaw_rad<math.pi
    assert abs(abs(p.yaw_rad)-math.pi)<1e-12
