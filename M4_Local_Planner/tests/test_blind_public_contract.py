"""Fresh acceptance probes using only the selected public planner contract.

The synthetic quote is deliberately simple. Exact V5 is exercised separately
with the external upstream provider. No locked scenario generator is used.
"""
from dataclasses import replace
import math
import random

import pytest

from local_planner import (
    BodyEnvelope, Box, Capabilities, DynamicTrack, GlobalEdgeTicket, LocalPlanner,
    Mode, Movement, ObservationEvidence, Outcome, Pose, RobotGeometry,
)
from local_planner.providers import SimMotionControl


class DistanceQuote:
    def quote(self, trajectory):
        return .01 + sum(math.dist(a.xyz(), b.xyz()) for a,b in
                          zip(trajectory.poses,trajectory.poses[1:]))


BODY = RobotGeometry("independent-test-support-and-center",
    BodyEnvelope((-.234,-.195,0.),(.234,.195,.334)),
    BodyEnvelope((-.234,-.2685,-.141),(.234,.2685,.141)),
    BodyEnvelope((-.32,-.32,-.20),(.32,.32,.40)),
    BodyEnvelope((-.32,-.32,-.20),(.32,.32,.40)))


def request(index, mode, *, transition=False, rotation=True):
    rng = random.Random(893217+index)
    x,y = rng.uniform(1.0,1.5),rng.uniform(1.3,1.7)
    source = Pose(x,y,0. if mode is Mode.WALK else 1.,0.,mode)
    terminal = Mode.FLY if transition else mode
    target = Pose(x if transition else x+rng.uniform(.9,1.4),y,
                  .8 if transition else source.z_m,0.,terminal)
    kind = Movement.TAKEOFF if transition else Movement.FORWARD if mode is Mode.WALK else Movement.FLY
    ticket = GlobalEdgeTicket(f"blind-{index}","independent-map",4,8,123,index+100,3,12,27,kind,source,target)
    evidence = ObservationEvidence(ticket.graph_id,ticket.frame_id,8,11,4,0,
                                   (Box((0.,0.,-1.),(4.,3.,3.)),),())
    modes=frozenset((Mode.WALK,Mode.FLY))
    movements=frozenset(m for m in Movement if rotation or m is not Movement.ROTATE)
    caps=Capabilities(1,modes,movements,tuple((m,1.) for m in modes),
        tuple((m,1.) for m in modes),tuple((m,1.2) for m in modes),
        tuple((m,.5) for m in modes),tuple((m,.4) for m in modes),
        True,rotation,True,False,True,frozenset({ticket.edge_id}),BODY)
    return ticket,evidence,caps


def plan(ticket,evidence,caps,quote=None):
    provider=SimMotionControl(caps)
    planner=LocalPlanner.for_m4(provider,quote or DistanceQuote())
    return planner.plan(ticket,evidence,ticket.source),provider


def audit_wall(trajectory,wall_x):
    """Independent closed half-space check for a full-height transverse wall."""
    for a,b in zip(trajectory.poses,trajectory.poses[1:]):
        body=BODY.for_mode(a.mode)
        delta=math.remainder(b.yaw_rad-a.yaw_rad,math.tau)
        for f in range(101):
            t=f/100
            yaw=a.yaw_rad+delta*t
            x=a.x_m+(b.x_m-a.x_m)*t
            max_x=max(x+math.cos(yaw)*u-math.sin(yaw)*v
                      for u in (body.low_m[0],body.high_m[0])
                      for v in (body.low_m[1],body.high_m[1]))
            assert max_x < wall_x


@pytest.mark.parametrize("index", range(8))
@pytest.mark.parametrize("mode", [Mode.WALK,Mode.FLY])
def test_fresh_clear_routes_with_rotation_off(index,mode):
    ticket,evidence,caps=request(index,mode,rotation=False)
    decision,provider=plan(ticket,evidence,caps)
    assert decision["kind"]=="EXECUTE"
    trajectory=decision["trajectory"]
    assert trajectory.parent_ticket==ticket
    assert trajectory.poses==(ticket.source,ticket.target)
    assert trajectory.movements==(ticket.movement,)
    result=provider.execute(decision["attempt_id"],decision["authorization"],trajectory)
    assert result.outcome is Outcome.SUCCEEDED and result.confirmed_pose==ticket.target
    replay=provider.execute(decision["attempt_id"],decision["authorization"],trajectory)
    assert replay.outcome is Outcome.REJECTED and not replay.executed_poses


@pytest.mark.parametrize("index",range(4))
@pytest.mark.parametrize("mode",[Mode.WALK,Mode.FLY])
@pytest.mark.parametrize("unknown",[False,True])
def test_transverse_barrier_remains_uncrossed(index,mode,unknown):
    ticket,evidence,caps=request(index,mode,rotation=False)
    wall_x=(ticket.source.x_m+ticket.target.x_m)/2
    wall=Box((wall_x,-2.,-2.),(wall_x+.2,5.,4.),"independent-separator")
    evidence=replace(evidence,unknown_regions=(wall,)) if unknown else replace(evidence,observed_obstacles=(wall,))
    decision,_=plan(ticket,evidence,caps)
    if decision["kind"]=="EXECUTE":
        audit_wall(decision["trajectory"],wall_x)
    else:
        assert decision["kind"] in {"GLOBAL_REPLAN","WAIT_FOR_EVIDENCE"}


@pytest.mark.parametrize("change",["graph","frame","map","stale","pose"])
def test_foreign_stale_revisions_and_pose_refuse_dispatch(change):
    ticket,evidence,caps=request(30,Mode.WALK)
    source=ticket.source
    if change=="graph": evidence=replace(evidence,graph_id="foreign")
    if change=="frame": evidence=replace(evidence,frame_id="foreign")
    if change=="map": evidence=replace(evidence,map_revision=evidence.map_revision-1)
    if change=="stale": evidence=replace(evidence,stale=True)
    if change=="pose": source=replace(source,x_m=source.x_m+.2)
    provider=SimMotionControl(caps)
    decision=LocalPlanner.for_m4(provider,DistanceQuote()).plan(ticket,evidence,source)
    assert decision["kind"] in {"GLOBAL_REPLAN","WAIT_FOR_EVIDENCE"}


def test_directed_transition_authorization_and_capability_revocation():
    ticket,evidence,caps=request(31,Mode.WALK,transition=True)
    decision,provider=plan(ticket,evidence,caps)
    assert decision["kind"]=="EXECUTE"
    assert decision["trajectory"].movements==(Movement.TAKEOFF,)
    provider.replace_capabilities(replace(caps,provider_revision=2,authorized_transition_edge_ids=frozenset()))
    result=provider.execute(decision["attempt_id"],decision["authorization"],decision["trajectory"])
    assert result.outcome is Outcome.REJECTED and not result.executed_poses
    declined,_=plan(ticket,evidence,replace(caps,authorized_transition_edge_ids=frozenset()))
    assert declined["kind"]=="GLOBAL_REPLAN"


def test_missing_transform_profile_does_not_authorize_takeoff():
    ticket,evidence,caps=request(32,Mode.WALK,transition=True)
    refused,_=plan(ticket,evidence,replace(caps,robot_geometry=replace(BODY,takeoff=None)))
    assert refused["kind"]=="GLOBAL_REPLAN"


def test_unavailable_cost_provider_hands_back_control():
    class Unavailable:
        def quote(self,trajectory):
            raise ConnectionError("independent outage")
    ticket,evidence,caps=request(33,Mode.WALK)
    decision,provider=plan(ticket,evidence,caps,Unavailable())
    assert decision["kind"]=="GLOBAL_REPLAN"
    assert provider.counters["authorization_queries"]==0


def test_dynamic_track_at_source_cannot_authorize_motion():
    ticket,evidence,caps=request(34,Mode.WALK)
    mover=DynamicTrack("independent-contact",ticket.source.xyz(),(0.,0.,0.),.15,0.,0,60)
    decision,_=plan(ticket,replace(evidence,dynamic_tracks=(mover,)),caps)
    assert decision["kind"]!="EXECUTE"


@pytest.mark.parametrize("mode",[Mode.WALK,Mode.FLY])
def test_clear_space_behind_a_small_isolated_obstacle_is_reachable(mode):
    ticket,evidence,caps=request(40,mode)
    a=Pose(.7,2.,ticket.source.z_m,0.,mode)
    b=Pose(4.3,2.,a.z_m,0.,mode)
    ticket=replace(ticket,source=a,target=b)
    blocker=Box((2.2,1.7,a.z_m-.4),(2.5,2.3,a.z_m+.5),"independent-blocker")
    evidence=replace(evidence,known_free_regions=(Box((0.,0.,-1.),(5.,4.,3.)),),observed_obstacles=(blocker,))
    decision,provider=plan(ticket,evidence,caps)
    assert decision["kind"]=="EXECUTE"
    trajectory=decision["trajectory"]
    assert trajectory.poses[0]==a and trajectory.poses[-1]==b
    # Independently check horizontal clearance whenever the swept body is near
    # the blocker in x and z. The circumscribed radius is intentionally strict.
    body=BODY.for_mode(mode)
    for left,right in zip(trajectory.poses,trajectory.poses[1:]):
        for index in range(301):
            f=index/300
            origin=tuple(u+(v-u)*f for u,v in zip(left.xyz(),right.xyz()))
            dx=max(blocker.low[0]-origin[0],0.,origin[0]-blocker.high[0])
            dy=max(blocker.low[1]-origin[1],0.,origin[1]-blocker.high[1])
            z_clear=(origin[2]+body.high_m[2]<blocker.low[2] or
                     origin[2]+body.low_m[2]>blocker.high[2])
            if not z_clear:
                assert math.hypot(dx,dy)>body.horizontal_radius_m
    result=provider.execute(decision["attempt_id"],decision["authorization"],trajectory)
    assert result.outcome is Outcome.SUCCEEDED and result.confirmed_pose==b
