from types import SimpleNamespace

import pytest

pytest.importorskip("integration.stack")
from integration.stack import Stack
from m4_planning_core.graph import NodeMode
from m4_planning_core.heading_lattice import HeadingMotion
from m4_planning_core.mission1_environments import environments
from m4_planning_core.multimodal_heading import Revision, motion

from local_planner.contracts import GlobalEdgeTicket, Mode, Movement, Pose
from local_planner.stack_adapter import StackHandoff, StackLocalPlannerAdapter


def test_deferred_edge_is_reconsidered_after_new_map_with_same_graph_revision():
    env=next(environments(splits=("development",)))
    world=env.observed_world()
    states={1:(1.,1.,0.,0.,NodeMode.WALK),
            2:(2.,1.,0.,0.,NodeMode.WALK)}
    edges={10:(1,2,motion(states[1],states[2],HeadingMotion.FORWARD,0.))}
    stack=Stack("g","map",env.config,lambda revision,observed:set(),
                rotation_enabled=True,rotation_cost_per_rad=.5)
    stack.generator.update_heading=lambda observed,map_revision,anchor:SimpleNamespace(
        revision=Revision(1,map_revision,states,edges))
    stack.observe(world,1,1)
    assert stack.feedback("g",1,1,1,1)
    assert stack.update_targets("g",1,1,1,1,{2})

    decision=stack.next()
    assert decision["status"]=="MOVE"
    command=decision["command"]
    reference=command["movements"][0]
    ticket=GlobalEdgeTicket("g","map",1,1,command["execution_id"],
        reference["edge_id"],reference["edge_revision"],1,2,Movement.FORWARD,
        Pose(1,1,0,0,Mode.WALK),Pose(2,1,0,0,Mode.WALK))
    handoff=StackHandoff(decision,command,tuple(command["movements"]),reference,
                         ticket,None,{"kind":"GLOBAL_REPLAN"})
    adapter=StackLocalPlannerAdapter(SimpleNamespace())
    adapter.feedback_sequence=1
    assert adapter.feedback(stack,handoff,status="DEFERRED",
                            confirmed_node_id=1,timestamp_ns=2)
    assert stack.has_local_exclusions()

    stack.observe(world,2,3,confirmed_pose=states[1])
    assert stack.revision.number==1
    assert stack.revision.map_revision==2
    assert stack.has_local_exclusions()
    assert adapter.refresh_local_exclusions(stack)
    assert not stack.has_local_exclusions()
    assert stack.update_targets("g",1,2,2,2,{2})
    assert stack.next()["status"]=="MOVE"


def test_v5_prices_drive_actual_weighted_global_route():
    env=next(environments(splits=("development",)))
    world=env.observed_world()
    states={1:(1.,1.,0.,0.,NodeMode.WALK),
            2:(2.,1.,0.,0.,NodeMode.WALK),
            3:(1.,3.,0.,0.,NodeMode.WALK)}
    edges={10:(1,2,motion(states[1],states[2],HeadingMotion.FORWARD,0.)),
           20:(1,3,motion(states[1],states[3],HeadingMotion.FORWARD,0.))}
    stack=Stack("v5-route","map",env.config,lambda revision,weights:set(),
                rotation_enabled=True,rotation_cost_per_rad=.5)
    stack.generator.update_heading=lambda observed,map_revision,anchor:SimpleNamespace(
        revision=Revision(1,map_revision,states,edges))

    priced,_=stack.observe(world,1,0,confirmed_pose=states[1])
    assert priced==2
    assert stack._weights[10][0] < stack._weights[20][0]
    assert stack.feedback(stack.id,1,1,1,1)
    assert stack.update_targets(stack.id,1,1,1,1,{2,3})

    decision=stack.next()
    assert decision["status"]=="MOVE"
    assert decision["command"]["movements"][0]["edge_id"]==10


def test_feedback_from_previous_graph_cannot_settle_current_graph():
    env = next(environments(splits=("development",)))
    world = env.observed_world()
    states = {1: (1., 1., 0., 0., NodeMode.WALK),
              2: (2., 1., 0., 0., NodeMode.WALK)}
    edges = {10: (1, 2, motion(states[1], states[2], HeadingMotion.FORWARD, 0.))}

    def pending_handoff(graph_id, adapter):
        stack = Stack(graph_id, "map", env.config, lambda revision, weights: set(),
                      rotation_enabled=True, rotation_cost_per_rad=.5)
        stack.generator.update_heading = lambda observed, map_revision, anchor: SimpleNamespace(
            revision=Revision(1, map_revision, states, edges))
        stack.observe(world, 1, 1)
        assert stack.feedback(graph_id, 1, 1, 1, 1)
        assert stack.update_targets(graph_id, 1, 1, 1, 1, {2})
        return stack, adapter.next(stack, None, Pose(1, 1, 0, 0, Mode.WALK))

    adapter = StackLocalPlannerAdapter(SimpleNamespace(plan=lambda *args: {"kind": "EXECUTE"}))
    adapter.feedback_sequence = 1
    _, old_handoff = pending_handoff("old-graph", adapter)
    current, new_handoff = pending_handoff("new-graph", adapter)
    assert old_handoff.command["execution_id"] == new_handoff.command["execution_id"]
    assert old_handoff.edge_reference == new_handoff.edge_reference

    assert not adapter.feedback(current, old_handoff, status="SUCCEEDED",
                                confirmed_node_id=2, timestamp_ns=2)
    assert current.confirmed_node_id == 1
    assert current.next()["status"] == "WAIT_EXECUTION"
    assert adapter.feedback(current, new_handoff, status="SUCCEEDED",
                            confirmed_node_id=2, timestamp_ns=3)
    assert current.confirmed_node_id == 2


def test_wait_graph_reanchors_from_confirmed_pose_and_continues(monkeypatch):
    from scripts import integrated_mission_smoke

    original=Stack.next
    calls={"count":0}

    def wait_once(self,*args,**kwargs):
        if calls["count"]==0:
            calls["count"]+=1
            return {"status":"WAIT_GRAPH"}
        return original(self,*args,**kwargs)

    monkeypatch.setattr(Stack,"next",wait_once)
    result=integrated_mission_smoke.run_full_mission("open_room","global_replan_only",
        rotation_enabled=True,environment_name="open_room_development",
        flight_authorized=False,can_stop=True,can_hover=False,max_decisions=96)
    assert result["wait_graph_recoveries"]==1
    assert any(step.get("local_kind")=="WAIT_GRAPH_REANCHORED"
               for step in result["steps"])
    assert len(result["steps"])>1
    assert result["global_terminal_status"]!="WAIT_GRAPH"
    assert result["outcome"]!="WAIT_GRAPH"


def test_independent_oracle_rejects_premature_global_complete(monkeypatch):
    from scripts import integrated_mission_smoke

    monkeypatch.setattr(Stack,"next",lambda self,**kwargs:{"status":"COMPLETE"})
    result=integrated_mission_smoke.run_full_mission("open_room","global_replan_only",
        rotation_enabled=True,environment_name="open_room_development",
        flight_authorized=False,can_stop=True,can_hover=False,max_decisions=2)
    assert result["global_terminal_status"]=="COMPLETE"
    assert (result["mission_completion_required_free_cells"] >
            result["mission_completion_seen_free_cells"])
    assert not result["mission_completion_verified"]
    assert result["outcome"]=="UNRESOLVED"
    assert "independent mission oracle rejected" in result["reason"]


def test_new_obstacle_observation_reopens_deferred_route_with_drawing_geometry():
    from local_planner.scenarios import M4_DRAWING_GEOMETRY
    from scripts.integrated_mission_smoke import run_full_mission

    result = run_full_mission(
        "open_room", "global_replan_only", max_decisions=5, can_stop=True,
        force_first_fallback=True, panoramic_observation=True,
        robot_geometry=M4_DRAWING_GEOMETRY, dynamic_observer=lambda _pose, _tick: (),
        dynamic_observation_ticks=(1,))
    assert result["steps"][0]["global_feedback_status"] == "DEFERRED"
    assert result["dynamic_observation_refreshes"] == 1
    refresh_index = next(i for i, step in enumerate(result["steps"])
                         if step["local_kind"] == "DYNAMIC_OBSERVATION_REFRESH")
    assert any(step["local_kind"] == "EXECUTE" for step in result["steps"][refresh_index+1:])
    assert result["body_oracle_operations"]["segments_checked"] > 0
    assert result["unsafe_approvals"] == result["execution_collisions"] == result["execution_unverified"] == 0


def test_graph_producer_and_advisory_suffix_do_not_change_normalized_local_decision():
    from local_planner.algorithms import LocalPlanner
    from local_planner.contracts import Box, ObservationEvidence
    from local_planner.providers import SimMotionControl
    from local_planner.scenarios import M4_DRAWING_GEOMETRY
    from scripts.local_ticket_pilot import _caps
    from dataclasses import replace

    source = (0.8, 1.5, 0., 0., NodeMode.WALK)
    target = (1.8, 1.5, 0., 0., NodeMode.WALK)
    directed_motion = motion(source, target, HeadingMotion.FORWARD, 0.)
    evidence = ObservationEvidence("same-graph", "map", 3, 1, 1, 0,
                                   (Box((0,0,-1),(3,3,2)),), ())
    caps = replace(_caps({Mode.WALK}), robot_geometry=M4_DRAWING_GEOMETRY)
    decisions = []
    for suffix_id in (20, 500):
        selected = {"edge_id": 10, "edge_revision": 2}
        advisory = {"edge_id": suffix_id, "edge_revision": 2}
        calls = []

        def resolve(graph_id, execution_id, **ref):
            calls.append((graph_id, execution_id, ref))
            assert ref == selected
            return directed_motion

        stack = SimpleNamespace(
            id="same-graph", frame="map",
            revision=SimpleNamespace(number=2, map_revision=3,
                                     edges={10:(1,2,directed_motion), suffix_id:object()}),
            resolve=resolve,
            next=lambda **kwargs: {"status":"MOVE","command":{"graph_id":"same-graph",
                "execution_id":1,"movements":[selected,advisory]}})
        controller = SimMotionControl(caps)
        planner = LocalPlanner("deterministic_trajectory_sampling", controller,
                               SimpleNamespace(quote=lambda trajectory: 1.))
        handoff = StackLocalPlannerAdapter(planner).next(
            stack, evidence, Pose(0.8, 1.5, 0., 0., Mode.WALK))
        assert calls == [("same-graph", 1, selected)]
        assert handoff.local_decision["kind"] == "EXECUTE"
        decisions.append((handoff.ticket, handoff.local_decision))
    assert decisions[0] == decisions[1]


def test_cancelled_attempt_preserves_stack_status_and_reanchors_confirmed_pose():
    from local_planner.contracts import Outcome
    from local_planner.providers import FaultPlan
    from scripts.integrated_mission_smoke import run_full_mission
    result=run_full_mission("open_room","global_replan_only",rotation_enabled=True,
        can_stop=True,max_decisions=6,faults=FaultPlan(execute_outcomes=((1,Outcome.CANCELLED),)))
    cancelled=[step for step in result["steps"] if step.get("global_feedback_status")=="CANCELLED"]
    assert len(cancelled)==1
    assert cancelled[0]["confirmed_node_id"] is not None
    assert result["unsafe_approvals"]==result["execution_collisions"]==result["execution_unverified"]==0
    assert any(step.get("local_kind")=="EXECUTE" for step in result["steps"][1:])
