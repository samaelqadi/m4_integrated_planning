"""Requalify saved exact-v2 routed edges against drawing-based body clearance."""
from __future__ import annotations

import argparse
import hashlib
import heapq
import json
import math
from pathlib import Path

from local_planner.algorithms import LocalPlanner, trajectory_from_path
from local_planner.contracts import Box, GlobalEdgeTicket, Mode, Movement, ObservationEvidence, Outcome, Pose
from local_planner.geometry import trajectory_evidence_safe
from local_planner.oracle import MissionOracle
from local_planner.providers import IntegratedV5QuoteAdapter, SimMotionControl
from local_planner.scenarios import M4_SIMULATION_GEOMETRY
from dataclasses import replace
from scripts.local_ticket_pilot import _caps


def body_truth(case, movement):
    """Historical fixture geometry, with room walls as additional boundary obstacles."""
    ground = movement in (Movement.FORWARD, Movement.ROTATE)
    boxes = []
    if ground:
        if case["geometry"]=="sealed_wall":
            boxes.append(Box((3.75,0.,-2.),(4.25,8.,3.),"sealed_walk_wall"))
        else:
            width=case["gate_width_m"]
            for index in range(5):
                x=1.2+1.5*index
                center=case["gate_centers_y_m"][index%2]
                boxes.extend((Box((x,0.,-2.),(x+.16,center-width/2,3.),f"gate_{index}_low"),
                              Box((x,center+width/2,-2.),(x+.16,8.,3.),f"gate_{index}_high")))
    boxes.extend((Box((-2.,-2.,-2.),(0.,10.,4.),"west_boundary"),
                  Box((8.,-2.,-2.),(10.,10.,4.),"east_boundary"),
                  Box((0.,-2.,-2.),(8.,0.,4.),"south_boundary"),
                  Box((0.,8.,-2.),(8.,10.,4.),"north_boundary")))
    if movement is Movement.FLY:
        boxes.extend((Box((0.,0.,-2.),(8.,8.,0.),"air_floor"),
                      Box((0.,0.,2.75),(8.,8.,4.),"air_ceiling")))
    return tuple(boxes)


def _check_edge(edge, oracles):
    motion=edge["motion"]
    a,b=(Pose(*value[:4],Mode(value[4])) for value in (motion["source"],motion["target"]))
    movement=Movement(motion["movement"])
    geometry_kind=Movement.FLY if movement is Movement.ROTATE and a.mode is Mode.FLY else movement
    # The static sweep depends on the commanded turn direction. At a pi
    # tie, check both directions if the endpoint representation disagrees
    # with the signed turn stored in the upstream snapshot.
    oracle=oracles[geometry_kind]
    findings=oracle.audit((a,b),durations=(1.,),movements=(movement,))
    turn=math.remainder(b.yaw_rad-a.yaw_rad,math.tau)
    commanded=motion.get("turn_rad",turn)
    if (movement is Movement.ROTATE and math.isclose(abs(turn),math.pi,abs_tol=1e-12)
            and turn*commanded<0):
        middle=replace(a,yaw_rad=a.yaw_rad+commanded/2)
        findings.extend(oracle.audit((a,middle,b),durations=(.5,.5),
                                      movements=(movement,movement)))
    return findings


def _oracles(case):
    caps=replace(_caps({Mode.WALK,Mode.FLY},can_hover=True),robot_geometry=M4_SIMULATION_GEOMETRY)
    return {movement:MissionOracle(body_truth(case,movement),(),caps) for movement in Movement}


def audit_route(case, route, edges):
    if route is None:
        return {"available":False}
    oracles=_oracles(case)
    previous=None; failures=[]; weights=[]; movements=[]
    for edge_id in route["edge_ids"]:
        edge=edges[edge_id]
        if previous is not None and edge["source_node_id"]!=previous:
            raise ValueError("noncontiguous serialized route")
        previous=edge["target_node_id"]
        movement=Movement(edge["motion"]["movement"])
        findings=_check_edge(edge,oracles)
        if findings:
            failures.append({"edge_id":edge_id,"movement":movement.value,"failures":findings})
        weights.append(edge["v5_weight"]["weight"])
        movements.append(movement.value)
    cost=math.fsum(weights)
    if not math.isclose(cost, route["cost_v5"],rel_tol=1e-12,abs_tol=1e-12):
        raise ValueError("saved route weights disagree with route price")
    return {"available":True,"edge_count":len(weights),"cost_v5":cost,
            "movement_sequence_verified":movements==route["movements"],
            "clearance_verified":not failures,"failed_edges":failures}


def _lowest_cost(adjacency,start,goal,flight,*,initial_stage=0):
    """Find a weighted directed route within a single graph publication."""
    root=(start,initial_stage)
    costs={root:0.}
    parents={}
    pending=[(0.,*root)]
    air={"TAKEOFF":(0,1),"FLY":(1,2),"LAND":(2,3)}
    while pending:
        cost,node,stage=heapq.heappop(pending)
        state=node,stage
        if cost!=costs[state]:
            continue
        if node==goal and stage==(3 if flight else 0):
            path=[]
            while state in parents:
                state,edge_id=parents[state]
                path.append(edge_id)
            return {"cost_v5":cost,"edge_ids":path[::-1]}
        for edge in adjacency.get(node,()):
            move=edge["motion"]["movement"]
            next_stage=stage
            if move in air:
                if not flight:
                    continue
                before,after=air[move]
                if move=="FLY" and stage==2:
                    before=2
                if stage!=before:
                    continue
                next_stage=after
            next_state=edge["target_node_id"],next_stage
            new_cost=cost+edge["v5_weight"]["weight"]
            if new_cost<costs.get(next_state,math.inf):
                costs[next_state]=new_cost
                parents[next_state]=state,edge["edge_id"]
                heapq.heappush(pending,(new_cost,*next_state))
    return None


def _replay_evidence(ticket, scope, obstacles, sequence):
    low=0. if scope is Movement.FLY else -.20
    known=Box((0.,0.,low),(8.,8.,2.75),"observed simulation envelope")
    return ObservationEvidence(ticket.graph_id,ticket.frame_id,ticket.map_revision,
                               sequence,sequence,sequence,(known,),obstacles)


def _execute_native_route(case, bridge, first, edges, states, revision, air_ids):
    """Execute fresh first-reference commands from the archived native publication."""
    modes={Mode.WALK,Mode.FLY} if air_ids else {Mode.WALK}
    transitions={i for i in air_ids if edges[i]["motion"]["movement"] in ("TAKEOFF","LAND")}
    caps=replace(_caps(modes,can_stop=True,can_hover=bool(air_ids),transition_ids=transitions),
                 robot_geometry=M4_SIMULATION_GEOMETRY)
    controller=SimMotionControl(caps)
    quote=IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5)
    planner=LocalPlanner("motion_primitive_search",controller,quote,
        params={"reuse_segment_checks":True,"longest_prefix_first":True})
    graph=revision["graph_id"]; frame=revision["frame"]; version=revision["graph_revision"]
    map_version=revision["map_revision"]
    current=case["start_node_id"]; target=case["target_node_id"]
    decision=first; steps=[]; unsafe=0; collisions=0; unverified=0; cost=[]
    for sequence in range(2,514):
        if current==target or decision["status"]!="MOVE":
            break
        command=decision["command"]; selected=command["movements"][0]
        edge=edges[selected["edge_id"]]
        assert edge["source_node_id"]==current and edge["edge_revision"]==selected["edge_revision"]
        destination=edge["target_node_id"]
        source_pose,end_pose=(Pose(*states[i][:4],Mode(states[i][4])) for i in (current,destination))
        movement=Movement(edge["motion"]["movement"])
        ticket=GlobalEdgeTicket(graph,frame,version,map_version,command["execution_id"],
                     edge["edge_id"],edge["edge_revision"],current,destination,movement,source_pose,end_pose)
        scope=Movement.FLY if source_pose.mode is Mode.FLY and movement is Movement.ROTATE else movement
        ground=(scope in (Movement.FORWARD,Movement.ROTATE))
        obstacles=body_truth(case,scope)
        evidence=_replay_evidence(ticket,scope,obstacles,sequence)
        result=planner.plan(ticket,evidence,source_pose)
        row={"edge_id":ticket.edge_id,"movement":movement.value,"kind":result["kind"],
             "reason":result.get("reason"),"rotation_scope":scope.value,"ground":ground}
        if result["kind"]!="EXECUTE":
            assert bridge.feedback(version,sequence,sequence,current,ticket.execution_id,
                                   ticket.edge_id,ticket.edge_revision,5)
        else:
            traj=result["trajectory"]
            oracle=MissionOracle(obstacles,(),caps)
            approved=oracle.audit(traj.poses,durations=traj.durations_s,movements=traj.movements)
            if approved:
                unsafe+=1
                row["unsafe_approval"]=approved
                assert bridge.feedback(version,sequence,sequence,current,ticket.execution_id,
                                       ticket.edge_id,ticket.edge_revision,5)
            else:
                executed=controller.execute(result["attempt_id"],result["authorization"],traj)
                if executed.outcome is not Outcome.SUCCEEDED:
                    raise ValueError("nominal replay controller did not execute the complete proposal")
                actual=oracle.audit(executed.executed_poses,durations=traj.durations_s,movements=traj.movements)
                collisions+=sum(not kind.startswith("UNVERIFIED") for kind,_ in actual)
                unverified+=sum(kind.startswith("UNVERIFIED") for kind,_ in actual)
                row["executed_oracle_failures"]=actual
                cost.append(result["quote_v5"])
                if executed.confirmed_pose!=end_pose:
                    confirmed_node=current if executed.confirmed_pose==source_pose else None
                    assert bridge.feedback(version,sequence,sequence,confirmed_node,ticket.execution_id,
                                           ticket.edge_id,ticket.edge_revision,3)
                    row["archive_reanchor_required"]=confirmed_node is None
                    current=confirmed_node
                else:
                    current=destination
                    assert bridge.feedback(version,sequence,sequence,current,ticket.execution_id,
                                           ticket.edge_id,ticket.edge_revision,1)
        steps.append(row)
        decision=bridge.next(False)
        if current is None or collisions or unverified:
            break
    return {"reached_fixture_target":current==target,"last_native_state":decision["status"],
            "confirmed_node_id":current,"unsafe_approvals":unsafe,"execution_collisions":collisions,
            "execution_unverified":unverified,"executed_v5_cost":math.fsum(cost),
            "steps":steps,"local_counts":planner.counters,"provider_counts":controller.counters}


def _native_replay(case, revision, adjacency, *, rotation_cost, states, execute=False):
    from integration._native import Bridge
    from integration.stack import PRIMITIVES
    edges={edge["edge_id"]:edge for values in adjacency.values() for edge in values}
    start,goal=case["start_node_id"],case["target_node_id"]
    crawl=_lowest_cost(adjacency,start,goal,False)
    flight=_lowest_cost(adjacency,start,goal,True)
    authorize=(case["flight_provider_authorized"] and flight is not None
               and (crawl is None or flight["cost_v5"]<crawl["cost_v5"]))
    air_ids=set(flight["edge_ids"]) if authorize else set()
    arcs=[(edge["edge_id"],edge["source_node_id"],edge["target_node_id"],
           edge["v5_weight"]["weight"],PRIMITIVES[edge["motion"]["movement"]],edge["edge_revision"])
          for values in adjacency.values() for edge in values
          if edge["motion"]["movement"] in ("FORWARD","ROTATE") or edge["edge_id"] in air_ids]
    bridge=Bridge(revision["graph_id"],revision["frame"])
    version=revision["graph_revision"]
    bridge.load(version,0,states,arcs)
    assert bridge.feedback(version,1,0,start,None,None,None,None)
    bridge.targets({goal})
    first=bridge.next(False)
    ids=[ref["edge_id"] for ref in first.get("command",{}).get("movements",())]
    result={"rotation_cost_per_rad":rotation_cost,"replayed_edges":len(arcs),
            "crawl":crawl,"flight":flight,"flight_authorized":authorize,
            "native_first_decision":first,"native_route_v5":math.fsum(
                edges[i]["v5_weight"]["weight"] for i in ids) if ids else None,
            "native_route_has_flight":any(edges[i]["motion"]["movement"] in ("FLY","TAKEOFF","LAND")
                                          for i in ids),
            "native_counts":dict(bridge.metrics())}
    if execute:
        result["simulated_execution"]=_execute_native_route(
            case,bridge,first,edges,states,revision,air_ids)
    return result


def filtered_replay(case, revision, edges, rotation_costs, execute=False, executable_edges=False):
    from integration.m4_costfunction import PythonKernel, bounds, num, prepare
    oracles=_oracles(case)
    states={row["node_id"]:tuple(row["pose"]) for row in revision["states"]}
    adjacency={}
    rejected=0
    envelope_rejected=0
    if executable_edges:
        transition_ids={i for i,edge in edges.items()
                        if edge["motion"]["movement"] in ("TAKEOFF","LAND")}
        caps=replace(_caps({Mode.WALK,Mode.FLY},can_stop=True,can_hover=True,
                           transition_ids=transition_ids),robot_geometry=M4_SIMULATION_GEOMETRY)
        evidence_boxes={movement:body_truth(case,movement) for movement in Movement}
    for edge in edges.values():
        if edge["v5_weight"] is None or _check_edge(edge,oracles):
            rejected+=1
            continue
        if executable_edges:
            a,b=(Pose(*value[:4],Mode(value[4])) for value in
                 (edge["motion"]["source"],edge["motion"]["target"]))
            motion=Movement(edge["motion"]["movement"])
            scope=Movement.FLY if a.mode is Mode.FLY and motion is Movement.ROTATE else motion
            ticket=GlobalEdgeTicket(revision["graph_id"],revision["frame"],revision["graph_revision"],
                 revision["map_revision"],1,edge["edge_id"],edge["edge_revision"],
                 edge["source_node_id"],edge["target_node_id"],motion,a,b)
            observation=_replay_evidence(ticket,scope,evidence_boxes[scope],0)
            try:
                trajectory=trajectory_from_path((a.xyz(),b.xyz()),ticket,caps,{})
            except ValueError:
                envelope_rejected+=1
                continue
            if not trajectory_evidence_safe(trajectory,observation,caps,{}):
                envelope_rejected+=1
                continue
        adjacency.setdefault(edge["source_node_id"],[]).append(edge)
    replay=_native_replay(case,revision,adjacency,rotation_cost=.5,states=states,execute=execute)
    replay.update({"removed_edges":rejected,"additional_envelope_rejections":envelope_rejected,
                   "audited_edges":len(edges)})
    sensitivity=[]
    for cost in rotation_costs:
        coefficient=num(cost,"rotation_cost_per_rad")
        kernel=PythonKernel()
        repriced={}
        adjacency_for_cost={}
        for source,arcs in adjacency.items():
            new=[]
            for edge in arcs:
                if edge["motion"]["movement"]=="ROTATE":
                    turn=abs(edge["motion"]["turn_rad"])
                    if turn not in repriced:
                        p=prepare({"movement_type":"ROTATE","features":{
                            "path_length_m":0.,"horizontal_length_m":0.,"ascent_m":0.,"descent_m":0.,
                            "total_abs_yaw_change_rad":turn}},4096)
                        low,high=bounds(p,kernel,coefficient)
                        repriced[turn]=float((low+high)/2)
                    new.append(dict(edge,v5_weight={"weight":repriced[turn]}))
                else:
                    new.append(edge)
            # Keep only the remapped publication in the alternate run.
            adjacency_for_cost[source]=new
        sensitivity.append(_native_replay(case,revision,adjacency_for_cost,rotation_cost=cost,states=states))
    replay["rotation_cost_sensitivity"]=sensitivity
    return replay


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("qualification",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--filtered-replay",action="store_true",
                        help="audit the full saved graph and run the actual native planner on the filtered publication")
    parser.add_argument("--rotation-costs",type=float,nargs="+",default=())
    parser.add_argument("--execute",action="store_true",
                        help="execute each fresh native first reference through simulated Motion Control")
    parser.add_argument("--include-envelope-check",action="store_true",
                        help="also filter the archive with the conservative local envelope check")
    args=parser.parse_args()
    source=json.loads(args.qualification.read_text(encoding="utf-8"))
    results=[]
    for block in ("seed7_default_anchor_route_selection","derived_graph_generation_route_selection"):
        for case in source[block]:
            snapshot=case["revision_snapshot"]
            path=args.qualification.parent/"revisions"/Path(snapshot["path"]).name
            raw=path.read_bytes()
            assert hashlib.sha256(raw).hexdigest()==snapshot["sha256"]
            revision=json.loads(raw)
            edges={edge["edge_id"]:edge for edge in revision["edges"]}
            routes={name:audit_route(case,case.get(name),edges) for name in
                    ("crawl_candidate_v5","complete_flight_candidate_v5","actual_global_route_v5")}
            row={"block":block,"case_id":case["case_id"],"status":case["status"],
                 "snapshot_sha256":snapshot["sha256"],"routes":routes}
            if args.filtered_replay:
                row["filtered_replay"]=filtered_replay(case,revision,edges,args.rotation_costs,args.execute,
                                                      args.include_envelope_check)
            results.append(row)
            print(block,case["case_id"],[(name,route.get("clearance_verified"),
                                          len(route.get("failed_edges",()))) for name,route in routes.items()],flush=True)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps({"cases":results,
        "scope":"Independent recheck of preserved routed edges and published V5 weights, using simulation body bounds. This does not rebuild the graph, establish feasibility of untested alternative routes, or certify physical transformation.",
        "geometry":M4_SIMULATION_GEOMETRY.reference_id,
        "additional_local_envelope_filter":args.include_envelope_check,
        "filtered_replay_scope":("Archived topology and original V5 weights. Oracle filters edges for this diagnostic. "
                                 "Native Global Planner chooses the route on the resulting publication."),
        "timers_used":False},indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
