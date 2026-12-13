"""Held-out factorial benchmark with shared native graphs and durable operation accounting."""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import fcntl
import hashlib
from itertools import product
import json
import math
from pathlib import Path
from time import perf_counter, process_time
import tracemalloc

import numpy as np

from m4_planning_core.flight_graph import FlightMethod
from m4_planning_core.flight_reference import audit_flight
from m4_planning_core.fly_validation import check_fly_motion
from m4_planning_core.graph import MovementType as Move, NodeMode as Mode
from m4_planning_core.heading_reference import (
    audit_heading_graph, audit_heading_prm, audit_lattice_candidate_policy, audit_prm_candidate_policy,
)
from m4_planning_core.mission1_environments import Relief, environments, region
from m4_planning_core.mission1_oracle import motion_verdict, witness_verdict
from m4_planning_core.multimodal_heading import Publisher, TransitionPolicy, compose, fly_pose, ground_pose, motion
from m4_planning_core.multimodal_heading_reference import audit_composition, audit_vertical
from scripts.benchmark_mission1 import _lexicographic_predecessors
from scripts.benchmark_mission6 import Components, add, air_links, ground_links, maintainer, verify_ids
from scripts.close_ground_mission3c_2 import retained_bytes
from scripts.optimize_ground_mission3b import recover_records, resolve, signature


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "artifacts/mission_7"
PLAN = OUTPUT / "frozen_plan.json"


def write(out, name, row):
    with (out / name).open("a", encoding="utf-8") as stream:
        add(stream, row)


def timed(out, part, name, fn):
    with (out / "operations.jsonl").open("a+", encoding="utf-8") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.seek(0)
        entries = [json.loads(line) for line in stream]
        if len(entries) >= 900 or (part == "B" and sum(e.get("phase") == "B" for e in entries) >= 180):
            raise RuntimeError("Mission 7 timed operation ceiling reached")
        index = len(entries) + 1
        add(stream, {"operation":index,"phase":part,"job":name})
    wall,cpu=perf_counter(),process_time()
    value=fn()
    return value,dict(operation=index,wall_s=perf_counter()-wall,cpu_s=process_time()-cpu)


def ground_arcs(build):
    points={key:ground_pose(state) for key,state in build.states.items()}
    return (tuple(points.values()),tuple(motion(points[i],points[e.target_id],e.motion,e.turn_rad)
               for i,edges in build.outgoing.items() for e in edges))


def fly_arcs(build):
    points={key:fly_pose((n.x_m,n.y_m,n.z_m)) for key,n in build.graph.nodes.items()}
    return (tuple(points.values()),tuple(motion(points[e.source_id],points[e.target_id],Move.FLY)
                for e in build.graph.edges.values()))


def route_modes(poses,moves,start,goal,objectives):
    ids={p:i for i,p in enumerate(poses)}
    s,t=len(ids),len(ids)+1
    arcs={(ids[e.source],ids[e.target]):(e,) for e in moves}
    arcs.update({(s,ids[p]):motions for p,motions in start})
    arcs.update({(ids[p],t):motions for p,motions in goal})
    weights={k:tuple((e.length_m,e.movement.value,e.turn_rad) for e in v) for k,v in arcs.items()}
    result={}
    for label in objectives:
        pred=_lexicographic_predecessors(weights,s,t,label)
        if pred is None:
            result[label]={"reachable":False}
            continue
        used=[]
        at=t
        while at!=s:
            prior=pred[at]
            used.extend(arcs[prior,at])
            at=prior
        result[label]=dict(
            reachable=True, distance_m=math.fsum(e.length_m for e in used),
            ground_m=math.fsum(e.length_m for e in used if e.source[-1] is e.target[-1] is Mode.WALK),
            flight_m=math.fsum(e.length_m for e in used if e.movement is Move.FLY),
            transitions=sum(e.source[-1]!=e.target[-1] for e in used),
            rotation_rad=math.fsum(abs(e.turn_rad) for e in used),
            ascent_m=math.fsum(max(0.,e.delta_z_m) for e in used),
            descent_m=math.fsum(max(0.,-e.delta_z_m) for e in used),actions=len(used))
    return result


def classify(env,comp,ground,query):
    if not env.relief.patches or all(m not in (Move.TAKEOFF,Move.LAND) for m in query.moves):
        return witness_verdict(env,query)
    for a,b,m in zip(query.waypoints,query.waypoints[1:],query.moves):
        if m in (Move.TAKEOFF,Move.LAND):
            walk,air,limits=(a,b,env.config.takeoff) if m is Move.TAKEOFF else (b,a,env.config.land)
            reason=None if audit_vertical(env,comp.world,walk,air,ground.config,limits,comp.f_ref) else (
                "physical","transition witness")
        else:
            reason=motion_verdict(env,m,a,b)
        if reason:
            return reason
    return None


def evaluate(comp,ground,flight,combined=None):
    gg=ground_arcs(ground) if ground is not None else ((),())
    ff=fly_arcs(flight) if flight is not None else ((),())
    all_poses,all_motions=(combined.poses,combined.motions) if combined else (gg if ground is not None else ff)
    node_modes={"ground":set(gg[0]),"flight":set(ff[0])}
    findings=[]
    fixture_notes=[]
    rows=[]
    stages=Counter()
    for q in comp.env.queries:
        ends=[]
        tick=perf_counter()
        for index,outgoing in ((0,True),(-1,False)):
            m=q.moves[index]
            p=q.waypoints[index]
            if m is Move.WALK or (m is Move.TAKEOFF if outgoing else m is Move.LAND):
                a,b=q.waypoints[:2] if outgoing else q.waypoints[-2:]
                links,errors=ground_links(comp,ground,p,math.atan2(b[1]-a[1],b[0]-a[0]),outgoing)
            else:
                links,errors=air_links(comp,flight,all_poses,p,outgoing)
            ends.append(links)
            findings.extend(errors)
        stages["endpoint_attachment_and_independent_audit_s"]+=perf_counter()-tick
        tick=perf_counter()
        objectives=("distance","rotation")
        main=route_modes(all_poses,all_motions,*ends,objectives)
        solo={}
        for name,native in (("ground",gg),("flight",ff)):
            anchors=[[link for link in e if link[0] in node_modes[name]] for e in ends]
            solo[name]=(main if combined is None else route_modes(*native,*anchors,objectives)) if all(anchors) else {
                obj:{"reachable":False} for obj in objectives}
        ground_first=solo["ground"]["distance"] if solo["ground"]["distance"]["reachable"] else main["distance"]
        stages["query_search_s"]+=perf_counter()-tick
        tick=perf_counter()
        pure_ground=all(m is Move.WALK for m in q.moves)
        pure_air=all(m is Move.FLY for m in q.moves)
        direct=None
        if pure_air:
            a,b=q.waypoints[0],q.waypoints[-1]
            direct=check_fly_motion(comp.world,a,b,flight.config.clearance_m).valid
            if direct != (comp.f_ref.check(a,b) is None):
                findings.append(f"direct flight reference disagrees: {q.name}")
        witness=classify(comp.env,comp,ground,q)
        expected_reference={"feasible":None,"physical_infeasible":"physical","unobserved":"observation",
                            "blocked_motion":"physical"}[q.expected]
        if (witness[0] if witness else None)!=expected_reference:
            fixture_notes.append(dict(query=q.name,expected=q.expected,witness=witness))
        restricted=(solo["ground"]["distance"] if pure_ground else solo["flight"]["distance"] if pure_air
                    else main["distance"])
        if q.expected=="physical_infeasible" and (restricted["reachable"] or direct):
            findings.append(f"crossed physically infeasible control: {q.name}")
        # These held-out unknown controls explicitly censor an endpoint or an entire band.
        if q.expected=="unobserved" and (restricted["reachable"] or direct):
            findings.append(f"crossed full unknown control: {q.name}")
        outcome=("reached_alternate_mode" if main["distance"]["reachable"] and not restricted["reachable"]
                 and q.expected in {"physical_infeasible","unobserved"} else
                 "reached" if main["distance"]["reachable"] else
                 q.expected if q.expected!="feasible" else
                 "endpoint_attachment_missing" if not all(ends) else "roadmap_disconnected")
        rows.append(dict(query=q.name,expected=q.expected,witness=witness,outcome=outcome,
                         required_transition=not (pure_ground or pure_air),
                         distance_first=main["distance"],rotation_first=main["rotation"],ground_first=ground_first,
                         ground_only=solo["ground"],flight_only=solo["flight"],direct=direct))
        stages["witness_and_direct_audit_s"]+=perf_counter()-tick
    return rows,findings,fixture_notes,dict(stages)


def native_stats(comp,build,mode,profile,method):
    if mode=="ground":
        options,details=resolve(method,profile,comp.gc)
        return dict(settings=options,calibration=details,valid_area_m2=comp.gc[0].valid_area_m2,
                    positions=len({(s.x_m,s.y_m,s.z_m) for s in build.states.values()}),
                    states=len(build.states),edges=sum(len(e) for e in build.outgoing.values()),
                    attempts=getattr(build,"sampling_attempts",None),
                    checks=build.forward_candidate_checks if hasattr(build,"forward_candidate_checks") else len(build.walk_motions))
    volume=comp.fc[0]
    return dict(settings=asdict(build.config),valid_volume_m3=volume.valid_m3,
                positions=len(build.graph.nodes),states=len(build.graph.nodes),edges=len(build.graph.edges),
                attempts=len(build.samples),checks=len(build.motions))


def native_jobs(out,part,comp,modes,gp,fp,methods,seeds,scope):
    records={}
    for method,mode in modes:
        for seed in dict.fromkeys(0 if method in {"h4","local_lattice"} else s for s in seeds):
            key=(mode,method,seed)
            cache=comp.g if mode=="ground" else comp.f
            routine=comp.ground if mode=="ground" else comp.flight
            parts={}
            if (method,seed) in cache:
                build=routine(method,seed,parts)
                write(out,"reuse.jsonl",dict(part=part,scope=scope,mode=mode,method=method,seed=seed,
                                            reason="identical native layer in replay"))
            else:
                build,timing=timed(out,part,f"{scope}/{mode}/{method}/{seed}",lambda:routine(method,seed,parts))
                tick=perf_counter()
                if mode=="ground":
                    checks=(audit_heading_graph,audit_lattice_candidate_policy) if method=="h4" else (
                        audit_heading_prm,audit_prm_candidate_policy)
                    findings=[r for check in checks for r in check(comp.env,comp.world,build,safety=comp.g_ref)]
                    comp.g_checks[id(build)]=findings
                else:
                    findings=audit_flight(build,comp.f_ref)
                    comp.f_checks[id(build)]=findings
                rt=perf_counter()-tick
                p=(gp if mode=="ground" else fp)[method]
                write(out,"native.jsonl",dict(part=part,scope=scope,fixture=comp.env.name, mode=mode,method=method,seed=seed,
                    timing=timing,parts=parts,audit_s=rt,findings=findings,retained_bytes=retained_bytes(build),
                    **native_stats(comp,build,mode,p,method)))
                if findings:
                    raise RuntimeError(f"independent native audit {scope}/{method}: {findings[:2]}")
            records[key]=build
    return records


def compose_publish(comp,ground,flight,policy):
    env=comp.env
    graph=compose(comp.world,ground,flight,policy,env.config.takeoff,env.config.land)
    pub=Publisher()
    pub.begin(0)
    return graph,pub.commit(graph,0),pub


def candidate_jobs(out,part,comp,records,config,choices,seeds,mode,scope,*,replay_stage=False):
    shared={}
    for label,(g,f) in choices.items():
        for seed in seeds:
            gk=("ground",g,0 if g=="h4" else seed) if mode!="flight" else None
            fk=("flight",f,0 if f=="local_lattice" else seed) if mode!="ground" else None
            key=(gk,fk)
            if key not in shared:
                ground=records.get(gk)
                flight=records.get(fk)
                audit=[]
                timing=None
                if mode=="combined":
                    (graph,rev,pub),timing=timed(out,part,f"{scope}/compose/{label}/{seed}",
                                                lambda:compose_publish(comp,ground,flight,config))
                    tick=perf_counter()
                    audit=audit_composition(comp.env,comp.world,graph,ground,flight,config,
                                            comp.env.config.takeoff,comp.env.config.land,comp.f_ref)
                    audit_s=perf_counter()-tick
                    kept=retained_bytes(comp.world,graph,ground,flight,rev,pub._nodes,pub._edges)
                    poses=graph.poses
                    moves=Counter(e.movement.value for e in graph.motions)
                else:
                    graph=None
                    audit_s=0.
                    kept=retained_bytes(comp.world,ground,flight)
                    poses,arcs=ground_arcs(ground) if ground is not None else fly_arcs(flight)
                    moves=Counter(e.movement.value for e in arcs)
                queries,findings,fixture_notes,stages=evaluate(comp,ground,flight,graph)
                details=dict(part=part,scope=scope,fixture=comp.env.name,mode=mode,candidate=label,seed=seed,
                             native_ground=gk,native_flight=fk,assembly=timing,retained_bytes=kept,
                             nodes=dict(Counter(p[-1].value for p in poses)),edges=dict(moves),
                             queries=queries,safety_findings=audit+findings,fixture_notes=fixture_notes,
                             audit_s=audit_s,**stages)
                shared[key]=(details,graph)
            details,graph=shared[key]
            reused=(details["candidate"],details["seed"])!=(label,seed)
            copy=details|dict(candidate=label,seed=seed,
                equivalent_to=[details["candidate"],details["seed"]] if reused else None)
            if reused:
                copy["assembly"]=None
            write(out,"references.jsonl" if replay_stage else "static.jsonl",copy)
            if copy["safety_findings"]:
                raise RuntimeError(f"independent composition/query audit {scope}/{label}: {copy['safety_findings'][:2]}")
    return {key:(r,graph) for key,(r,graph) in shared.items()}


def active_modes(choices,mode):
    return list(dict.fromkeys((method,kind) for g,f in choices.values() for method,kind in
                              ((g,"ground"),(f,"flight")) if mode in (kind,"combined")))


def snapshots(base):
    low,high=base.air_truth.bounds.lower,base.air_truth.bounds.upper
    mid=(low[0]+high[0])/2
    air=region("unobserved crossing",(mid-.25,low[1],low[2]),(mid+.25,high[1],high[2]))
    ground=region("unobserved right extent",(high[0]-.875,low[1]),(high[0],high[1]))
    floor=region("localized floor rise",(1.,.25),(1.375,.625))
    shelf=region("new overhead shelf",(.75,.25,.5),(1.5,.875,1.125))
    obscured=replace(base,name=base.name+"_censored",ground_hidden=(ground,),air_hidden=(air,),
        queries=tuple(replace(q,expected="unobserved") if q.name=="walk_fly_walk" else q for q in base.queries))
    raised=replace(base,name=base.name+"_raised",relief=Relief(patches=((floor.box,.015),)))
    altered=replace(raised,name=base.name+"_shelf",air_truth=replace(base.air_truth,
                   obstacles=(*base.air_truth.obstacles,shelf)))
    return obscured,base,altered,raised,base,base


def component_key(g,f,seed):
    return (("ground",g,0 if g=="h4" else seed),("flight",f,0 if f=="local_lattice" else seed))


def run_replay(out,part,base,choices,gp,fp,policy,seed,shared_snapshot):
    base_comp,base_native,base_cases=shared_snapshot
    frames=snapshots(base)
    engines={label:maintainer(g,f,seed,policy,gp,fp,base) for label,(g,f) in choices.items()}
    high={label:(-1,-1) for label in choices}
    previous={}
    for i,env in enumerate(frames):
        scope=f"{part}/replay/{i}"
        if i in (1,4,5):
            comp,records,full=shared_snapshot
            write(out,"reuse.jsonl",dict(part=part,scope=scope,source=f"{part}/static/{base.name}",
                                        reason="identical complete snapshot and constraints"))
        else:
            comp=Components(env,env.observed_world(),gp,fp)
            if i==3:
                assert comp.world.geometry==prior_comp.world.geometry
                assert np.array_equal(comp.world.occupancy,prior_comp.world.occupancy)
                assert np.array_equal(comp.world.elevation_m,prior_comp.world.elevation_m,equal_nan=True)
                assert comp.world.airspace.geometry==base_comp.world.airspace.geometry
                assert np.array_equal(comp.world.airspace.occupancy,base_comp.world.airspace.occupancy)
                assert env.relief==prior_comp.env.relief and env.ground_truth==prior_comp.env.ground_truth
                assert env.air_truth==base_comp.env.air_truth and env.air_hidden==base_comp.env.air_hidden
                assert env.config==prior_comp.env.config==base.config
                comp.gc,comp.fc=prior_comp.gc,base_comp.fc
                comp.g.update(prior_comp.g)
                comp.f.update({k:replace(v,world=comp.world) for k,v in base_comp.f.items()})
            records=native_jobs(out,part,comp,active_modes(choices,"combined"),gp,fp,
                                choices,(seed,),scope)
            full=candidate_jobs(out,part,comp,records,policy,choices,(seed,),"combined",scope,replay_stage=True)
        prior_comp=comp
        for label,(g,f) in choices.items():
            engine=engines[label]
            c=env.config
            updated,timing=timed(out,part,f"{scope}/incremental/{label}",lambda:engine.update(
                comp.world,c.walk,c.fly_clearance_m,c.takeoff,c.land,map_revision=i))
            keys=component_key(g,f,seed)
            reference,graph=full[keys]
            ng,nf=(records[k] for k in keys)
            same=(graph==updated.graph and ng==updated.ground and nf.graph==updated.flight.graph
                  and nf.config==updated.flight.config and np.array_equal(comp.fc[0].valid_xyz,updated.context[0].valid_xyz)
                  and np.array_equal(comp.fc[1].radii_m,updated.context[1].radii_m)
                  and np.array_equal(comp.fc[1].pair_probability,updated.context[1].pair_probability))
            if not same:
                write(out,"failures.jsonl",dict(part=part,scope=scope,candidate=label,reason="incremental graph or calibration differs"))
                raise RuntimeError(f"incremental equivalence failed {scope}/{label}")
            if label in previous:
                verify_ids(previous[label],updated.revision,high[label])
            high[label]=(max(high[label][0],max(updated.revision.states,default=-1)),
                         max(high[label][1],max(updated.revision.edges,default=-1)))
            if i==5:
                assert updated.work["noop"] and updated.revision.number==previous[label].number
            previous[label]=updated.revision
            assert engine.snapshot is updated.revision
            opts,details=resolve(g,gp[g],engine.ground._context)
            inc_mem=retained_bytes(comp.world,updated,engine._safety,engine._streams,engine.publisher._nodes,
                engine.publisher._edges,engine.ground._entries,engine.ground._prefix,engine.ground._candidate_index,
                engine.ground._context,engine.ground._current,engine.ground._state_ids,engine.ground._edge_ids)
            write(out,"replay.jsonl",dict(part=part,scope=scope,candidate=label,seed=seed,step=i,timing=timing,
                parts=updated.timings,work=updated.work,match=True,id_stable=True,
                query_inputs_equal=True,queries=reference["queries"],full_reference_scope=reference["scope"],
                update_retained_bytes=inc_mem, reference_retained_bytes=reference["retained_bytes"],
                poses=reference["nodes"],edges=reference["edges"],ground=opts,
                valid_area_m2=engine.ground._context[0].valid_area_m2,flight=asdict(updated.flight.config),
                valid_volume_m3=updated.context[0].valid_m3))


def probes(out,part,plan,env,choices,gp,fp,policy):
    world=env.observed_world()
    seed=plan["cold_and_peak_seed"]
    for label in plan["cold_and_peak_candidates"]:
        if label not in choices:
            continue
        g,f=choices[label]
        for kind in ("cold","peak"):
            comp=Components(env,world,gp,fp)
            pub=Publisher()
            basic=dict(part=part,candidate=label,kind=kind,fixture=env.name,seed=seed)
            if kind=="peak":
                tracemalloc.start()
            try:
                (graph,ground,flight,rev,parts),timing=timed(out,part,f"{part}/probe/{label}/{kind}",
                                                           lambda:comp.full(g,f,seed,policy,pub,0))
                if kind=="peak":
                    current,peak=tracemalloc.get_traced_memory()
                    basic.update(peak_traced_bytes=peak,current_traced_bytes=current)
            finally:
                if kind=="peak":
                    tracemalloc.stop()
            write(out,"probes.jsonl",basic|dict(timing=timing,parts=parts,poses=len(graph.poses),
                retained_bytes=retained_bytes(world,graph,ground,flight,rev,pub._nodes,pub._edges)))


def run(out,part):
    out.mkdir(parents=True,exist_ok=True)
    plan=json.loads(PLAN.read_text())
    plan_digest=hashlib.sha256(PLAN.read_bytes()).hexdigest()
    for name,digest in plan["frozen_input_sha256"].items():
        if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest:
            raise ValueError(f"changed frozen profile: {name}")
    gate=out/"campaign_plan.sha256"
    if gate.exists() and gate.read_text().strip()!=plan_digest:
        raise ValueError("held-out campaign plan changed")
    gate.write_text(plan_digest+"\n")
    if part=="B" and not (out/"part_A_complete.json").exists():
        raise ValueError("Part A must complete before Part B")
    done=out/f"part_{part}_complete.json"
    if done.exists():
        print(done.read_text(),flush=True)
        return
    labels="ABCDEFGHI" if part=="A" else "J"
    choices={a:plan["combinations"][a] for a in labels}
    policy=TransitionPolicy(**plan["transitions"])
    gp,fp=plan["frozen_ground"],plan["frozen_flight"]
    inventory=list(environments(splits=(plan["split"],)))
    declared={"flight_assisted","takeoff_regions","landing_regions"}
    kinds={e.name:"ground" if e.air_truth is None else "combined" if e.family in declared else "flight"
           for e in inventory}
    assert Counter(kinds.values())==plan["expected_modes"] and len(kinds)==plan["all_applicable_fixtures"]
    already={r["fixture"] for r in recover_records(out/"checkpoints.jsonl") if r["part"]==part}
    write(out,"execution.jsonl",dict(part=part,plan_sha256=plan_digest,
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),fixtures=kinds,
        operation_start=len(recover_records(out/"operations.jsonl"))))
    for idx,env in enumerate(inventory,1):
        if env.name in already:
            continue
        scope=f"{part}/static/{env.name}"
        mode=kinds[env.name]
        comp=Components(env,env.observed_world(),gp,fp)
        native=native_jobs(out,part,comp,active_modes(choices,mode),gp,fp,choices,plan["static_seeds"],scope)
        cases=candidate_jobs(out,part,comp,native,policy,choices,plan["static_seeds"],mode,scope)
        if env.name==plan["replay_base"]:
            run_replay(out,part,env,choices,gp,fp,policy,plan["replay_seed"],(comp,native,cases))
            probes(out,part,plan,env,choices,gp,fp,policy)
        write(out,"checkpoints.jsonl",dict(part=part,fixture=env.name,mode=mode))
        if idx in (10,20,30) or idx==len(inventory):
            print(f"Mission 7{part}: {idx}/{len(inventory)} fixture checkpoints",flush=True)
    checks={r["fixture"] for r in recover_records(out/"checkpoints.jsonl") if r["part"]==part}
    assert checks==set(kinds)
    count=sum(r.get("phase")==part for r in recover_records(out/"operations.jsonl"))
    done.write_text(json.dumps(dict(part=part,fixtures=len(checks),operations=count,
                               plan_sha256=plan_digest),indent=2)+"\n")
    print(done.read_text(),flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,default=OUTPUT)
    parser.add_argument("--part",choices=("A","B"),required=True)
    args=parser.parse_args()
    run(args.output,args.part)
