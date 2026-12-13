"""Paired Mission 6 comparison with a durable timed-operation ledger."""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import fcntl
import hashlib
from itertools import product
import json
import math
import os
from pathlib import Path
import platform
from statistics import median
from time import perf_counter, process_time

import numpy as np
import scipy

from m4_planning_core.flight_graph import FlightConfig, FlightMethod, build_flight_graph
from m4_planning_core.flight_reference import FlightReference, audit_flight
from m4_planning_core.fly_validation import check_fly_motion
from m4_planning_core.graph import MovementType, NodeMode
from m4_planning_core.heading_lattice import heading_attachments
from m4_planning_core.heading_reference import (audit_attachment, audit_heading_graph, audit_heading_prm,
    audit_lattice_candidate_policy, audit_prm_candidate_policy, snapshot_safety)
from m4_planning_core.heading_validation import HeadingGroundState
from m4_planning_core.incremental_ground import GroundMaintainer
from m4_planning_core.incremental_multimodal import MultimodalMaintainer, flight_context
from m4_planning_core.mission1_environments import Relief, environments, region
from m4_planning_core.mission1_oracle import motion_verdict, witness_verdict
from m4_planning_core.multimodal_heading import (Publisher, TransitionPolicy, compose, fly_pose, ground_pose,
    motion)
from m4_planning_core.multimodal_heading_reference import audit_composition, audit_vertical
from scripts.benchmark_mission1 import _build, _ground_settings, _lexicographic_predecessors
from scripts.close_ground_mission3c_2 import retained_bytes
from scripts.optimize_flight_mission5 import inventory, resolve as flight_resolve
from scripts.optimize_ground_mission3b import context, recover_records, resolve, signature, write_json


GROUND=("heading_halton_radius","heading_halton_backfill","h4")
FLIGHT=("local_lattice","halton_radius","uniform_backfill")
SEEDS=(43,59)
PANEL=("flight_assisted_development","clutter_optimization","multiroom_development","uneven_surface_development",
       "takeoff_regions_development","ceiling_height_development","overhead_obstacle_development",
       "unknown_air_development","air_partition_development")
REFINE=("flight_assisted_development","landing_regions_optimization")
CONFIRM=("flight_assisted_optimization","landing_regions_optimization")
BASE=TransitionPolicy()
PROFILES=(BASE,TransitionPolicy(.55,.625,.75,4),TransitionPolicy(1.0,1.0,1.0,8))
HARD_BUDGET=300
OUTPUT=Path("artifacts/mission_6")
ROOT=Path(__file__).resolve().parents[1]


def fixtures():
    result={e.name:e for e in environments(splits=("development","optimization"))}
    result.update(inventory())
    return result


def replay():
    env=fixtures()["flight_assisted_development"]
    lo,hi=env.air_truth.bounds.lower,env.air_truth.bounds.upper
    mid=(lo[0]+hi[0])/2
    unknown=region("unobserved crossing",(mid-.25,lo[1],lo[2]),(mid+.25,hi[1],hi[2]))
    # A small floor patch away from the witness changes support and pose IDs.
    patch=region("localized floor rise",(1.,.25),(1.375,.625))
    # A shelf away from the witness changes a subset of staging columns.
    shelf=region("new overhead shelf",(.75,.25,.5),(1.5,.875,1.125))
    obscured=replace(env,air_hidden=(unknown,),
      queries=tuple(replace(q,expected="unobserved") if q.name=="walk_fly_walk" else q for q in env.queries))
    raised=replace(env,relief=Relief(patches=((patch.box,.015),)))
    altered=replace(raised,air_truth=replace(env.air_truth,obstacles=(*env.air_truth.obstacles,shelf)))
    return obscured,env,altered,raised,env,env


def hashes():
    files=sorted((ROOT/"m4_planning_core").glob("*.py"))
    files += [ROOT/"scripts"/f"{name}.py" for name in ("benchmark_mission6","benchmark_mission1","benchmark_mission4",
              "optimize_ground_mission3b","optimize_flight_mission5","close_ground_mission3c_2")]
    return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}


def recipes():
    g=ROOT/"artifacts/mission_3b_ground/selected.json"
    f=ROOT/"artifacts/mission_5_flight/selected.json"
    gd={r["algorithm"]:r["recommended"]["profile"] for r in json.loads(g.read_text())
        if (r["algorithm"]=="h4" and r["strategy"]=="fixed") or
        (r["algorithm"] in GROUND[:2] and r["strategy"]=="adaptive")}
    fd={r["method"]:r["recommended"]["profile"] for r in json.loads(f.read_text())
        if r["method"] in FLIGHT and r["strategy"]=="adaptive"}
    assert set(gd)==set(GROUND) and set(fd)==set(FLIGHT)
    return gd,fd,{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (g,f)}


def add(stream,row):
    stream.write(json.dumps(row,allow_nan=False)+"\n")
    stream.flush()
    os.fsync(stream.fileno())


def timed(output,key,fn):
    with (output/"operations.jsonl").open("a+",encoding="utf-8") as f:
        fcntl.flock(f,fcntl.LOCK_EX)
        f.seek(0)
        index=sum(1 for _ in f)
        if index>=HARD_BUDGET:
            raise RuntimeError("timed operation budget reached")
        add(f,{"operation":index+1,"job":key})
    tick,cpu=perf_counter(),process_time()
    value=fn()
    return value,{"wall_s":perf_counter()-tick,"cpu_s":process_time()-cpu}


class Components:
    """Snapshot-local caches. Full replay baselines use a clean instance."""
    def __init__(self, env, world, gp, fp):
        self.env,self.world,self.gp,self.fp=env,world,gp,fp
        self.g={}
        self.f={}
        self.gc=self.fc=None
        self.g_checks={}
        self.f_checks={}
        self.g_ref=snapshot_safety(env,world)
        self.f_ref=FlightReference(env,world,env.config.fly_clearance_m)

    def ground(self, name, seed, times):
        key=(name,0 if name=="h4" else seed)
        if key in self.g:
            times["ground_reused"]=True
            return self.g[key]
        tick=perf_counter()
        if self.gc is None:
            self.gc=context(self.env,self.world)
            times["ground_calibration_s"]=perf_counter()-tick
        tick=perf_counter()
        opts,_=resolve(name,self.gp[name],self.gc)
        times["ground_resolution_s"]=perf_counter()-tick
        tick=perf_counter()
        build,_=_build(self.env,self.world,name,seed,opts)
        times["ground_build_s"]=perf_counter()-tick
        self.g[key]=build
        return build

    def flight(self,name,seed,times):
        key=(name,0 if name=="local_lattice" else seed)
        if key in self.f:
            times["flight_reused"]=True
            return self.f[key]
        tick=perf_counter()
        if self.fc is None:
            self.fc=flight_context(self.world,self.env.config.fly_clearance_m)
            times["flight_calibration_s"]=perf_counter()-tick
        tick=perf_counter()
        cfg,_=flight_resolve(self.world,self.env.config.fly_clearance_m,
            FlightMethod(name),seed,self.fp[name],self.fc) if self.world.airspace is not None else (
            # The flight builder returns an empty graph without aerial evidence.
            FlightConfig(
                self.env.config.fly_clearance_m,seed=seed),{})
        times["flight_resolution_s"]=perf_counter()-tick
        tick=perf_counter()
        build=build_flight_graph(self.world,cfg,name)
        times["flight_build_s"]=perf_counter()-tick
        self.f[key]=build
        return build

    def full(self,g,f,seed,policy,publisher,revision):
        times={}
        ground=self.ground(g,seed,times)
        flight=self.flight(f,seed,times)
        tick=perf_counter()
        graph=compose(self.world,ground,flight,policy,self.env.config.takeoff,self.env.config.land)
        times["compose_s"]=perf_counter()-tick
        tick=perf_counter()
        publisher.begin(revision)
        published=publisher.commit(graph,revision)
        times["publication_s"]=perf_counter()-tick
        return graph,ground,flight,published,times

    def audit(self,graph,ground,flight,policy):
        a,b=id(ground),id(flight)
        if a not in self.g_checks:
            if hasattr(ground,"headings"):
                checks=(audit_heading_graph,audit_lattice_candidate_policy)
            else:
                checks=(audit_heading_prm,audit_prm_candidate_policy)
            self.g_checks[a]=[item for check in checks for item in check(
                self.env,self.world,ground,safety=self.g_ref)]
        if b not in self.f_checks:
            self.f_checks[b]=audit_flight(flight,self.f_ref)
        return self.g_checks[a]+self.f_checks[b]+audit_composition(
            self.env,self.world,graph,ground,flight,policy,self.env.config.takeoff,self.env.config.land,self.f_ref)


def ground_links(comp, ground, endpoint, yaw, outgoing):
    pose=HeadingGroundState(*endpoint,yaw)
    result,errors=[],[]
    for link in heading_attachments(comp.world,ground,pose,outgoing=outgoing,max_distance_m=.8):
        bad=audit_attachment(comp.env,comp.world,ground,pose,link,outgoing=outgoing,max_distance_m=.8,safety=comp.g_ref)
        if bad:
            errors.append(bad)
        else:
            state=ground.states[link.node_id]
            a,b=(pose,state) if outgoing else (state,pose)
            result.append((ground_pose(state),tuple(motion(
                ground_pose(s.source),ground_pose(s.target),s.motion,
                math.remainder(s.target.yaw_rad-s.source.yaw_rad,math.tau))
                for s in link.directed_steps(a,b))))
    return result,errors


def air_links(comp,flight,poses,point,outgoing):
    result,errors=[],[]
    clearance=flight.config.clearance_m
    if not check_fly_motion(comp.world,point,point,clearance).valid:
        if comp.f_ref.check(point,point) is None:
            errors.append("flight endpoint reference disagrees")
        return result,errors
    for p in poses:
        if p[-1] is not NodeMode.FLY or math.dist(point,p[:3])>flight.config.attachment_radius_m:
            continue
        a,b=(fly_pose(point),p) if outgoing else (p,fly_pose(point))
        safe=check_fly_motion(comp.world,a[:3],b[:3],clearance).valid
        if safe != (comp.f_ref.check(a[:3],b[:3]) is None):
            errors.append("flight query link reference disagrees")
        elif safe:
            result.append((p,(motion(a,b,MovementType.FLY),) if a!=b else ()))
    return result,errors


def route(poses,moves,start,goal,mode):
    ids={p:i for i,p in enumerate(poses)}
    source,target=len(ids),len(ids)+1
    arcs={(ids[e.source],ids[e.target]):(e,) for e in moves}
    arcs.update({(source,ids[p]):es for p,es in start})
    arcs.update({(ids[p],target):es for p,es in goal})
    if mode=="ground_first":
        # Try a directed WALK-only search first. Both route variants are exposed.
        walks={k:edges for k,edges in arcs.items() if all(e.source[-1] is NodeMode.WALK
                                                       and e.target[-1] is NodeMode.WALK for e in edges)}
        # Empty virtual aliases for FLY endpoints must not enter this search.
        walks={k:es for k,es in walks.items()
               if all(poses[i][-1] is NodeMode.WALK for i in k if i not in (source,target))}
        eligible=(walks,arcs)
    else:
        eligible=(arcs,)
    for subset in eligible:
        w={k:tuple((e.length_m,e.movement.value,e.turn_rad) for e in group) for k,group in subset.items()}
        prev=_lexicographic_predecessors(w,source,target,"distance")
        if prev is not None:
            break
    if prev is None:
        return {"reachable":False}
    used=[]
    i=target
    while i!=source:
        j=prev[i]
        used.extend(arcs[j,i])
        i=j
    return {"reachable":True,"distance_m":math.fsum(e.length_m for e in used),
            "ground_m":math.fsum(e.length_m for e in used if e.source[-1] is e.target[-1] is NodeMode.WALK),
            "flight_m":math.fsum(e.length_m for e in used if e.movement is MovementType.FLY),
            "transition_m":math.fsum(e.length_m for e in used if e.source[-1]!=e.target[-1]),
            "rotation_rad":math.fsum(abs(e.turn_rad) for e in used),
            "ascent_m":math.fsum(max(e.delta_z_m,0.) for e in used),
            "descent_m":math.fsum(max(-e.delta_z_m,0.) for e in used),
            "transitions":sum(e.source[-1]!=e.target[-1] for e in used),"actions":len(used)}


def evaluate(comp,graph,ground,flight,*,timing=None):
    findings=[]
    route_s=0.
    outputs=[]
    for q in comp.env.queries:
        starts,ends=[],[]
        solo_start,solo_end=[],[]
        flight_poses=tuple(fly_pose((n.x_m,n.y_m,n.z_m)) for n in flight.graph.nodes.values())
        pure_walk=all(m is MovementType.WALK for m in q.moves)
        pure_fly=all(m is MovementType.FLY for m in q.moves)
        for index,outgoing,group,solo in ((0,True,starts,solo_start),(-1,False,ends,solo_end)):
            endpoint=q.waypoints[index]
            movement=q.moves[index]
            walking=(movement is MovementType.WALK or
                     (movement is MovementType.TAKEOFF if outgoing else movement is MovementType.LAND))
            if walking:
                a,b=q.waypoints[:2] if outgoing else q.waypoints[-2:]
                links,errors=ground_links(comp,ground,endpoint,math.atan2(b[1]-a[1],b[0]-a[0]),outgoing)
                solo.extend(links)
            else:
                links,errors=air_links(comp,flight,graph.poses,endpoint,outgoing)
                solo.extend(link for link in links if link[0] in flight_poses)
            group.extend(links)
            findings.extend(errors)
        search_start=perf_counter()
        shortest=route(graph.poses,graph.motions,starts,ends,"distance")
        first=route(graph.poses,graph.motions,starts,ends,"ground_first")
        ground_only=(route(graph.poses,tuple(e for e in graph.motions
                    if e.source[-1] is e.target[-1] is NodeMode.WALK),solo_start,solo_end,"distance")
                     if all(group and all(p[-1] is NodeMode.WALK for p,_ in group)
                            for group in (solo_start,solo_end)) else {"reachable":False})
        base_flight={motion(fly_pose((flight.graph.nodes[e.source_id].x_m,flight.graph.nodes[e.source_id].y_m,
                                      flight.graph.nodes[e.source_id].z_m)),
                            fly_pose((flight.graph.nodes[e.target_id].x_m,flight.graph.nodes[e.target_id].y_m,
                                      flight.graph.nodes[e.target_id].z_m)),MovementType.FLY)
                     for e in flight.graph.edges.values()} if pure_fly else ()
        flight_only=route(flight_poses,base_flight,solo_start,solo_end,"distance") if pure_fly else None
        route_s+=perf_counter()-search_start
        direct=None
        direct_route=None
        if pure_fly:
            a,b=q.waypoints[0],q.waypoints[-1]
            direct=check_fly_motion(comp.world,a,b,flight.config.clearance_m).valid
            if direct != (comp.f_ref.check(a,b) is None):
                findings.append("direct baseline reference disagrees")
            if direct:
                direct_route={"reachable":True,"distance_m":math.dist(a,b),
                              "ascent_m":max(0.,b[2]-a[2]),"descent_m":max(0.,a[2]-b[2]),
                              "actions":int(a!=b)}
        if comp.env.relief.patches and any(m in (MovementType.TAKEOFF,MovementType.LAND) for m in q.moves):
            witness=None
            for a,b,kind in zip(q.waypoints,q.waypoints[1:],q.moves):
                if kind in (MovementType.TAKEOFF,MovementType.LAND):
                    walk,air,lim=(a,b,comp.env.config.takeoff) if kind is MovementType.TAKEOFF else (b,a,comp.env.config.land)
                    if not audit_vertical(comp.env,comp.world,walk,air,ground.config,lim,comp.f_ref):
                        witness=("physical","transition witness audit")
                else:
                    witness=motion_verdict(comp.env,kind,a,b)
                if witness:
                    break
        else:
            witness=witness_verdict(comp.env,q)
        restricted=(flight_only["reachable"] or direct if pure_fly else
                    ground_only["reachable"] if pure_walk else shortest["reachable"])
        control=q.expected in {"physical_infeasible","unobserved"}
        if control and restricted:
            findings.append(f"reached restricted control {q.name}")
        if (witness[0] if witness else None) != {"feasible":None,"physical_infeasible":"physical",
                                                 "unobserved":"observation","blocked_motion":"physical"}[q.expected]:
            findings.append(f"fixture witness not independently reproduced: {q.name}")
        outcome=("reached_alternate_mode" if control and shortest["reachable"] and not restricted else
                 "reached" if shortest["reachable"] else
                 q.expected if q.expected!="feasible" else
                 "endpoint_attachment" if not starts or not ends else
                 "transition_unavailable" if not (pure_fly or pure_walk) and
                  not any(e.source[-1]!=e.target[-1] for e in graph.motions) else "roadmap_disconnected")
        outputs.append(dict(query=q.name,expected=q.expected,witness=witness,outcome=outcome,
                            shortest=shortest,ground_first=first,ground_only=ground_only,
                            flight_only=flight_only,direct=direct,direct_route=direct_route,
                            flight_fast_path=direct_route or flight_only if pure_fly else None))
    if timing is not None:
        timing["route_search_s"]=route_s
    return outputs,findings


def row_metrics(comp,graph,ground,flight,policy):
    tick=perf_counter()
    audits=comp.audit(graph,ground,flight,policy)
    audit_s=perf_counter()-tick
    tick=perf_counter()
    timings={}
    queries,findings=evaluate(comp,graph,ground,flight,timing=timings)
    attachment_s=perf_counter()-tick-timings["route_search_s"]
    return dict(queries=queries,findings=audits+findings,audit_s=audit_s,**timings,
                endpoint_witness_and_attachment_s=attachment_s,
                poses=len(graph.poses),edges=dict(Counter(e.movement.value for e in graph.motions)),
                flight_samples=len(flight.samples),flight_checks=len(flight.motions),
                ground_checks=len(ground.walk_motions) if hasattr(ground,"walk_motions") else ground.forward_candidate_checks,
                ground_samples=ground.sampling_attempts if hasattr(ground,"sampling_attempts") else None,
                transition_checks=2*len(graph.pads),staging_checks=2*sum(len(p.attachments) for p in graph.pads),
                flight_volume_m3=comp.fc[0].valid_m3 if comp.fc else None,flight_settings=asdict(flight.config))


def static(output,phase,panel,picks,seeds,gp,fp):
    path=output/"comparison.jsonl"
    old={r["key"]:r for r in recover_records(path)}
    result=[]
    envs=fixtures()
    with path.open("a",encoding="utf-8") as stream:
        for name in panel:
            env=envs[name]
            comp=Components(env,env.observed_world(),gp,fp)
            for g,f,policy in picks:
                for seed in seeds:
                    key=signature((phase,name,g,f,asdict(policy),seed))
                    if key in old:
                        if old[key]["findings"]:
                            raise RuntimeError(f"unresolved findings for {name}/{g}/{f}")
                        result.append(old[key])
                        continue
                    pub=Publisher()
                    value,times=timed(output,key,lambda:comp.full(g,f,seed,policy,pub,0))
                    graph,ground,flight,published,parts=value
                    row=dict(key=key,phase=phase,fixture=name,split=env.split,ground=g,flight=f,seed=seed,
                             policy=asdict(policy),timing=times,parts=parts,
                             retained_bytes=retained_bytes(graph,ground,flight,published,pub._nodes,pub._edges),
                             **row_metrics(comp,graph,ground,flight,policy))
                    add(stream,row)
                    if row["findings"]:
                        raise RuntimeError(f'{name}/{g}/{f}: {row["findings"][:2]}')
                    result.append(row)
    return result


def score(rows):
    coverage=sum(q["shortest"]["reachable"] for r in rows for q in r["queries"] if q["expected"]=="feasible")
    Qo=[q["shortest"]["distance_m"] for r in rows for q in r["queries"]
        if q["expected"]=="feasible" and q["shortest"]["reachable"]]
    return (-coverage,median(Qo) if Qo else math.inf,median(r["timing"]["cpu_s"] for r in rows))


def pick(rows):
    groups={}
    for g,f in product(GROUND,FLIGHT):
        groups[g,f]=[r for r in rows if r["ground"]==g and r["flight"]==f]
    return sorted(groups,key=lambda k:(score(groups[k]),k))[:2]


def maintainer(g,f,seed,policy,gp,fp,env):
    def ground_resolve(world,checker,old):
        ctx=context(env,world,checker=checker,previous=old)
        opts,_=resolve(g,gp[g],ctx)
        return _ground_settings(env,world,g,seed,opts),ctx

    def aero_resolve(world,ctx,clearance):
        return flight_resolve(world,clearance,FlightMethod(f),seed,fp[f],ctx)[0]

    return MultimodalMaintainer(GroundMaintainer(g,seed,ground_resolve),f,aero_resolve,policy)


def verify_ids(before,current,high):
    if before is None:
        return
    for a,b,k,bound in ((before.states,current.states,lambda x:x,high[0]),
                        (before.edges,current.edges,lambda x:x[:2]+(x[2].movement,),high[1])):
        old={k(v):i for i,v in a.items()}
        new={k(v):i for i,v in b.items()}
        assert all(old[p]==new[p] for p in old.keys()&new.keys())
        assert all(new[p]>bound for p in new.keys()-old.keys())


def replay_run(output,selected,gp,fp):
    path=output/"replay.jsonl"
    older={r["key"]:r for r in recover_records(path)}
    out=[]
    with path.open("a",encoding="utf-8") as stream:
        for g,f,policy in selected:
            for seed in SEEDS:
                frames=replay()
                m=maintainer(g,f,seed,policy,gp,fp,frames[0])
                pub=Publisher()
                previous=None
                high=(-1,-1)
                for i,env in enumerate(frames):
                    env=replace(env,name=f"mission6_replay_{i}")
                    world=env.observed_world()
                    key=signature(("replay",g,f,seed,asdict(policy),i))
                    # Reconstruct private checkpoints on resume, with every
                    # executed reconstruction charged to the operation ledger.
                    updated,inc=timed(output,key+"/incremental",lambda:m.update(
                        world,env.config.walk,env.config.fly_clearance_m,env.config.takeoff,env.config.land,map_revision=i))
                    comp=Components(env,world,gp,fp)
                    (graph,ground,flight,revision,parts),full=timed(
                        output,key+"/full",lambda:comp.full(g,f,seed,policy,pub,i))
                    assert graph==updated.graph and ground==updated.ground and flight.graph==updated.flight.graph
                    assert set(revision.states.values())==set(updated.revision.states.values())
                    assert {v[2] for v in revision.edges.values()}=={v[2] for v in updated.revision.edges.values()}
                    if comp.fc is not None:
                        a,b=comp.fc,updated.context
                        assert np.array_equal(a[0].valid_xyz,b[0].valid_xyz) and a[0].valid_m3==b[0].valid_m3
                        assert np.array_equal(a[1].radii_m,b[1].radii_m) and np.array_equal(
                            a[1].pair_probability,b[1].pair_probability)
                        assert flight.config==updated.flight.config
                    verify_ids(previous,updated.revision,high)
                    previous=updated.revision
                    high=(max(high[0],max(previous.states,default=-1)),max(high[1],max(previous.edges,default=-1)))
                    metrics=row_metrics(comp,graph,ground,flight,policy)
                    kept=retained_bytes(world,graph,ground,flight,revision,pub._nodes,pub._edges)
                    cache=retained_bytes(world,updated,m._safety,m._streams,m.publisher._nodes,m.publisher._edges,
                                         m.ground._entries,m.ground._prefix,m.ground._candidate_index,m.ground._context,
                                         m.ground._current,m.ground._state_ids,m.ground._edge_ids)
                    assert not metrics["findings"],metrics["findings"][:3]
                    if key not in older:
                        row=dict(key=key,ground=g,flight=f,policy=asdict(policy),seed=seed,step=i,split=env.split,
                                 incremental=inc,full=full,inc_parts=updated.timings,full_parts=parts,work=updated.work,
                                 incremental_bytes=cache,full_bytes=kept,matched=True,**metrics)
                        add(stream,row)
                    else:
                        row=older[key]
                    out.append(row)
    return out


def run(output):
    output.mkdir(parents=True,exist_ok=True)
    gp,fp,frozen=recipes()
    envs=fixtures()
    manifest=dict(sources=hashes(),frozen=frozen,ground=gp,flight=fp,
                  profiles=[asdict(p) for p in PROFILES],panel=PANEL,refine=REFINE,confirm=CONFIRM,seeds=SEEDS,
                  fixtures={n:asdict(envs[n]) for n in sorted(set(PANEL+REFINE+CONFIRM))},
                  replay=[asdict(e) for e in replay()],planned=230,target=240,hard_budget=HARD_BUDGET,
                  runtime=[platform.python_version(),np.__version__,scipy.__version__])
    path=output/"manifest.json"
    if path.exists() and signature(json.loads(path.read_text()))!=signature(manifest):
        raise ValueError("manifest changed")
    write_json(path,manifest)
    panel=static(output,"common",PANEL,[(g,f,BASE) for g,f in product(GROUND,FLIGHT)],SEEDS,gp,fp)
    leading=pick(panel)
    print("Common panel complete",flush=True)
    tuning=static(output,"refine",REFINE,[(g,f,p) for g,f in leading for p in PROFILES],SEEDS[:1],gp,fp)
    selected=[(g,f,min(PROFILES,key=lambda p:score([r for r in tuning if
                    (r["ground"],r["flight"],r["policy"])==(g,f,asdict(p))])))
              for g,f in leading]
    write_json(output/"selected.json",[{"ground":g,"flight":f,"policy":asdict(p)} for g,f,p in selected])
    static(output,"confirm",CONFIRM,selected,SEEDS,gp,fp)
    print("Transition refinement and confirmation complete",flush=True)
    replay_run(output,selected,gp,fp)
    print("Replay complete",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,default=OUTPUT)
    args=parser.parse_args()
    run(args.output)
