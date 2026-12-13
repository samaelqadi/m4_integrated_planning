"""Bounded, resumable optimization of the seven observed-space flight roadmaps."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import hashlib
import json
import math
import os
from pathlib import Path
import platform
from statistics import median
from time import perf_counter, process_time
import tracemalloc

import numpy as np
import scipy

from m4_planning_core.flight_calibration import adaptive_flight_parameters, estimate_flight_volume, fit_flight_shape
from m4_planning_core.flight_graph import FlightConfig, FlightMethod, build_flight_graph, flight_query_links
from m4_planning_core.flight_reference import FlightReference, audit_flight
from m4_planning_core.graph import MovementType
from m4_planning_core.mission1_environments import Query, environments, region
from m4_planning_core.mission1_oracle import witness_verdict
from m4_planning_core.multimodal import _lattice, _xyz
from scripts.benchmark_mission1 import _lexicographic_predecessors
from scripts.benchmark_mission4 import cases, memory
from scripts.optimize_ground_mission3b import recover_records, signature, write_json


METHODS = tuple(m for m in FlightMethod if m is not FlightMethod.DIRECT)
STRATEGIES = ("fixed", "adaptive")
COARSE = ("open_air_development", "ceiling_height_development", "overhead_obstacle_development",
          "restricted_air_development")
REFINEMENT = ("overhead_obstacle_development", "vertical_detour_development", "progressive_window_development")
FINAL = ("open_air_optimization", "ceiling_height_optimization", "restricted_air_optimization",
         "vertical_detour_optimization", "low_ceiling_optimization", "air_partition_development",
         "unknown_air_development")
SEEDS = (7, 19)
FINAL_SEEDS = (43, 59)
LIMIT = 700
ROOT = Path(__file__).resolve().parents[1]


def inventory():
    result = {e.name:e for e in environments(splits=("development", "optimization")) if e.air_truth is not None}
    result.update({e.name:e for e in cases()})
    for split in ("development", "optimization"):
        env = result["flight_assisted_" + split]
        xmax, ymax, _ = env.air_truth.bounds.upper
        a, b = (.625, ymax/2, .25), (xmax-.625, ymax/2, .25)
        via = (a, (*a[:2], .75), (*b[:2], .75), b)
        name = "vertical_detour_" + split
        result[name] = replace(env, name=name, family="vertical_detour", queries=(
            Query("over_low_wall", via, (MovementType.FLY,)*3, "feasible", "Existing flight-assisted wall, flight only."),))
    env = result["unknown_air_development"]
    a, b = env.queries[0].waypoints
    # Reveal a strip above the still-unknown part of the original band.
    original = env.air_hidden[0].box
    hidden = region("still-censored band", original.lower, (*original.upper[:2], .625))
    via = (a, (*a[:2], 1.), (*b[:2], 1.), b)
    name = "progressive_window_development"
    result[name] = replace(env, name=name, family="progressive_window", air_hidden=(hidden,),
                           queries=(Query("over_remaining_unknown", via, (MovementType.FLY,)*3, "feasible",
                                          "The opened upper window has a known-safe witness."),))
    return result


def coarse_profiles(method, strategy):
    if method is FlightMethod.LATTICE:
        if strategy == "fixed":
            return [{"spacing":s,"ratio":r} for s,r in ((.375,1.5),(.5,1.75),(.8,1.5))]
        return [{"max_spacing":s,"span_factor":factor,"ratio":r}
                for s,factor,r in ((.5,1.,1.5),(.65,1.5,1.75),(.8,2.,1.5))]
    if strategy == "fixed":
        profiles = [{"n":n,"radius":r,"attempt_cap":a}
                    for n,r,a in ((32,1.35,192),(64,1.0,384),(96,.8,640))]
    else:
        profiles = [{"spacing":s,"degree":d,"cap":r,"attempt_cap":a,"model":model}
                    for s,d,r,a,model in ((.65,8,1.35,384,"shape"),(.5,6,1.35,640,"shape"),
                                          (.65,8,1.35,384,"sphere"))]
    for p,k,factor in zip(profiles, (4,8,12) if strategy=="fixed" else (6,8,6),
                          (2,2,3) if strategy=="fixed" else (2,2,2), strict=True):
        if method.value.endswith(("_knn","_backfill")):
            p["k"] = k
        if method.value.endswith("_backfill"):
            p["budget"] = k*factor
    return profiles


def calibration_context(world, clearance):
    tick = perf_counter()
    grid = world.airspace.geometry
    thickness = grid.upper_xyz_m[2] - grid.origin_xyz_m[2]
    # Use smaller vertical probes in low ceilings. Keep 3D quadrature bounded.
    pitch = grid.resolution_m/2 if thickness <= .75 else grid.resolution_m
    volume = estimate_flight_volume(world, clearance, probe_spacing_m=pitch)
    shape = fit_flight_shape(volume)
    runs = np.count_nonzero(volume.valid_xyz, axis=2)
    span = float(np.quantile(runs[runs>0], .25)*volume.pitch_xyz_m[2]) if runs.any() else 0.
    return volume, shape, span, perf_counter()-tick


def lattice_coverage(world, volume, pitch):
    if not volume.valid_m3:
        return 0
    origin = world.airspace.geometry.origin_xyz_m
    count = 0
    for p in _lattice(world.airspace.geometry, pitch):
        idx = tuple(min(n-1, int((v-o)/dx)) for v,o,dx,n in
                    zip(p,origin,volume.pitch_xyz_m,volume.valid_xyz.shape))
        count += bool(volume.valid_xyz[idx])
    return count


def resolve(world, clearance, method, seed, profile, context):
    volume, shape, span, _ = context
    base = FlightConfig(clearance, seed=seed)
    if method is FlightMethod.DIRECT:
        return replace(base,seed=0), {}
    if method is FlightMethod.LATTICE:
        pitch = profile.get("spacing")
        if pitch is None:
            nominal = min(profile["max_spacing"], max(.375, span * profile["span_factor"]))
            pitch = nominal
            if volume.valid_m3 and not lattice_coverage(world,volume,pitch):
                # An origin-anchored layer can miss all of a thin clear band.
                pitch = next((s for s in (.375,.5,.65,.8) if s<=profile["max_spacing"]
                              and lattice_coverage(world,volume,s)), nominal)
        return replace(base,seed=0,spacing_m=pitch,radius_m=pitch*profile["ratio"]), {
            "probe_vertical_span_m":span, "predicted_occupied_lattice_support":lattice_coverage(world,volume,pitch)}
    policy = {"k":profile.get("k",base.k),"check_budget":profile.get("budget",base.check_budget)}
    if "n" in profile:
        return replace(base,accepted_target=profile["n"],radius_m=profile["radius"],
                       attempts=profile["attempt_cap"],**policy), {}
    plan = adaptive_flight_parameters(volume,shape,spacing_m=profile["spacing"],target_degree=profile["degree"],
                                      radius_cap_m=profile["cap"],attempt_cap=profile["attempt_cap"])
    key = "shape_radius_m" if profile["model"] == "shape" else "sphere_radius_m"
    radius = plan[key]
    # A capped trial remains explicit even when the degree target cannot fit.
    # An empty valid-center estimate means no sampling under the adaptive policy.
    plan["radius_cap_fallback"] = radius is None and plan["accepted_target"] > 0
    return replace(base, accepted_target=plan["accepted_target"],radius_m=radius or profile["cap"],
                   attempts=plan["attempt_budget"],**policy),plan


def links_and_route(build, query):
    start, goal = query.waypoints[0],query.waypoints[-1]
    t=perf_counter()
    links = [flight_query_links(build, p, outgoing=outgoing) for p,outgoing in ((start,True),(goal,False))]
    nodes = list(build.graph.nodes.values())
    index = {n.id:i for i,n in enumerate(nodes)}
    source,target = len(nodes),len(nodes)+1
    xyz = [_xyz(n) for n in nodes]+[start,goal]
    arcs={(index[e.source_id],index[e.target_id]):((e.length_m,"FLY",0.),) for e in build.graph.edges.values()}
    accepted=[]
    for j, candidates in enumerate(links):
        count=0
        for i,d,verdict in candidates:
            if verdict is not None and not verdict.valid:
                continue
            key=(source,index[i]) if j==0 else (index[i],target)
            arcs[key]=((d,"FLY",0.),) if d else ()
            count+=1
        accepted.append(count)
    predecessor = _lexicographic_predecessors(arcs,source,target,"distance")
    if predecessor is None:
        route={"reachable":False,"distance_m":None,"ascent_m":None,"descent_m":None,"actions":None}
    else:
        steps=[]
        dest=target
        while dest!=source:
            prev=predecessor[dest]
            steps.append((prev,dest))
            dest=prev
        altitude=[xyz[b][2]-xyz[a][2] for a,b in steps]
        route={"reachable":True,"distance_m":math.fsum(arcs[step][0][0] for step in steps if arcs[step]),
               "ascent_m":math.fsum(d for d in altitude if d>0),
               "descent_m":-math.fsum(d for d in altitude if d<0),
               "actions":sum(bool(arcs[step]) for step in steps)}
    return route, links, accepted, perf_counter()-t


def audit_query(build, reference, query, links, route):
    findings=[]
    for p,candidates in zip((query.waypoints[0],query.waypoints[-1]),links,strict=True):
        expected={}
        if reference.check(p,p) is None:
            for n in build.graph.nodes.values():
                xyz=_xyz(n)
                distance=math.dist(p,xyz)
                if distance==0 or (build.method is not FlightMethod.DIRECT and
                                   distance<=build.config.attachment_radius_m):
                    expected[n.id]=(distance,reference.check(p,xyz) is None)
        actual={i:(d, verdict is None or verdict.valid) for i,d,verdict in candidates}
        if expected!=actual or len(actual)!=len(candidates):
            findings.append("endpoint candidate completeness, distance, or safety differs")
    witness=witness_verdict(reference.environment,query)
    expected={"feasible":None,"unobserved":"observation","physical_infeasible":"physical"}
    if (witness[0] if witness else None)!=expected[query.expected]:
        findings.append("incorrect fixture witness expectation")
    if route["reachable"] and query.expected in ("unobserved","physical_infeasible"):
        # This panel uses a full-width unknown band for the unobserved control.
        findings.append("reached the opposite side of a disconnected control")
    return findings


def journal(stream,row):
    stream.write(json.dumps(row,allow_nan=False)+"\n")
    stream.flush()
    os.fsync(stream.fileno())


def timed(build):
    return {"nodes":len(build.graph.nodes),"edges":len(build.graph.edges),"candidate_checks":len(build.motions),
            "retained_graph_bytes":memory(build),"sample_attempts":len(build.samples)}


def effective_config(method, config):
    settings=asdict(config)
    # Values not consumed by this method cannot distinguish two builds.
    if method in (FlightMethod.LATTICE, FlightMethod.DIRECT):
        settings={k:settings[k] for k in ("clearance_m","spacing_m","radius_m","attachment_radius_m")}
    return settings


def run_fixture(task):
    output, phase, name, jobs = task
    env=inventory()[name]
    assert env.split in ("development","optimization")
    world=env.observed_world()
    air=world.airspace
    digest=hashlib.sha256(air.occupancy.tobytes()+repr(air.geometry).encode()).hexdigest()
    clearance=env.config.fly_clearance_m
    ctx=calibration_context(world,clearance)
    reference=FlightReference(env,world,clearance)
    path=output/f"{name}.jsonl"
    rows=recover_records(path)
    done={r["job_id"] for r in rows}
    effective={r["effective"]:r for r in rows}
    current=[]
    with path.open("a",encoding="utf-8") as stream:
        for method,strategy,profile,seed in jobs:
            method=FlightMethod(method)
            ident=signature((phase,name,method,strategy,profile,seed))
            if ident in done:
                current.append(next(r for r in rows if r["job_id"]==ident))
                continue
            tick=perf_counter()
            config,cal=resolve(world,clearance,method,seed,profile,ctx)
            calibration_s=perf_counter()-tick
            key=signature((digest,method,effective_config(method,config)))
            if key in effective:
                old=effective[key]
                row=old.copy() | {"reused_from":old["job_id"]}
            else:
                query=env.queries[0]
                endpoints=(query.waypoints[0],query.waypoints[-1]) if method is FlightMethod.DIRECT else None
                wall,cpu=perf_counter(),process_time()
                build=build_flight_graph(world,config,method,endpoints=endpoints)
                build_wall,build_cpu=perf_counter()-wall,process_time()-cpu
                route,links,accepted,query_s=links_and_route(build,query)
                audit_start=perf_counter()
                findings=audit_flight(build,reference)+audit_query(build,reference,query,links,route)
                audit_s=perf_counter()-audit_start
                shortfall=(max(0,config.accepted_target-len(build.graph.nodes))
                           if method not in (FlightMethod.DIRECT,FlightMethod.LATTICE) else None)
                miss=(None if route["reachable"] or query.expected!="feasible" else
                      "direct_blocked" if method is FlightMethod.DIRECT else
                      "endpoint_attachment" if not all(accepted) else "roadmap_disconnected")
                row=timed(build) | {"findings":findings,"route":route,"expected":query.expected,
                     "attachment_counts":accepted,"attachment_checks":sum(v is not None for group in links for _,_,v in group),
                     "miss_reason":miss,"shortfall":shortfall,
                     "build_cpu_s":build_cpu,"build_wall_s":build_wall,"query_s":query_s,"audit_s":audit_s}
            row.update(job_id=ident,effective=key,phase=phase,fixture=name,split=env.split,method=method.value,
                       strategy=strategy,profile=profile,seed=seed,settings=asdict(config),calibration=cal,
                       volume_m3=ctx[0].valid_m3,probe_pitch_xyz_m=ctx[0].pitch_xyz_m,
                       calibration_context_s=ctx[-1],calibration_resolve_s=calibration_s,snapshot=digest)
            journal(stream,row)
            current.append(row)
            effective.setdefault(key,row)
    return current


def phase_jobs(output,phase,panel,assignments,seeds,workers):
    tasks=[]
    for name in panel:
        jobs=[(m,s,p,seed) for m,s,p in assignments
              for seed in (seeds[:1] if m in (FlightMethod.LATTICE,FlightMethod.DIRECT) else seeds)]
        tasks.append((output,phase,name,jobs))
    with ProcessPoolExecutor(max_workers=min(workers,len(tasks))) as pool:
        return [r for group in pool.map(run_fixture,tasks) for r in group]


def summarize(rows):
    groups=defaultdict(list)
    for r in rows:
        groups[r["method"],r["strategy"],signature(r["profile"])].append(r)
    result=[]
    for (m,s,p), group in sorted(groups.items()):
        reached, feasible, route, resources = [], [], {}, {}
        for r in group:
            ident=f'{r["fixture"]}/{r["seed"]}'
            resources[ident]={"cpu_s":r["build_cpu_s"],"bytes":r["retained_graph_bytes"],"checks":r["candidate_checks"]}
            if r["expected"]=="feasible":
                feasible.append(ident)
                if r["route"]["reachable"]:
                    reached.append(ident)
                    route[ident]=r["route"]
        result.append({"method":m,"strategy":s,"profile_id":p,"profile":group[0]["profile"],"records":len(group),
                       "safe":not any(r["findings"] for r in group),"reached":len(reached),"feasible":len(feasible),
                       "reach_cases":sorted(reached),"route":route,"resources":resources,
                       "shortfalls":sum(bool(r["shortfall"]) for r in group),
                       "median_cpu_s":median(r["build_cpu_s"] for r in group),
                       "median_bytes":median(r["retained_graph_bytes"] for r in group),
                       "median_checks":median(r["candidate_checks"] for r in group)})
    return result


def rank(row):
    distances=[r["distance_m"] for r in row["route"].values()]
    return (not row["safe"],-row["reached"],median(distances) if distances else math.inf,
            row["median_cpu_s"],row["median_bytes"],row["profile_id"])


def grouped(rows):
    for m in METHODS:
        for s in STRATEGIES:
            yield m,s,[r for r in rows if (r["method"],r["strategy"])==(m,s)]


def refine(m,s,group):
    ordered=sorted(group,key=rank)
    incumbent=ordered[0]["profile"]
    alt=incumbent.copy()
    if m is FlightMethod.LATTICE:
        if s=="fixed":
            alt.update(spacing=.65 if incumbent["spacing"]<=.5 else .5, ratio=1.75)
        else:
            alt.update(span_factor=1.25,ratio=1.75)
    elif s=="fixed":
        alt.update(n=min(160,incumbent["n"]+32),radius=min(1.35,incumbent["radius"]+.15))
    else:
        alt.update(model="shape",degree=min(12,incumbent["degree"]+2))
    if m.value.endswith("_knn"):
        alt["k"]=min(12,incumbent["k"]+2)
    if m.value.endswith("_backfill"):
        alt["budget"]=min(36,incumbent["budget"]+incumbent["k"])
    return [incumbent,alt]


def pair(a,b):
    shared=sorted(set(a["route"]) & set(b["route"]))
    delta={k:median(b["route"][i][k]-a["route"][i][k] for i in shared) if shared else None
           for k in ("distance_m","ascent_m","descent_m","actions")}
    return {"common_successes":len(shared),"challenger_minus_incumbent":delta,
            "gained":sorted(set(b["reach_cases"])-set(a["reach_cases"])),
            "lost":sorted(set(a["reach_cases"])-set(b["reach_cases"]))}


def choose(group, prior=None):
    a,b=sorted(group,key=lambda r:r["profile_id"])
    comparison=pair(a,b)
    if a["safe"]!=b["safe"] or a["reached"]!=b["reached"]:
        winner=min((a,b),key=rank)
    elif comparison["common_successes"]:
        diff=comparison["challenger_minus_incumbent"]["distance_m"]
        winner=(b if diff < -1e-12 else a) if abs(diff)>1e-12 else min((a,b),key=lambda r:r["median_cpu_s"])
    else:
        winner=min((a,b),key=rank)
    return {"method":winner["method"],"strategy":winner["strategy"],"recommended":winner,
            "alternatives":[r for r in group if r is not winner and r["safe"]],
            "paired":{"a":a["profile_id"],"b":b["profile_id"],**comparison}}


def sources():
    paths=[ROOT/"m4_planning_core"/(n+".py") for n in ("flight_graph","flight_calibration","flight_reference",
           "fly_validation","airspace","prm","multimodal","analytic_geometry","mission1_parameters",
           "prm_calibration","mission1_environments","mission1_oracle","graph","world")]
    paths += [Path(__file__),ROOT/"scripts"/"benchmark_mission1.py",ROOT/"scripts"/"benchmark_mission4.py"]
    return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}


def run(output,workers):
    output.mkdir(parents=True,exist_ok=True)
    first=[(m,s,p) for m in METHODS for s in STRATEGIES for p in coarse_profiles(m,s)]
    # All later assignments are bounded at two profiles per method and strategy.
    bound=len(COARSE)*(len(first)*2-6)+len(REFINEMENT)*(6*4*2+4)+len(FINAL)*(6*2*2+2+1)
    assert bound <= LIMIT
    names=set(COARSE+REFINEMENT+FINAL+("unknown_air_development",))
    envs=inventory()
    manifest={"sources":sources(),"versions":[platform.python_version(),np.__version__,scipy.__version__],
              "bound":bound,"limit":LIMIT,"coarse_panel":COARSE,"refinement_panel":REFINEMENT,
              "final_panel":FINAL,"search_seeds":SEEDS,"final_seeds":FINAL_SEEDS,"coarse_assignments":first,
              "fixtures":{n:asdict(envs[n]) for n in sorted(names)},
              "parameter_space_sha256":hashlib.sha256((ROOT/"artifacts/mission_4_flight/mission_5_parameter_space.json").read_bytes()).hexdigest()}
    path=output/"manifest.json"
    if path.exists() and signature(json.loads(path.read_text()))!=signature(manifest):
        raise ValueError("manifest source, fixture or settings changed")
    write_json(path,manifest)
    a=summarize(phase_jobs(output,"coarse",COARSE,first,SEEDS,workers))
    write_json(output/"coarse_coverage.json",a)
    print("Flight coarse search complete",flush=True)
    refinement=[(m,s,p) for m,s,g in grouped(a) for p in refine(m,s,g)]
    write_json(output/"refinement_plan.json",refinement)
    b=summarize(phase_jobs(output,"refinement",REFINEMENT,refinement,SEEDS,workers))
    write_json(output/"refinement_coverage.json",b)
    finalists=[choose(g) for _,_,g in grouped(b)]
    final=[(FlightMethod(r["method"]),r["strategy"],r["recommended"]["profile"]) for r in finalists]
    write_json(output/"final_plan.json",final)
    c=summarize(phase_jobs(output,"final",FINAL,final,FINAL_SEEDS,workers))
    write_json(output/"final_coverage.json",c)
    baseline=phase_jobs(output,"direct",FINAL,[(FlightMethod.DIRECT,"baseline",{})],FINAL_SEEDS,workers)
    write_json(output/"direct_baseline.json",baseline)
    selected=[]
    for (m,s,g), choice in zip(grouped(c),finalists,strict=True):
        assert len(g)==1
        selected.append(choice | {"confirmation":g[0]})
    write_json(output/"selected.json",selected)
    print("Flight confirmation complete",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,default=Path("artifacts/mission_5_flight"))
    parser.add_argument("--workers",type=int,default=6)
    args=parser.parse_args()
    run(args.output,args.workers)
