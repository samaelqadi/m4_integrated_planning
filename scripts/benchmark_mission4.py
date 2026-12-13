"""Forty timed flight builds on five paired development cases."""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import platform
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
from scripts.benchmark_mission1 import _measure_route
from scripts.benchmark_stage8_knn import retained_graph_bytes
from scripts.optimize_ground_mission3b import recover_records, signature, write_json


def cases():
    source = {e.family:e for e in environments(splits=("development",))}
    slab = source["overhead_obstacle"]
    a, b = (.625, 1.5, .75), (3.375, 1.5, .75)
    under = (a, (.625, 1.5, .25), (3.375, 1.5, .25), b)
    slab = replace(slab, queries=(Query("detour_under_slab", under, (MovementType.FLY,)*3, "feasible",
                                         "The direct segment intersects the slab. A clear witness passes underneath."),))
    room = source["open_air"]
    wall = source["solid_wall"].ground_truth.obstacles[0]
    partition = region(wall.name, (*wall.box.lower, 0.), (*wall.box.upper, room.air_truth.bounds.upper[2]))
    disconnected = replace(room, name="air_partition_development", family="air_partition",
                           air_truth=replace(room.air_truth, obstacles=(partition,)),
                           queries=(replace(room.queries[0], expected="physical_infeasible",
                                            justification="Existing solid partition extended through the air ceiling."),))
    return room, source["ceiling_height"], slab, source["unknown_air"], disconnected


def memory(build):
    # Roadmap representation only. Shared input voxels and audit traces are excluded.
    return retained_graph_bytes(build.graph, include_sequences=True)


def assess(env, build, query, reference):
    findings = audit_flight(build, reference)
    start, goal = query.waypoints[0], query.waypoints[-1]
    links = []
    attachment_checks = 0
    for point, outgoing in ((start,True),(goal,False)):
        accepted = []
        for i, length, check in flight_query_links(build, point, outgoing=outgoing):
            xyz = tuple(getattr(build.graph.nodes[i], key) for key in ("x_m","y_m","z_m"))
            if check is not None:
                attachment_checks += 1
            safe = reference.check(point, xyz) is None
            valid = check is None or check.valid
            if safe != valid:
                findings.append(f"attachment validity disagreement at {i}")
            if valid and safe:
                accepted.append((i, ((length,"FLY",0.),) if length else ()))
        links.append(accepted)
    edges = [(e.source_id,e.target_id,e.length_m,"FLY",0.) for e in build.graph.edges.values()]
    route = _measure_route(build.graph.nodes.keys(), edges if not findings else [], *links,
                           heading=True, objective="distance")
    witness = witness_verdict(env,query)
    expected = {"feasible":None,"physical_infeasible":"physical","unobserved":"observation"}[query.expected]
    if (witness[0] if witness else None) != expected:
        findings.append("unexpected fixture witness")
    if query.expected == "physical_infeasible" and route["reachable"]:
        findings.append("reached physically disconnected endpoints")
    status = ("reached" if route["reachable"] else
              "feasible_miss" if query.expected == "feasible" else query.expected)
    return {"route":route,"status":status,"findings":findings,"witness":witness,
            "start_links":len(links[0]),"goal_links":len(links[1]),"attachment_checks":attachment_checks}


def run(output):
    output.mkdir(parents=True,exist_ok=True)
    panel = cases()
    paths = [Path("m4_planning_core") / (name+".py") for name in (
        "flight_graph","flight_calibration","flight_reference","prm","multimodal","fly_validation",
        "airspace","graph","graph_snapshot","mission1_environments","mission1_oracle","analytic_geometry")]
    paths += [Path(__file__).resolve().relative_to(Path.cwd()), Path("scripts/benchmark_mission1.py")]
    configs = {env.name: asdict(FlightConfig(env.config.fly_clearance_m)) for env in panel}
    manifest = {"timed_builds":len(panel)*len(FlightMethod), "peak_profiles_untimed":2, "configs":configs,
                "methods":[m.value for m in FlightMethod], "fixtures":[asdict(e) for e in panel],
                "python":platform.python_version(),"numpy":np.__version__,"scipy":scipy.__version__,
                "sources":{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}}
    path=output/"manifest.json"
    if path.exists() and signature(json.loads(path.read_text())) != signature(manifest):
        raise ValueError("pilot manifest changed")
    write_json(path,manifest)
    path=output/"pilot.jsonl"
    rows=recover_records(path)
    completed={(r["fixture"],r["method"]) for r in rows}
    calibration={}
    with path.open("a",encoding="utf-8") as stream:
        for env in panel:
            tick=perf_counter()
            world=env.observed_world()
            map_s=perf_counter()-tick
            config=FlightConfig(env.config.fly_clearance_m)
            tick=perf_counter()
            volume=estimate_flight_volume(world,config.clearance_m)
            shape=fit_flight_shape(volume)
            calibration[env.name]={"calibration_s":perf_counter()-tick,**adaptive_flight_parameters(
                volume,shape,spacing_m=.65,target_degree=8,radius_cap_m=1.35,attempt_cap=384)}
            write_json(output/"calibration.json",calibration)
            reference=FlightReference(env,world,config.clearance_m)
            query=env.queries[0]
            for method in FlightMethod:
                if (env.name,method.value) in completed:
                    continue
                endpoints=(query.waypoints[0],query.waypoints[-1]) if method is FlightMethod.DIRECT else None
                wall,cpu=perf_counter(),process_time()
                build=build_flight_graph(world,config,method,endpoints=endpoints)
                wall,cpu=perf_counter()-wall,process_time()-cpu
                tick=perf_counter()
                evaluated=assess(env,build,query,reference)
                row={"fixture":env.name,"split":env.split,"method":method.value, "params":asdict(config),
                     "graph_wall_s":wall,"graph_cpu_s":cpu,"mapping_s":map_s,"audit_and_query_s":perf_counter()-tick,
                     "states":len(build.graph.nodes),"edges":len(build.graph.edges),
                     "sample_attempts":len(build.samples),"valid_sample_attempts":sum(s.check.valid for s in build.samples),
                     "candidate_checks":len(build.motions),"retained_graph_bytes":memory(build),**evaluated}
                stream.write(json.dumps(row,allow_nan=False)+"\n")
                stream.flush()
                rows.append(row)
    peak_path=output/"peak.json"
    if not peak_path.exists():
        env=panel[0]
        world=env.observed_world()
        config=FlightConfig(env.config.fly_clearance_m)
        traced=[]
        for method in (FlightMethod.LATTICE, FlightMethod.HALTON_BACKFILL):
            tracemalloc.start()
            try:
                build=build_flight_graph(world,config,method)
                peak=tracemalloc.get_traced_memory()[1]
            finally:
                tracemalloc.stop()
            timed=next(r for r in rows if (r["fixture"],r["method"])==(env.name,method.value))
            assert (len(build.graph.nodes),len(build.graph.edges),len(build.motions)) == (
                timed["states"],timed["edges"],timed["candidate_checks"])
            traced.append({"fixture":env.name,"method":method.value,"peak_python_bytes":peak})
        write_json(peak_path,traced)
    print(len(rows),"pilot records",dict(Counter(r["status"] for r in rows)),
          "audit failures",sum(bool(r["findings"]) for r in rows))
    return int(any(r["findings"] for r in rows))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=Path("artifacts/mission_4_flight"))
    args=parser.parse_args()
    raise SystemExit(run(args.output))
