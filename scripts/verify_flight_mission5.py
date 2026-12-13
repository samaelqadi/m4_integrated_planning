"""Progressive and budget controls, peak probes, and verification for Mission 5."""

import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import median
import tracemalloc

from m4_planning_core.flight_graph import FlightMethod, build_flight_graph
from scripts.benchmark_mission4 import memory
from scripts.optimize_flight_mission5 import (
    FINAL_SEEDS, LIMIT, METHODS, calibration_context, inventory, phase_jobs, resolve, signature, timed, write_json,
)


PROGRESSIVE = ("unknown_air_development", "progressive_window_development", "open_air_development")
CONTROLS = ("overhead_obstacle_development", "vertical_detour_optimization")
PEAK = (("local_lattice","adaptive"),("halton_radius","adaptive"),("uniform_backfill","adaptive"),
        ("halton_radius","fixed"))
PEAK_CASE = "vertical_detour_optimization"


def records(output):
    return [json.loads(line) for p in sorted(output.glob("*_development.jsonl"))+sorted(output.glob("*_optimization.jsonl"))
            for line in p.read_text().splitlines()]


def supplementary(output, profiles, workers):
    adaptive = [(FlightMethod(s["method"]),s["strategy"],s["recommended"]["profile"])
                for s in profiles if s["strategy"]=="adaptive"]
    backfill = [(m,"budget_control",p | {"budget":budget})
                for m,_,p in adaptive if m.value.endswith("_backfill")
                for budget in (p["k"],p["budget"])]
    old = [r for r in records(output) if r["phase"] not in ("progressive","budget")]
    bound = sum("reused_from" not in r for r in old) + len(PROGRESSIVE)*13 + len(CONTROLS)*len(backfill)*2
    if bound>LIMIT:
        raise ValueError(f"bounded supplement would require {bound} builds")
    plan={"progressive_panel":PROGRESSIVE,"budget_panel":CONTROLS,"seeds":FINAL_SEEDS,"progressive_jobs":adaptive,
          "budget_jobs":backfill,"total_build_ceiling":bound,"peak_fixture":PEAK_CASE,"peak_profiles":PEAK,
          "selected_hash":hashlib.sha256((output/"selected.json").read_bytes()).hexdigest(),
          "script_hash":hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    path=output/"supplementary_manifest.json"
    if path.exists() and signature(json.loads(path.read_text()))!=signature(plan):
        raise ValueError("supplementary manifest differs")
    write_json(path,plan)
    phase_jobs(output,"progressive",PROGRESSIVE,adaptive,FINAL_SEEDS,workers)
    phase_jobs(output,"budget",CONTROLS,backfill,FINAL_SEEDS,workers)
    peak_path=output/"peak.json"
    if not peak_path.exists():
        env=inventory()[PEAK_CASE]
        world=env.observed_world()
        ctx=calibration_context(world,env.config.fly_clearance_m)
        rows=records(output)
        peaks=[]
        for m,s in PEAK:
            recipe=next(x["recommended"]["profile"] for x in profiles if (x["method"],x["strategy"])==(m,s))
            method=FlightMethod(m)
            config,_=resolve(world,env.config.fly_clearance_m,method,FINAL_SEEDS[0],recipe,ctx)
            tracemalloc.start()
            try:
                build=build_flight_graph(world,config,method)
                peak=tracemalloc.get_traced_memory()[1]
            finally:
                tracemalloc.stop()
            row=next(r for r in rows if r["phase"]=="final" and (r["fixture"],r["method"],r["strategy"],r["seed"])==
                     (PEAK_CASE,m,s,FINAL_SEEDS[0]))
            counts = {key:value for key,value in timed(build).items() if key != "retained_graph_bytes"}
            assert counts == {key:row[key] for key in counts}
            peaks.append({"method":m,"strategy":s,"fixture":PEAK_CASE,"peak_python_bytes":peak,
                          "retained_graph_bytes":memory(build)})
        write_json(peak_path,peaks)


def write_csv(path, rows):
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w",newline="",encoding="utf-8") as stream:
        w=csv.DictWriter(stream,fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def verify(output, profiles):
    plan=json.loads((output/"manifest.json").read_text())
    ext=json.loads((output/"supplementary_manifest.json").read_text())
    assert hashlib.sha256(Path(__file__).read_bytes()).hexdigest()==ext["script_hash"]
    for path,digest in plan["sources"].items():
        assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest,path
    phases={
        "coarse":(plan["coarse_panel"],plan["coarse_assignments"],plan["search_seeds"]),
        "refinement":(plan["refinement_panel"],json.loads((output/"refinement_plan.json").read_text()),plan["search_seeds"]),
        "final":(plan["final_panel"],json.loads((output/"final_plan.json").read_text()),plan["final_seeds"]),
        "direct":(plan["final_panel"],[("direct","baseline",{})],plan["final_seeds"]),
        "progressive":(ext["progressive_panel"],ext["progressive_jobs"],ext["seeds"]),
        "budget":(ext["budget_panel"],ext["budget_jobs"],ext["seeds"]),
    }
    ids={signature((phase,n,m,s,p,seed)) for phase,(panel,jobs,seeds) in phases.items() for n in panel
         for m,s,p in jobs for seed in (seeds[:1] if m in ("local_lattice","direct") else seeds)}
    rows=records(output)
    actual={r["job_id"]:r for r in rows}
    assert len(actual)==len(rows)==len(ids) and actual.keys()==ids
    assert all(r["split"] in ("development","optimization") and not r["findings"] for r in rows)
    measurements=[r for r in rows if "reused_from" not in r]
    assert len(measurements)==len({r["effective"] for r in measurements})<=LIMIT
    snapshots=defaultdict(set)
    for r in rows:
        snapshots[r["fixture"]].add(r["snapshot"])
        if parent:=r.get("reused_from"):
            before=actual[parent]
            assert r["effective"]==before["effective"] and r["route"]==before["route"]
            assert r["build_cpu_s"]==before["build_cpu_s"] and r["query_s"]==before["query_s"]
        if r["method"] not in ("local_lattice","direct"):
            assert r["shortfall"]==max(0,r["settings"]["accepted_target"]-r["nodes"])
            assert r["sample_attempts"]<=r["settings"]["attempts"]
        assert all(math.isfinite(r[k]) and r[k]>=0 for k in (
            "build_cpu_s","build_wall_s","query_s","audit_s","calibration_context_s","calibration_resolve_s"))
    assert all(len(s)==1 for s in snapshots.values())
    assert len(profiles)==14
    for s in profiles:
        assert s["confirmation"]["safe"] and s["confirmation"]["profile"]==s["recommended"]["profile"]
    flights=[r for r in rows if r["phase"]=="final"]
    slots=defaultdict(dict)
    for r in flights:
        k=(r["method"],r["strategy"])
        for seed in FINAL_SEEDS if r["method"]=="local_lattice" else (r["seed"],):
            slots[k][r["fixture"],seed]=r
    success={k:{i for i,r in slot.items() if r["expected"]=="feasible" and r["route"]["reachable"]}
             for k,slot in slots.items()}
    common=set.intersection(*success.values())
    pareto=[]
    for k,slot in sorted(slots.items()):
        paired=[slot[i] for i in common]
        pareto.append({"method":k[0],"strategy":k[1],"reached":len(success[k]),
                       "feasible":sum(r["expected"]=="feasible" for r in slot.values()),
                       "common_cases":len(common),
                       "matched_distance_m":median(r["route"]["distance_m"] for r in paired),
                       "matched_ascent_m":median(r["route"]["ascent_m"] for r in paired),
                       "matched_actions":median(r["route"]["actions"] for r in paired),
                       "matched_cpu_s":median(r["build_cpu_s"] for r in paired),
                       "matched_bytes":median(r["retained_graph_bytes"] for r in paired),
                       "matched_checks":median(r["candidate_checks"] for r in paired)})
    axes=("matched_distance_m","matched_cpu_s","matched_bytes")
    for a in pareto:
        k=(a["method"],a["strategy"])
        dominators=[b for b in pareto if success[b["method"],b["strategy"]]>=success[k]
                    and all(b[f]<=a[f] for f in axes)
                    and (success[b["method"],b["strategy"]]>success[k] or any(b[f]<a[f] for f in axes))]
        a["front"]=not dominators
        a["dominated_by"]=", ".join(f'{b["method"]}/{b["strategy"]}' for b in dominators)
    comparisons=[]
    for a in METHODS:
        for strategy in ("fixed","adaptive"):
            k=(a.value,strategy)
            twin=(a.value,"adaptive" if strategy=="fixed" else "fixed")
            if strategy=="adaptive":
                continue
            shared=success[k]&success[twin]
            comparisons.append({"method":a.value,"common_successful_slots":len(shared),
                "fixed_only":len(success[k]-success[twin]),"adaptive_only":len(success[twin]-success[k]),
                **{f"adaptive_minus_fixed_{metric}":median(slots[twin][i]["route"][metric]-slots[k][i]["route"][metric]
                    for i in shared) for metric in ("distance_m","ascent_m","descent_m","actions")},
                **{f"adaptive_minus_fixed_{metric}":median(slots[twin][i][metric]-slots[k][i][metric]
                    for i in shared) for metric in ("build_cpu_s","retained_graph_bytes","candidate_checks")}})
    model_groups=defaultdict(dict)
    for r in rows:
        if r["phase"]=="coarse" and r["profile"].get("spacing")==.65 and "model" in r["profile"]:
            profile={k:v for k,v in r["profile"].items() if k!="model"}
            model_groups[(r["fixture"],r["method"],r["seed"],signature(profile))][r["profile"]["model"]]=r
    models=[]
    for (fixture,method,seed,_), paired in sorted(model_groups.items()):
        if paired.keys()!={"sphere","shape"}:
            continue
        sphere,shape=(paired[key] for key in ("sphere","shape"))
        assert sphere["nodes"]==shape["nodes"] and sphere["sample_attempts"]==shape["sample_attempts"]
        models.append({"fixture":fixture,"method":method,"seed":seed,"nodes":shape["nodes"],
                       **{f"{kind}_{field}":r["settings"]["radius_m"] if field=="radius_m" else r[field]
                          for kind,r in paired.items() for field in ("radius_m","candidate_checks","edges","build_cpu_s")},
                       "sphere_reached":sphere["route"]["reachable"],"shape_reached":shape["route"]["reachable"],
                       "shape_minus_sphere_distance_m":shape["route"]["distance_m"]-sphere["route"]["distance_m"]
                       if shape["route"]["reachable"] and sphere["route"]["reachable"] else None})
    write_csv(output/"radius_model_controls.csv",models)
    matched=[]
    for policy in ("radius","knn","backfill"):
        for strategy in ("fixed","adaptive"):
            a,b=(slots[(f"{sampler}_{policy}",strategy)] for sampler in ("uniform","halton"))
            close=[i for i in sorted(common) if .75<=b[i]["retained_graph_bytes"]/a[i]["retained_graph_bytes"]<=1.25]
            matched.append({"policy":policy,"strategy":strategy,"common_feasible_cases":len(common),
                            "within_25pct_retained_cases":len(close),
                            **{f"halton_minus_uniform_{field}":median(b[i][field]-a[i][field] for i in close)
                               if close else None for field in ("nodes","candidate_checks","retained_graph_bytes","build_cpu_s")},
                            "halton_minus_uniform_distance_m":median(b[i]["route"]["distance_m"]-a[i]["route"]["distance_m"]
                               for i in close) if close else None})
    write_csv(output/"matched_sampler_resources.csv",matched)
    write_csv(output/"pareto.csv",pareto)
    write_csv(output/"paired_resources.csv",comparisons)
    write_csv(output/"progressive.csv",[
        {**{k:r[k] for k in ("fixture","method","seed","volume_m3","nodes","edges","candidate_checks","miss_reason")},
         **{k:r["settings"][k] for k in ("accepted_target","radius_m","spacing_m")},"reachable":r["route"]["reachable"]}
        for r in rows if r["phase"]=="progressive"])
    write_csv(output/"budget_controls.csv",[
        {**{k:r[k] for k in ("fixture","method","seed","nodes","edges","candidate_checks","build_cpu_s")},
         "budget":r["settings"]["check_budget"],**r["route"]} for r in rows if r["phase"]=="budget"])
    direct=[r for r in rows if r["phase"]=="direct"]
    summary={"records":len(rows),"new_builds":len(measurements),"reused":len(rows)-len(measurements),
             "phases":dict(Counter(r["phase"] for r in rows)),"audit_findings":0,"common_feasible_cases":len(common),
             "final_shortfalls":sum(bool(r["shortfall"]) for r in flights if r["expected"]=="feasible"),
             "direct_feasible_reach":[sum(r["route"]["reachable"] for r in direct if r["expected"]=="feasible"),
                                     sum(r["expected"]=="feasible" for r in direct)],
             "final_controls":dict(Counter((r["expected"]) for r in flights if r["expected"]!="feasible")),
             "front":[r for r in pareto if r["front"]]}
    write_json(output/"summary.json",summary)
    print(json.dumps(summary))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,default=Path("artifacts/mission_5_flight"))
    parser.add_argument("--workers",type=int,default=4)
    args=parser.parse_args()
    profiles=json.loads((args.output/"selected.json").read_text())
    supplementary(args.output,profiles,args.workers)
    verify(args.output,profiles)
