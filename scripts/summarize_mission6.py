"""Summarize complete or resumable Mission 6 records without building graphs."""

from collections import Counter, defaultdict
import argparse
import csv
from itertools import combinations, product
import json
from pathlib import Path
from statistics import median

from scripts.benchmark_mission6 import recover_records, signature

ROUTE_FIELDS=("distance_m","ground_m","flight_m","transition_m","rotation_rad","ascent_m","descent_m","actions","transitions")
REPLAY_LABELS=("censored","reveal","elevation_and_shelf","remove_shelf","restore_elevation","no_op")


def table(out, name, rows):
    if not rows:
        return
    fields=list(dict.fromkeys(k for row in rows for k in row))
    with (out/(name+".csv")).open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def stats(values):
    values=sorted(values)
    if not values:
        return {}
    i=.95*(len(values)-1)
    lower=int(i)
    p95=values[lower]+(i-lower)*(values[min(len(values)-1,lower+1)]-values[lower])
    return dict(n=len(values),median=median(values),p95=p95,worst=values[-1])


def configuration(r):
    return r["ground"]+" + "+r["flight"]


def record_queries(rows):
    return {(r["fixture"],r["seed"],q["query"]):q
            for r in rows for q in r["queries"] if q["expected"]=="feasible"}


def rate(rows):
    q=[q for r in rows for q in r["queries"]]
    feasible=[p for p in q if p["expected"]=="feasible"]
    c=Counter(p["outcome"] for p in feasible if not p["shortest"]["reachable"])
    return dict(builds=len(rows),feasible=len(feasible),
                reached=sum(p["shortest"]["reachable"] for p in feasible),
                ground_only=sum(p["ground_only"]["reachable"] for p in feasible),
                flight_applicable=sum(p["flight_only"] is not None for p in feasible),
                flight_only=sum(p["flight_only"]["reachable"] for p in feasible if p["flight_only"] is not None),
                direct=sum(p["direct"] is True for p in feasible),
                grounded_preference=sum(p["ground_only"]["reachable"] and p["shortest"]["transitions"]>0
                                        for p in feasible if p["shortest"]["reachable"]),
                endpoint_misses=c["endpoint_attachment"],disconnected=c["roadmap_disconnected"],
                no_transition=c["transition_unavailable"],
                physical_controls=sum(p["expected"]=="physical_infeasible" for p in q),
                censored_controls=sum(p["expected"]=="unobserved" for p in q),
                alternate_mode_controls=sum(p["outcome"]=="reached_alternate_mode" for p in q),
                findings=sum(len(r["findings"]) for r in rows))


def run(out):
    manifest=json.loads((out/"manifest.json").read_text())
    sources=recover_records(out/"comparison.jsonl")
    replay=recover_records(out/"replay.jsonl")
    ops=recover_records(out/"operations.jsonl")
    selected_path=out/"selected.json"
    selected=json.loads(selected_path.read_text()) if selected_path.exists() else []
    timed_keys=Counter(x["job"] for x in ops)
    assert [x["operation"] for x in ops]==list(range(1,len(ops)+1)) and len(ops)<=manifest["hard_budget"]
    assert len({r["key"] for r in sources})==len(sources)
    assert len({r["key"] for r in replay})==len(replay)
    for r in sources:
        assert r["split"] in {"development","optimization"}
        assert r["key"]==signature((r["phase"],r["fixture"],r["ground"],r["flight"],r["policy"],r["seed"]))
        assert timed_keys[r["key"]]
    for r in replay:
        assert r["split"] in {"development","optimization"} and r["matched"]
        assert r["key"]==signature(("replay",r["ground"],r["flight"],r["seed"],r["policy"],r["step"]))
        assert timed_keys[r["key"]+"/incremental"] and timed_keys[r["key"]+"/full"]
    audit=sum(len(r["findings"]) for r in sources+replay)
    counts=Counter(r["phase"] for r in sources)
    common=[r for r in sources if r["phase"]=="common"]
    requested={(g,f,n,s) for g,f,n,s in product(manifest["ground"],manifest["flight"],manifest["panel"],manifest["seeds"])}
    present={(r["ground"],r["flight"],r["fixture"],r["seed"]) for r in common}
    assert present<=requested
    if counts["common"]==162:
        assert present==requested and all(r["policy"]==manifest["profiles"][0] for r in common)
    if selected:
        chosen={(r["ground"],r["flight"]):r["policy"] for r in selected}
        assert all(r["policy"]==chosen[r["ground"],r["flight"]] for r in sources if r["phase"]=="confirm")
        assert all(r["policy"]==chosen[r["ground"],r["flight"]] for r in replay)
        assert {(r["ground"],r["flight"],r["fixture"],r["seed"],signature(r["policy"]))
                for r in sources if r["phase"]=="refine"}=={
                 (g,f,n,manifest["seeds"][0],signature(p))
                 for (g,f),n,p in product(chosen,manifest["refine"],manifest["profiles"])}
    required_vertical=4 if (out/"vertical_manifest.json").exists() else 0
    expected_phases={"common":162,"refine":12,"confirm":8}
    if required_vertical:
        expected_phases["vertical"]=required_vertical
    if selected:
        assert {(r["ground"],r["flight"],r["fixture"],r["seed"]) for r in sources if r["phase"]=="confirm"}<={
            (g,f,n,s) for (g,f),n,s in product(chosen,manifest["confirm"],manifest["seeds"])}
        assert {(r["ground"],r["flight"],r["seed"],r["step"]) for r in replay}<={
            (g,f,seed,step) for (g,f),seed,step in product(chosen,manifest["seeds"],range(len(manifest["replay"])))}
        assert all(r["policy"]==chosen[r["ground"],r["flight"]] for r in sources if r["phase"]=="vertical")
    coverage=dict(attempted=len(ops),repeated_attempts=sum(n-1 for n in timed_keys.values()),
                  phase_records=dict(counts),replay_pairs=len(replay),independent_findings=audit,
                  missing_common=[list(k) for k in sorted(requested-present)],
                  common_ground_reuse=sum(r["parts"].get("ground_reused",False) for r in common),
                  common_flight_reuse=sum(r["parts"].get("flight_reused",False) for r in common),
                  manifest_fixture_splits={n:env["split"] for n,env in manifest["fixtures"].items()},
                  complete=counts==expected_phases and len(replay)==24 and not audit)
    (out/"coverage.json").write_text(json.dumps(coverage,indent=2)+"\n")
    groups=defaultdict(list)
    fixtures=defaultdict(list)
    targeted=defaultdict(list)
    for r in common:
        groups[configuration(r)].append(r)
        fixtures[configuration(r),r["fixture"]].append(r)
    for r in sources:
        if r["phase"]!="common":
            targeted[r["phase"],configuration(r),signature(r["policy"])].append(r)
    table(out,"per_fixture",[dict(combination=c,fixture=n,**rate(rows)) for (c,n),rows in sorted(fixtures.items())])
    table(out,"transition_selection",[dict(phase=phase,combination=c,**rows[0]["policy"],**rate(rows),
                     median_distance=median(ds) if (ds:=[q["shortest"]["distance_m"] for r in rows for q in r["queries"]
                                             if q["expected"]=="feasible" and q["shortest"]["reachable"]]) else None,
                     median_wall_ms=1000*median(r["timing"]["wall_s"] for r in rows))
                     for (phase,c,_),rows in sorted(targeted.items())])
    by_sample={g:record_queries(rows) for g,rows in groups.items()}
    success={g:{k for k,q in d.items() if q["shortest"]["reachable"]} for g,d in by_sample.items()}
    intersection=set.intersection(*success.values()) if success else set()
    overall=[]
    for g,rows in sorted(groups.items()):
        d=by_sample[g]
        row=dict(combination=g,**rate(rows),common_success=len(intersection),
                 retained_mib=median(r["retained_bytes"] for r in rows)/2**20,
                 cached_assembly_ms=1000*median(r["parts"]["compose_s"]+r["parts"]["publication_s"] for r in rows))
        for label,obj in (("distance_first","shortest"),("ground_first","ground_first")):
            for field in ROUTE_FIELDS:
                vals=[d[k][obj][field] for k in intersection]
                if vals:
                    row[label+"_"+field]=median(vals)
        overall.append(row)
    dims=("distance_first_distance_m","distance_first_rotation_rad","distance_first_actions","retained_mib","cached_assembly_ms")
    if intersection and len(present)==len(requested):
        for a in overall:
            a["dominated_by"]="; ".join(b["combination"] for b in overall if b is not a
                and success[b["combination"]]>=success[a["combination"]]
                and all(b[k]<=a[k] for k in dims)
                and (success[b["combination"]]>success[a["combination"]] or any(b[k]<a[k] for k in dims)))
            a["pareto"]=not a["dominated_by"]
    table(out,"nine_combinations_pareto",overall)
    comparisons=[]
    for a,b in combinations(sorted(groups),2):
        matched=success[a]&success[b]
        row=dict(a=a,b=b,matched=len(matched),only_a=len(success[a]-success[b]),only_b=len(success[b]-success[a]))
        for obj in ("shortest","ground_first"):
            for f in ROUTE_FIELDS:
                x=[by_sample[a][k][obj][f] for k in matched]
                y=[by_sample[b][k][obj][f] for k in matched]
                if x:
                    row[f"{obj}_{f}_paired_b_minus_a"]=median(v-u for u,v in zip(x,y))
                    row[f"{obj}_{f}_aggregate_b_minus_a"]=median(y)-median(x)
        pa={(r["fixture"],r["seed"]):r for r in groups[a]}
        pb={(r["fixture"],r["seed"]):r for r in groups[b]}
        common_builds=pa.keys()&pb.keys()
        if common_builds:
            row["matched_builds"]=len(common_builds)
            row["retained_mib_paired_b_minus_a"]=median((pb[k]["retained_bytes"]-pa[k]["retained_bytes"])/2**20
                                                      for k in common_builds)
            row["compose_ms_paired_b_minus_a"]=1000*median(pb[k]["parts"]["compose_s"]-pa[k]["parts"]["compose_s"]
                                                         for k in common_builds)
        comparisons.append(row)
    table(out,"paired_static",comparisons)
    misses=[dict(phase=r["phase"],fixture=r["fixture"],combination=configuration(r),seed=r["seed"],
                  query=q["query"],expected=q["expected"],reason=q["outcome"])
            for r in sources for q in r["queries"] if q["outcome"]!="reached"]
    table(out,"failures_and_controls",misses)
    replay_groups=defaultdict(list)
    for r in replay:
        combo=configuration(r)
        replay_groups[combo,"all"].append(r)
        if r["step"] in range(1,5):
            replay_groups[combo,"changed"].append(r)
        replay_groups[combo,REPLAY_LABELS[r["step"]]].append(r)
    summaries=[]
    for (g,step),rows in sorted(replay_groups.items()):
        row=dict(combination=g,step=step,n=len(rows),normalized_matches=sum(r["matched"] for r in rows))
        for axis in ("wall_s","cpu_s"):
            for mode in ("incremental","full"):
                for k,v in stats([r[mode][axis]*1000 for r in rows]).items():
                    row[f"{mode}_{axis}_ms_{k}"]=v
            row[f"paired_full_minus_update_{axis}_ms"]=1000*median(r["full"][axis]-r["incremental"][axis] for r in rows)
        for scope in ("incremental","full"):
            row[scope+"_retained_mib"]=median(r[scope+"_bytes"] for r in rows)/2**20
        row.update(audit_ms=1000*median(r["audit_s"] for r in rows),
                   route_search_ms=1000*median(r["route_search_s"] for r in rows),
                   flight_reuse=sum(r["work"].get("flight_graph_reused",False) for r in rows),
                   calibration_reuse=sum(r["work"].get("flight_calibration_reused",False) for r in rows),
                   noop=sum(r["work"].get("noop",False) for r in rows),
                   flight_calibration_ms=1000*median(r["full_parts"].get("flight_calibration_s",0) for r in rows),
                   incremental_flight_calibration_resolution_ms=1000*median(r["inc_parts"].get("flight_calibration_resolution_s",0) for r in rows))
        summaries.append(row)
    finalists = []
    if len(replay)==24:
        for selected_row in selected:
            g=configuration(selected_row)
            changed=replay_groups[g,"changed"]
            final=[r for r in sources if r["phase"] in ("confirm","vertical") and configuration(r)==g]
            matched_row=next(row for row in overall if row["combination"]==g)
            row=dict(combination=g,common_reached=matched_row["reached"],
                     common_feasible=matched_row["feasible"],common_success=len(intersection),
                     common_distance_m=matched_row.get("distance_first_distance_m"),
                     common_rotation_rad=matched_row.get("distance_first_rotation_rad"),
                     common_actions=matched_row.get("distance_first_actions"),
                     confirmation_reached=rate(final)["reached"],confirmation_feasible=rate(final)["feasible"],
                     changed_update_cpu_ms=1000*median(r["incremental"]["cpu_s"] for r in changed),
                     changed_update_wall_p95_ms=stats([r["incremental"]["wall_s"]*1000 for r in changed])["p95"],
                     changed_update_mib=median(r["incremental_bytes"] for r in changed)/2**20)
            finalists.append(row)
        dimensions=("common_distance_m","common_rotation_rad","common_actions",
                    "changed_update_cpu_ms","changed_update_wall_p95_ms","changed_update_mib")
        for a in finalists:
            a["pareto"]=not any(b is not a and b["common_reached"]>=a["common_reached"]
                and b["confirmation_reached"]>=a["confirmation_reached"]
                and all(b[k]<=a[k] for k in dimensions)
                and (b["common_reached"]>a["common_reached"] or b["confirmation_reached"]>a["confirmation_reached"]
                     or any(b[k]<a[k] for k in dimensions)) for b in finalists)
    table(out,"finalist_pareto",finalists)
    table(out,"incremental_comparison",summaries)
    print(json.dumps({**coverage,"missing_common":len(coverage["missing_common"])}))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--output",type=Path,default=Path("artifacts/mission_6"))
    run(cli.parse_args().output)
