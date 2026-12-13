"""Verify frozen journals and derive mode-separated, paired Pareto evidence."""

import argparse
from collections import Counter
import csv
from itertools import combinations, product
import json
from pathlib import Path
from statistics import median

from scripts.benchmark_mission7 import OUTPUT, PLAN
from scripts.optimize_ground_mission3b import recover_records

METRICS=("distance_m","rotation_rad","ascent_m","descent_m","actions","transitions")
OBJECTIVES=("distance_first","rotation_first","ground_first")


def read(out,name):
    return recover_records(out/(name+".jsonl"))


def save(out,name,rows):
    if not rows:
        return
    p=out/(name+".csv")
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with p.open("w",newline="") as stream:
        w=csv.DictWriter(stream,fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def stats(values,prefix):
    values=sorted(values)
    if not values:
        return {}
    j=.95*(len(values)-1)
    lo=int(j)
    return {prefix+"_n":len(values),prefix+"_median":median(values),
            prefix+"_p95":values[lo]+(j-lo)*(values[min(lo+1,len(values)-1)]-values[lo]),
            prefix+"_worst":values[-1]}


def unique(rows,key):
    return {key(r):r for r in rows}


def fixture_query_key(r,q):
    return r["fixture"],r["seed"],q["query"]


def safety_only(out,part):
    plan=json.loads(PLAN.read_text())
    executed=read(out,"execution")
    masks=[r["fixtures"] for r in executed if r["part"]==part]
    assert masks and all(x==masks[0] for x in masks)
    modes=masks[0]
    assert Counter(modes.values())==plan["expected_modes"]
    which="ABCDEFGHI" if part=="A" else "J"
    ledger=read(out,"operations")
    assert len(ledger)<=plan["all_parts_hard_ceiling"]
    assert [r["operation"] for r in ledger]==list(range(1,len(ledger)+1))
    assert sum(r.get("phase")=="B" for r in ledger)<=plan["part_B_hard_ceiling"]
    assert sum(r.get("phase")=="development_preflight" for r in ledger)==26
    timed={r["operation"]:r for r in ledger if r.get("phase")==part}
    stat=[r for r in read(out,"static") if r["part"]==part]
    rep=[r for r in read(out,"replay") if r["part"]==part]
    native=[r for r in read(out,"native") if r["part"]==part]
    refs=[r for r in read(out,"references") if r["part"]==part]
    probes=[r for r in read(out,"probes") if r["part"]==part]
    status=[r for r in read(out,"checkpoints") if r["part"]==part]
    assert {r["fixture"] for r in status}==set(modes)
    assert all(r["mode"]==modes[r["fixture"]] for r in stat)
    rows=unique(stat,lambda r:(r["fixture"],r["candidate"],r["seed"]))
    assert set(rows)==set(product(modes,which,plan["static_seeds"]))
    for r in rows.values():
        g,f=plan["combinations"][r["candidate"]]
        gk=["ground",g,0 if g=="h4" else r["seed"]]
        fk=["flight",f,0 if f=="local_lattice" else r["seed"]]
        assert r["native_ground"]==(None if r["mode"]=="flight" else gk)
        assert r["native_flight"]==(None if r["mode"]=="ground" else fk)
        if r["equivalent_to"] is not None:
            orig=rows[(r["fixture"],*r["equivalent_to"])]
            assert orig["queries"]==r["queries"] and orig["nodes"]==r["nodes"] and orig["edges"]==r["edges"]
            assert r["assembly"] is None
    checked=unique(rep,lambda r:(r["candidate"],r["step"]))
    assert set(checked)==set(product(which,range(6)))
    assert all(r["match"] and r["id_stable"] and r["query_inputs_equal"] for r in rep)
    assert {r["candidate"] for r in rep if r["step"]==5 and r["work"]["noop"]}==set(which)
    assert all(not r["findings"] for r in native)
    assert all(not r["safety_findings"] for r in stat+refs)
    for r in native+rep+probes:
        assert r["timing"]["operation"] in timed
        assert r["timing"]["wall_s"]>=0 and r["timing"]["cpu_s"]>=0
    for r in stat+refs:
        if r["assembly"] is not None:
            assert r["assembly"]["operation"] in timed
    expected_probes={(a,k) for a in which if a in plan["cold_and_peak_candidates"] for k in ("cold","peak")}
    assert {(r["candidate"],r["kind"]) for r in probes}==expected_probes
    numbers=dict(part=part,candidates=len(which),static_pairing_rows=len(rows),native_measured=len(native),
                 static_equivalent_aliases=sum(bool(r["equivalent_to"]) for r in rows.values()),
                 fixture_modes=modes,replay_pairs=len(checked),cold_peak_records=len(probes),
                 attempts=len(timed),safety_findings=0,
                 fixture_notes=sum(len(r["fixture_notes"]) for r in rows.values()),
                 checkpoint_records=len(status))
    (out/f"verification_{part}.json").write_text(json.dumps(numbers,indent=2)+"\n")
    print(json.dumps({k:v for k,v in numbers.items() if k!="fixture_modes"}))
    return list(rows.values()),list(checked.values()),native,probes


def summarize_differences(row,pairs,fields):
    for name,extract in fields.items():
        values=[(extract(a),extract(b)) for a,b in pairs]
        values=[(x,y) for x,y in values if x is not None and y is not None]
        row|=stats([y-x for x,y in values],name+"_paired_b_minus_a")
        nonzero=[100*(y-x)/x for x,y in values if x]
        if values:
            row[name+"_aggregate_b_minus_a"]=median(y for _,y in values)-median(x for x,_ in values)
        if nonzero:
            row[name+"_paired_pct_median"]=median(nonzero)
    return row


def resource_pairs(out,groups,replay,labels):
    rows=[]
    fields=dict(retained_mib=lambda r:r["retained_bytes"]/2**20,
                query_search_ms=lambda r:1000*r["query_search_s"],
                endpoint_work_ms=lambda r:1000*r.get("endpoint_attachment_and_independent_audit_s",0),
                poses=lambda r:sum(r["nodes"].values()),
                edges=lambda r:sum(r["edges"].values()),
                assembly_wall_ms=lambda r:1000*r["assembly"]["wall_s"] if r["assembly"] else None,
                assembly_cpu_ms=lambda r:1000*r["assembly"]["cpu_s"] if r["assembly"] else None)
    for a,b in combinations(labels,2):
        for mode in ("ground","flight","combined"):
            aa={(r["fixture"],r["seed"]):r for r in groups[a,mode]}
            bb={(r["fixture"],r["seed"]):r for r in groups[b,mode]}
            effective={(k[0],str(aa[k]["native_ground"]),str(aa[k]["native_flight"]),
                              str(bb[k]["native_ground"]),str(bb[k]["native_flight"])):k
                       for k in sorted(aa.keys()&bb.keys(),reverse=True)}
            pairs=[(aa[k],bb[k]) for k in effective.values()]
            rows.append(summarize_differences(dict(a=a,b=b,scope="static_"+mode,n=len(pairs)),pairs,fields))
        aa={r["step"]:r for r in replay if r["candidate"]==a}
        bb={r["step"]:r for r in replay if r["candidate"]==b}
        pairs=[(aa[i],bb[i]) for i in sorted(aa.keys()&bb.keys()) if i in range(1,5)]
        rows.append(summarize_differences(dict(a=a,b=b,scope="replay_changed",n=len(pairs)),pairs,
            dict(update_cpu_ms=lambda r:1000*r["timing"]["cpu_s"],
                 update_wall_ms=lambda r:1000*r["timing"]["wall_s"],
                 retained_mib=lambda r:r["update_retained_bytes"]/2**20)))
    save(out,"matched_resources",rows)


def aggregate(out,static,replay,native,probes):
    labels=sorted({r["candidate"] for r in static})
    groups={(a,m):[r for r in static if (r["candidate"],r["mode"])==(a,m)]
            for a,m in product(labels,("ground","flight","combined"))}
    all_slots={field:{fixture_query_key(r,q):q for r in rows for q in r["queries"]}
               for field,rows in groups.items()}
    fail=[]
    summaries=[]
    paired=[]
    pareto=[]
    per_fixture=[]
    for mode in ("ground","flight","combined"):
        for a in labels:
            rows=groups[a,mode]
            slots=all_slots[a,mode]
            independent=unique(rows,lambda r:(r["fixture"],str(r["native_ground"]),str(r["native_flight"])))
            feasible=[q for r in independent.values() for q in r["queries"] if q["expected"]=="feasible"]
            effective=[q for r in independent.values() for q in r["queries"]]
            q_alias=[q for q in slots.values() if q["expected"]=="feasible"]
            summary=dict(mode=mode,candidate=a,pairing_slots=len(q_alias),
                reached_paired=sum(q["distance_first"]["reachable"] for q in q_alias),
                effective_feasible=len(feasible),reached=sum(q["distance_first"]["reachable"] for q in feasible),
                ground_only=sum(q["ground_only"]["distance"]["reachable"] for q in feasible),
                flight_only=sum(q["flight_only"]["distance"]["reachable"] for q in feasible),
                required_transition_feasible=sum(q["required_transition"] for q in feasible),
                required_transition_reached=sum(q["required_transition"] and q["distance_first"]["reachable"]
                    and q["distance_first"]["transitions"]>0 for q in feasible),
                unknown_controls=sum(q["expected"]=="unobserved" for q in effective),
                unknown_crossings=sum(q["expected"]=="unobserved" and q["distance_first"]["reachable"] for q in effective),
                physical_controls=sum(q["expected"]=="physical_infeasible" for q in effective),
                direct_available=sum(q["direct"] is True for q in feasible),
                feasible_misses=sum(not q["distance_first"]["reachable"] for q in feasible),
                safety_findings=sum(len(r["safety_findings"]) for r in independent.values()))
            summary["reachability_pct"]=100*summary["reached"]/len(feasible) if feasible else None
            for obj in OBJECTIVES:
                for f in METRICS:
                    summary|=stats([q[obj][f] for q in feasible if q[obj]["reachable"]],f"{obj}_{f}")
            for f in ("audit_s","query_search_s","endpoint_attachment_and_independent_audit_s"):
                summary|=stats([r.get(f,0)*1000 for r in independent.values()],f+"_ms")
            if mode=="combined":
                for axis in ("cpu_s","wall_s"):
                    summary|=stats([r["assembly"][axis]*1000 for r in independent.values() if r["assembly"]],
                                   "assembly_"+axis+"_ms")
            summary|=stats([r["retained_bytes"]/2**20 for r in independent.values()],"retained_mib")
            summary|=stats([sum(r["nodes"].values()) for r in independent.values()],"poses")
            summary|=stats([sum(r["edges"].values()) for r in independent.values()],"edges")
            summary|=stats([sum(r["edges"].values())/max(1,sum(r["nodes"].values()))
                            for r in independent.values()],"directed_edges_per_state")
            summaries.append(summary)
            for r in rows:
                for q in r["queries"]:
                    unit=dict(candidate=a,mode=mode,fixture=r["fixture"],seed=r["seed"],query=q["query"],
                        expected=q["expected"],outcome=q["outcome"],distance=q["distance_first"].get("distance_m"),
                        rotation=q["rotation_first"].get("rotation_rad"),equivalent_to=r["equivalent_to"])
                    per_fixture.append(unit)
                    if q["expected"]!="feasible" or not q["distance_first"]["reachable"]:
                        fail.append(unit|dict(witness=q["witness"]))
        for a,b in combinations(labels,2):
            ra,rb=all_slots[a,mode],all_slots[b,mode]
            ax={(r["fixture"],r["seed"]):r for r in groups[a,mode]}
            bx={(r["fixture"],r["seed"]):r for r in groups[b,mode]}
            pair_keys={(k[0],k[2],str(ax[k[:2]]["native_ground"]),str(ax[k[:2]]["native_flight"]),
                        str(bx[k[:2]]["native_ground"]),str(bx[k[:2]]["native_flight"])):k
                       for k in sorted(ra.keys()&rb.keys()) if ra[k]["expected"]==rb[k]["expected"]=="feasible"}
            for obj in OBJECTIVES:
                keys=list(pair_keys.values())
                matched=[k for k in keys if ra[k][obj]["reachable"] and rb[k][obj]["reachable"]]
                row=dict(a=a,b=b,mode=mode,objective=obj,applicable=len(keys),matched=len(matched),
                         only_a=sum(ra[k][obj]["reachable"] and not rb[k][obj]["reachable"] for k in keys),
                         only_b=sum(rb[k][obj]["reachable"] and not ra[k][obj]["reachable"] for k in keys))
                for field in METRICS:
                    x=[ra[k][obj][field] for k in matched]
                    y=[rb[k][obj][field] for k in matched]
                    row|=stats([v-u for u,v in zip(x,y)],field+"_paired_b_minus_a")
                    if x:
                        row[field+"_difference_of_medians"]=median(y)-median(x)
                        row[field+"_paired_percent_median"]=median([100*(v-u)/u for u,v in zip(x,y) if u]) if any(x) else None
                paired.append(row)
        success={a:{k for k,q in all_slots[a,mode].items()
                     if q["expected"]=="feasible" and q["distance_first"]["reachable"]} for a in labels}
        common=set.intersection(*success.values())
        mode_pareto=[]
        if common:
            for a in labels:
                rows=groups[a,mode]
                dedup=unique(rows,lambda r:(r["fixture"],str(r["native_ground"]),str(r["native_flight"])))
                paths=[all_slots[a,mode][k] for k in common]
                record=dict(candidate=a,mode=mode,matched_all=len(common),reached_slots=len(success[a]),
                    distance_m=median(q["distance_first"]["distance_m"] for q in paths),
                    minimum_rotation_rad=median(q["rotation_first"]["rotation_rad"] for q in paths),
                    actions=median(q["distance_first"]["actions"] for q in paths),
                    retained_mib=median(r["retained_bytes"]/2**20 for r in dedup.values()))
                mode_pareto.append(record)
            axes=("distance_m","minimum_rotation_rad","actions","retained_mib")
            for a in mode_pareto:
                a["dominated_by"]=" ".join(b["candidate"] for b in mode_pareto if b is not a and
                    success[b["candidate"]]>=success[a["candidate"]] and all(b[k]<=a[k] for k in axes) and
                    (success[b["candidate"]]>success[a["candidate"]] or any(b[k]<a[k] for k in axes)))
                a["pareto"]=not a["dominated_by"]
            pareto.extend(mode_pareto)
    resource_pairs(out,groups,replay,labels)
    save(out,"mode_comparison",summaries)
    save(out,"matched_routes",paired)
    save(out,"per_fixture",per_fixture)
    save(out,"failures_and_controls",fail)
    save(out,"pareto",pareto)
    natives=[]
    for mode,m in sorted({(r["mode"],r["method"]) for r in native}):
        pop=[r for r in native if (r["mode"],r["method"])==(mode,m) and "/static/" in r["scope"]]
        row=dict(mode=mode,method=m,builds=len(pop))
        for field in ("positions","states","edges","attempts","checks"):
            row|=stats([r[field] for r in pop if r[field] is not None],field)
        for axis in ("cpu_s","wall_s"):
            row|=stats([r["timing"][axis]*1000 for r in pop],axis+"_ms")
        targets=[(r,r["settings"].get("walk_target_positions",r["settings"].get("accepted_target")))
                 for r in pop if m not in {"h4","local_lattice"}]
        row["shortfall_builds"]=sum(r["positions"]<target for r,target in targets)
        row["missing_accepted_positions"]=sum(max(0,target-r["positions"]) for r,target in targets)
        row|=stats([r["retained_bytes"]/2**20 for r in pop],"retained_mib")
        phases={k for r in pop for k in r["parts"] if k.endswith("_s")}
        for phase in sorted(phases):
            row|=stats([r["parts"][phase]*1000 for r in pop if phase in r["parts"]],phase+"_ms")
        natives.append(row)
    save(out,"native_comparison",natives)
    summaries=[]
    for a in labels:
        pop=sorted((r for r in replay if r["candidate"]==a),key=lambda r:r["step"])
        for scope,rows in (("all",pop),("changed",[r for r in pop if r["step"] in range(1,5)])):
            row=dict(candidate=a,scope=scope,equivalence=len(rows),n=len(rows))
            for axis in ("cpu_s","wall_s"):
                row|=stats([r["timing"][axis]*1000 for r in rows],axis+"_ms")
            row|=stats([r["update_retained_bytes"]/2**20 for r in rows],"update_retained_mib")
            row|=stats([r["reference_retained_bytes"]/2**20 for r in rows],"fresh_retained_mib")
            cold=next((r for r in probes if r["candidate"]==a and r["kind"]=="cold"),None)
            peak=next((r for r in probes if r["candidate"]==a and r["kind"]=="peak"),None)
            if cold and scope=="changed":
                reveal=next(r for r in rows if r["step"]==1)
                row["reveal_update_ms"]=1000*reveal["timing"]["wall_s"]
                row["reveal_full_cold_ms"]=1000*cold["timing"]["wall_s"]
                row["reveal_full_cold_cpu_ms"]=1000*cold["timing"]["cpu_s"]
                row["cold_peak_mib"]=peak["peak_traced_bytes"]/2**20
            summaries.append(row)
    changed={r["candidate"]:r for r in summaries if r["scope"]=="changed"}
    system=[]
    for r in pareto:
        if r["mode"]=="combined" and r["candidate"] in changed:
            c=changed[r["candidate"]]
            system.append({k:v for k,v in r.items() if k not in ("pareto","dominated_by")}|
                          dict(update_cpu_ms=c["cpu_s_ms_median"],update_wall_p95_ms=c["wall_s_ms_p95"],
                               update_retained_mib=c["update_retained_mib_median"]))
    fields=("distance_m","minimum_rotation_rad","actions","retained_mib",
            "update_cpu_ms","update_wall_p95_ms","update_retained_mib")
    for a in system:
        a["dominated_by"]=" ".join(b["candidate"] for b in system if b is not a and
             success[b["candidate"]]>=success[a["candidate"]] and all(b[k]<=a[k] for k in fields) and
             (success[b["candidate"]]>success[a["candidate"]] or any(b[k]<a[k] for k in fields)))
        a["pareto"]=not a["dominated_by"]
    save(out,"systems_pareto",system)
    save(out,"replay_comparison",summaries)
    save(out,"progressive_expansion",[dict(candidate=r["candidate"],step=r["step"],
        valid_area_m2=r["valid_area_m2"],target_ground=r["ground"].get("walk_target_positions"),
        ground_radius_m=r["ground"].get("walk_neighbor_radius_m"),
        valid_volume_m3=r["valid_volume_m3"],target_flight=None if r["candidate"] in "ADG" else r["flight"]["accepted_target"],
        flight_radius_m=r["flight"]["radius_m"],poses=sum(r["poses"].values()),edges=sum(r["edges"].values()))
        for r in replay])


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,default=OUTPUT)
    parser.add_argument("--part",choices=("A","B","both"),default="both")
    args=parser.parse_args()
    parts=["A","B"] if args.part=="both" else [args.part]
    results=[safety_only(args.output,part) for part in parts]
    suffix=Path("summary_AB" if len(parts)==2 else f"summary_{parts[0]}")
    dest=args.output/suffix
    dest.mkdir(exist_ok=True)
    aggregate(dest,*[sum(ls,[]) for ls in zip(*results)])
