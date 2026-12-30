"""Validate cycle experiment pairing and report named cycle metrics."""
from collections import defaultdict
import json
from pathlib import Path
from statistics import median
import sys

base=Path(__file__).resolve().parent

def stats(values):
    values=sorted(values)
    def percentile(p):
        i=(len(values)-1)*p
        left=int(i)
        return values[left]+(i-left)*(values[min(left+1,len(values)-1)]-values[left])
    return {"n":len(values),"median":median(values),"p95":percentile(.95),"p99":percentile(.99),"max":max(values)}

def summarize(path_a,path_b):
    a=json.loads((base/path_a).read_text(encoding="utf-8"))
    b=json.loads((base/path_b).read_text(encoding="utf-8"))
    if path_b=="laptop_optimized.json":
        # The later selected-only run includes the exact primitive sweep
        # cache. Other candidate and native results retain their first run.
        selected=json.loads((base/"laptop_optimized_final_astar.json").read_text(encoding="utf-8"))
        b["rows"]=[r for r in b["rows"] if r.get("method")!="motion_primitive_search"]+selected["rows"]
    assert not a["locked_used"] and not b["locked_used"]
    def key(row):
        if row.get("kind")=="local_plan":
            return (row["kind"],row["method"],row["scenario"],row["rotation"],row["repetition"])
        if row.get("kind")=="global_select":
            return (row["kind"],row["nodes"],row["seed"],row["repetition"])
        return (row["seed"],row["replicate"],row["publication"])
    left={key(r):r for r in a["rows"]}
    right={key(r):r for r in b["rows"]}
    assert len(left)==len(a["rows"]) and len(right)==len(b["rows"]) and left.keys()==right.keys()
    grouped=defaultdict(lambda:[[],[]])
    scc_baseline=[]
    scc_optimized=[]
    for k,r in left.items():
        s=right[k]
        kind=r.get("kind")
        if kind=="local_plan":
            for attr in ("decision","trajectory_digest","quote"):
                assert r.get(attr)==s.get(attr), (k,attr,r.get(attr),s.get(attr))
            group="Local plan "+r["method"]
            grouped[group][0].append(r["cycles"])
            grouped[group][1].append(s["cycles"])
        elif kind=="global_select":
            assert r["decision"]==s["decision"], k
            group=f"Global decision {r['nodes']} nodes"
            grouped[group][0].append(r["cycles"])
            grouped[group][1].append(s["cycles"])
            old=r["counters"]["scc_edges"]
            new=s["counters"]["scc_edges"]
            assert old>0 and 2*new==old,(k,old,new)
            scc_baseline.append(old)
            scc_optimized.append(new)
        else:
            for name in ("nodes","edges","priced","cache_hits","evidence_cells_processed"):
                assert r[name]==s[name],(k,name)
            for name in ("graph_generation","price_and_delta"):
                grouped[name][0].append(r["cycles"][name])
                grouped[name][1].append(s["cycles"][name])
            for name in ("observe_cycles","evidence_build_cycles_batch"):
                grouped[name][0].append(r[name])
                grouped[name][1].append(s[name])
    result={}
    for name,(old,new) in grouped.items():
        result[name]={"baseline_cycles":stats(old),"optimized_cycles":stats(new),
            "median_cycle_change_percent":100*(median(new)-median(old))/median(old) if median(old)>0 else None,
            "paired_cycle_delta":stats([b-a for a,b in zip(old,new)])}
    if scc_baseline:
        result["scc_edges"]={"baseline":sum(scc_baseline),"optimized":sum(scc_optimized),
                             "samples":len(scc_baseline)}
    return result

summary={"counter":"Windows QueryProcessCycleTime (user + kernel cycles)",
         "laptop":"12th Gen Intel Core i7-1255U; Windows x86-64",
         "notes":"Cycle counts are laptop-specific and are not elapsed seconds or Jetson PMU counts.",
         "local_and_global":summarize("laptop_baseline.json","laptop_optimized.json"),
         "actual_profile_i_components":summarize("component_baseline.json","component_optimized.json")}
(base/"laptop_cycle_summary.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")
for phase in ("local_and_global","actual_profile_i_components"):
    for label,m in summary[phase].items():
        if "baseline_cycles" in m:
            print(label,round(m["baseline_cycles"]["median"]),round(m["optimized_cycles"]["median"]),
                  "change",round(m["median_cycle_change_percent"],1) if m["median_cycle_change_percent"] is not None else None)
        else:
            print(label,m)
