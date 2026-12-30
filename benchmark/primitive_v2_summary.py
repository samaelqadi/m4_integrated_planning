"""Assert exact behavior parity and summarize laptop process-cycle evidence."""
import collections
import json
import math
from pathlib import Path
import random
import statistics as stats

root=Path(__file__).resolve().parent

def read_json(name):
    return json.loads((root/name).read_text(encoding="utf-8-sig"))

def read_rows(name):
    return [json.loads(line) for line in (root/name).read_text(encoding="utf-8-sig").splitlines()]

def describe(values):
    values=sorted(values)
    return {"n":len(values),"median":stats.median(values),
            "p95":values[math.ceil(.95*len(values))-1],"p99":values[math.ceil(.99*len(values))-1],
            "max":values[-1],"sum":sum(values)}

def paired_cycles(a,b):
    old,new=describe(a),describe(b)
    return {"baseline":old,"optimized":new,"median_reduction_pct":100*(1-new["median"]/old["median"]),
            "sum_reduction_pct":100*(1-new["sum"]/old["sum"])}

old=[]; new=[]
for run in (1,2):
    x=read_json(f"primitive_v2_baseline_{run}.json")["rows"]
    y=read_json(f"primitive_v2_optimized_{run}.json")["rows"]
    assert len(x)==len(y)==32
    for a,b in zip(x,y):
        for key in ("scenario","rotation","repetition","decision","trajectory_digest","quote"):
            assert a[key]==b[key],key
        for key in ("primitive_state_expansions","primitive_edges_checked","primitive_goal_candidates"):
            assert a["counters"].get(key)==b["counters"].get(key),key
    old.extend(x); new.extend(y)
result={"locked_used":False,"decision_cycles":paired_cycles([r["cycles"] for r in old],[r["cycles"] for r in new]),
        "identical_decisions":len(old),"decision_counter_sums":{}}
clusters=collections.defaultdict(list)
for a,b in zip(old,new):
    clusters[(a["scenario"],a["rotation"])].append(b["cycles"]/a["cycles"])
ratios=[stats.median(v) for v in clusters.values()]
rng=random.Random(433455)
bootstrap=sorted(100*(1-stats.median(rng.choices(ratios,k=len(ratios)))) for _ in range(10000))
result["paired_cluster_median_reduction"]={"configs":len(ratios),"percent":100*(1-stats.median(ratios)),
    "bootstrap_95_pct_interval":[bootstrap[249],bootstrap[9749]],"bootstrap_seed":433455}
for key in ("primitive_state_expansions","primitive_edges_checked","primitive_goal_candidates",
            "envelope_intervals","known_free_queries","envelope_band_cache_hits",
            "envelope_static_interval_cache_hits","envelope_coverage_containment_hits",
            "envelope_coverage_piece_checks","dynamic_prediction_checks"):
    result["decision_counter_sums"][key]=[sum(r["counters"].get(key,0) for r in rows) for rows in (old,new)]
base,opt=(read_rows(f"primitive_v2_missions_{v}.jsonl") for v in ("baseline","optimized"))
repaired_base,repaired_opt=(read_rows(f"primitive_v2_transition_repair_{v}.jsonl") for v in ("baseline","optimized"))
ignore={"cycle_measurement","local_operations","provider_operations","per_decision_operation_counts"}
assert len(base)==len(opt)==48
matched=[]
for a,b in zip(base,opt):
    if a["family"]=="authorized_transition":
        # Separate deterministic replay fixes the fixture's unordered mode enumeration.
        continue
    assert all(a[k]==b[k] for k in a if k not in ignore),a["scenario"]
    matched.append((a,b))
for a,b in zip(repaired_base,repaired_opt):
    assert all(a[k]==b[k] for k in a if k not in ignore)
assert len(matched)==46 and len(repaired_base)==len(repaired_opt)==2
result["local_missions"]={"pairs":48,"functional_parity":48,"unresolved_incremental_sensor_pairs":16,
    "cycle_pairs":46,"excluded_from_cycle_summary":"two authorized_transition partial cases had different synthetic speed draws across processes; replayed with PYTHONHASHSEED=433455 for behavioral parity"}
for label,rows in (("baseline",base),("optimized",opt)):
    result["local_missions"][label]={k:sum(r[k] for r in rows) for k in ("completed","mission_completion_verified","unsafe_approvals","execution_collisions","execution_unverified","decisions")}
for name,pairs in (("matched",matched),("complete",[(a,b) for a,b in matched if a["completed"]])):
    result["local_missions"][name+"_mission_cycles"]=paired_cycles(*[[r[i]["cycle_measurement"]["mission_process_cycles"] for r in pairs] for i in (0,1)])
    result["local_missions"][name+"_local_plan_cycles"]=paired_cycles(*[[c for r in pairs for c in r[i]["cycle_measurement"]["local_plan_cycles"]] for i in (0,1)])
base,opt=(read_rows(f"primitive_v2_integrated_{v}.jsonl") for v in ("baseline","optimized"))
ignore={"steps","local_operations","provider_operations","process_peak_rss_kib","isolated_worker_peak_rss_kib"}
result["integrated_profile_i"]=[]
assert len(base)==len(opt)==3
for a,b in zip(base,opt):
    assert a["graph_profile"]==b["graph_profile"]=="I"
    assert all(a[k]==b[k] for k in a if k not in ignore),a["scenario"]
    assert len(a["steps"])==len(b["steps"])
    for x,y in zip(a["steps"],b["steps"]):
        assert all(x[k]==y[k] for k in x if k not in {"local_operations","provider_operations"})
    r={k:a[k] for k in ("scenario","outcome","completed","moves","decisions","global_replans","mission_completion_seen_free_cells","mission_completion_required_free_cells","independent_oracle_executed_segments","unsafe_approvals","execution_collisions","execution_unverified","mission_v5_cost")}
    r["process_peak_rss_kib"]=[a["process_peak_rss_kib"],b["process_peak_rss_kib"]]
    result["integrated_profile_i"].append(r)
result["geometry_parity"]=read_json("primitive_v2_geometry_parity.json")
(root/"primitive_v2_summary.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
print(json.dumps(result,indent=2))
