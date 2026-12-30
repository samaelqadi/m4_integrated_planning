"""Recheck paired decision and mission output parity and summarize the observed cycles."""
import json
import math
from pathlib import Path
import statistics

here=Path(__file__).resolve().parent

def read_json(name):
    return json.loads((here/name).read_text(encoding="utf-8-sig"))

def read_rows(name):
    return [json.loads(s) for s in (here/name).read_text(encoding="utf-8-sig").splitlines()]

def distribution(numbers):
    values=sorted(numbers)
    return {"n":len(values),"median":statistics.median(values),
            "p95":values[math.ceil(.95*len(values))-1],"p99":values[math.ceil(.99*len(values))-1],
            "max":values[-1],"total":sum(values)}

def compare(baseline,optimized):
    base,opt=map(distribution,(baseline,optimized))
    return {"baseline":base,"optimized":opt,
            "reduction_pct":{k:100*(1-opt[k]/base[k]) for k in ("median","p95","p99","max","total")}}

prior_baseline,prior_optimized=(read_json(f"primitive_v2_{name}_2.json")["rows"] for name in ("baseline","optimized"))
previous_base,outlier=max(zip(prior_baseline,prior_optimized),key=lambda pair:pair[1]["cycles"])
base=[]
opt=[]
for r in (1,2):
    x,y=(read_json(f"primitive_v3_{name}_{r}.json")["rows"] for name in ("baseline","optimized"))
    assert len(x)==len(y)==32
    base.extend(x)
    opt.extend(y)
for a,b in zip(base,opt):
    for key in ("scenario","rotation","repetition","decision","trajectory_digest","quote"):
        assert a[key]==b[key],key
    for key in ("primitive_state_expansions","primitive_edges_checked","primitive_goal_candidates","dynamic_prediction_checks"):
        assert a["counters"].get(key)==b["counters"].get(key),key
outlier_repeats=[]
for a,b in zip(base,opt):
    if (a["scenario"],a["rotation"])==(outlier["scenario"],outlier["rotation"]):
        assert a["counters"]==outlier["counters"]
        outlier_repeats.append([a["cycles"],b["cycles"]])
report={"locked_scenarios_used":False,"platform":"Windows laptop Intel Core i7-1255U",
        "counter": "QueryProcessCycleTime", "comparisons":64,
        "cycles":compare([r["cycles"] for r in base],[r["cycles"] for r in opt]),
        "previous_outlier":{"scenario":outlier["scenario"],"rotation":outlier["rotation"],
            "baseline_cycles":previous_base["cycles"],"optimized_cycles":outlier["cycles"],
            "matched_repetitions_now":outlier_repeats},
        "dynamic_predictions":sum(r["counters"].get("dynamic_prediction_checks",0) for r in opt),
        "axis_separation_certificates":sum(r["counters"].get("dynamic_axis_clearance_certificates",0) for r in opt),
        "geometry_parity":read_json("primitive_v3_geometry_parity.json"),
        "distance_parity":read_json("primitive_v3_distance_parity.json")}
base,opt=(read_rows(f"primitive_v3_missions_{mode}.jsonl") for mode in ("baseline","optimized"))
assert len(base)==len(opt)==48
for a,b in zip(base,opt):
    ignored={"cycle_measurement","local_operations","provider_operations","per_decision_operation_counts"}
    assert all(a[k]==b[k] for k in a if k not in ignored),a["scenario"]
report["local_mission_parity"]={k:sum(r[k] for r in opt) for k in ("completed","mission_completion_verified","unsafe_approvals","execution_collisions","execution_unverified","decisions")}
report["completed_mission_cycles"]=compare(*[[r["cycle_measurement"]["mission_process_cycles"] for r in records if r["completed"]] for records in (base,opt)])
(here/"primitive_v3_summary.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
print(report["cycles"],report["completed_mission_cycles"])
