"""Summarize separate CPU-cycle, memory, behavior and candidate evidence."""
from collections import defaultdict
import json
import math
from pathlib import Path
import random
import statistics

here=Path(__file__).resolve().parent


def read(name):
    return json.loads((here/name).read_text(encoding="utf-8-sig"))


def rows(name):
    return [json.loads(line) for line in (here/name).read_text(encoding="utf-8-sig").splitlines()]


def distribution(numbers):
    values=sorted(numbers)
    return {"n":len(values),"median":statistics.median(values),
            "p95":values[math.ceil(.95*len(values))-1],"p99":values[math.ceil(.99*len(values))-1],
            "max":values[-1],"sum":sum(values)}


def paired_performance(before,after):
    a,b=map(distribution,(before,after))
    return {"baseline":a,"candidate":b,"reduction_pct":{
        k:100*(1-b[k]/a[k]) for k in ("median","p95","p99","max","sum")}}


def decision_cycles(stem):
    before,after=[],[]
    for repetition in (1,2):
        a,b=(read(f"{stem}_{name}_{repetition}.json")["rows"] for name in ("baseline","optimized"))
        assert len(a)==len(b)==32
        for x,y in zip(a,b):
            assert all(x[k]==y[k] for k in x if k not in {"runtime","cycles"}), x["scenario"]
        before.extend(a)
        after.extend(b)
    return paired_performance([x["cycles"] for x in before],[y["cycles"] for y in after])


report={"locked_used":False,"local_decisions_clock":"Windows QueryProcessCycleTime",
        "sweep_allocations_cycles":decision_cycles("profile_i_cycles"),
        "astar_loop_cycles":decision_cycles("profile_i_astar_cycles"),
        "geometry_parity":read("profile_i_geometry_parity.json"),
        "distance_parity":read("profile_i_distance_parity.json")}
mem=[read(f"profile_i_memory_{name}.json") for name in ("baseline","sweeps","trial")]
for a,b,c in zip(*mem):
    assert all(a[k]==b[k]==c[k] for k in a if k!="peak_python_bytes"), a["scenario"]
for name,arm in zip(("published","allocated_sweeps","astar_loop"),mem):
    report.setdefault("memory",{})[name]=distribution([r["peak_python_bytes"] for r in arm])

interleaved=read("profile_i_astar_interleaved.json")["rows"]
pairs=[item for row in interleaved for item in row["paired_repetitions"]]
assert len(pairs)==64
report["astar_loop_interleaved_cycles"]=paired_performance(
    [r["baseline_cycles"] for r in pairs],[r["optimized_cycles"] for r in pairs])
report["astar_loop_interleaved_cycles"]["median_paired_slowdown_pct"]=(
    100*(statistics.median(r["optimized_cycles"]/r["baseline_cycles"] for r in pairs)-1))
report["selection"]="sweep-allocation optimization only"
report["astar_loop_selection_reason"]="interleaved p95 and total cycles increased"
before,after,trial=(rows(f"profile_i_missions_{name}.jsonl") for name in ("baseline","accepted","optimized"))
assert len(before)==len(after)==len(trial)==48
for a,b,c in zip(before,after,trial):
    assert all(a[k]==b[k]==c[k] for k in a if k!="cycle_measurement"),a["scenario"]
keys=("completed","mission_completion_verified","unsafe_approvals","execution_collisions","execution_unverified","recovered_faults","decisions")
report["mission_output_parity"]={"matched_trials":len(after),**{k:sum(r[k] for r in after) for k in keys}}
report["cycles_in_missions"]=paired_performance(*[[c for r in arm for c in r["cycle_measurement"]["local_plan_cycles"]] for arm in (before,after)])
report["cycles_of_completed_missions"]=paired_performance(*[[r["cycle_measurement"]["mission_process_cycles"] for r in arm if r["completed"]] for arm in (before,after)])
report["all_mission_process_cycles"]=paired_performance(*[[r["cycle_measurement"]["mission_process_cycles"] for r in arm] for arm in (before,after)])

cohort=defaultdict(list)
by_case=defaultdict(dict)
for r in rows("profile_i_local_candidates.jsonl"):
    cohort[r["method"]].append(r)
    by_case[(r["scenario"],r["rotation_enabled"])][r["method"]]=r
assert len(cohort)==6 and len(by_case)==24
assert all(len(rs)==24 for rs in cohort.values())
ref="motion_primitive_search"
report["algorithm_comparison"]={}
for method,records in sorted(cohort.items()):
    deltas=defaultdict(list)
    common_cost=[]
    for (scenario,rotation),arms in by_case.items():
        a,b=arms[ref],arms[method]
        deltas[scenario].append(int(a["completed"])-int(b["completed"]))
        if a["completed"] and b["completed"]:
            common_cost.append(b["mission_v5_cost"]-a["mission_v5_cost"])
    clustered=[statistics.mean(d) for d in deltas.values()]
    rng=random.Random(433455)
    bootstrap=sorted(100*statistics.mean(rng.choices(clustered,k=len(clustered))) for _ in range(10000))
    report["algorithm_comparison"][method]={
            "mission_attempts":len(records),**{k:sum(r[k] for r in records) for k in keys},
            "peak_python_bytes":distribution([r["peak_traced_bytes"] for r in records]),
            "geometry_segments":distribution([r["local_operations"].get("geometry_segments",0) for r in records]),
            "v5_quote_requests":distribution([r["local_operations"].get("v5_quote_requests",0) for r in records]),
            "astar_completion_advantage_pp":100*statistics.mean(clustered),
            "paired_completion_bootstrap_95_pct_interval_pp":[bootstrap[249],bootstrap[9749]],
            "shared_completions_with_astar":len(common_cost),
            "median_paired_v5_cost_delta_vs_astar":statistics.median(common_cost) if common_cost else None}
(here/"profile_i_local_summary.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8",newline="\n")
print(json.dumps({k:v for k,v in report.items() if k not in ("geometry_parity","distance_parity","algorithm_comparison")},indent=2))
