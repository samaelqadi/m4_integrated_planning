"""Assert matched behavior and summarize Local Planner performance evidence."""
from collections import defaultdict
import json
import math
from pathlib import Path
import random
import statistics

here=Path(__file__).resolve().parent


def read(name):
    return json.loads((here/name).read_text(encoding="utf-8-sig"))


def read_rows(name):
    return [json.loads(s) for s in (here/name).read_text(encoding="utf-8-sig").splitlines()]


def describe(numbers):
    values=sorted(numbers)
    return {"n":len(values),"median":statistics.median(values),
            "p95":values[math.ceil(.95*len(values))-1],"p99":values[math.ceil(.99*len(values))-1],
            "max":values[-1],"sum":sum(values)}


def comparison(a,b):
    old,new=map(describe,(a,b))
    return {"baseline":old,"optimized":new,"reduction_pct":{
        k:100*(1-new[k]/old[k]) for k in ("median","p95","p99","max","sum")}}


report={"locked_used":False,"graph_source":"b3bbca0a60b63ae4ad99be7549bc63ef89587c34",
        "integrated_profile":"I","measurement":"Windows QueryProcessCycleTime"}
before=[]
after=[]
for repeat in (1,2):
    a,b=(read(f"exact_hotpath_cycles_{label}_{repeat}.json")["rows"] for label in ("baseline","optimized"))
    assert len(a)==len(b)==32
    for x,y in zip(a,b):
        assert all(x[k]==y[k] for k in x if k not in {"runtime","cycles"}),x["scenario"]
    before.extend(a)
    after.extend(b)
report["isolated_decision_cycles"]=comparison([r["cycles"] for r in before],[r["cycles"] for r in after])
clusters=defaultdict(list)
for a,b in zip(before,after):
    clusters[(a["scenario"],a["rotation"])].append(1-b["cycles"]/a["cycles"])
gains=[statistics.median(r) for r in clusters.values()]
rng=random.Random(433455)
draws=sorted(100*statistics.median(rng.choices(gains,k=len(gains))) for _ in range(10000))
report["median_paired_configuration_reduction_pct"]={"estimate":100*statistics.median(gains),
    "bootstrap_ci95":[draws[249],draws[9749]],"configurations":len(gains)}
report["geometry_parity"]=read("exact_hotpath_geometry_parity.json")
report["distance_parity"]=read("exact_hotpath_distance_parity.json")

before,after=(read_rows(f"exact_hotpath_local_missions_{build}.jsonl") for build in ("baseline","optimized"))
assert len(before)==len(after)==48
for a,b in zip(before,after):
    assert all(a[k]==b[k] for k in a if k!="cycle_measurement"),a["scenario"]
report["local_ticket_regression"]={k:sum(r[k] for r in after) for k in (
    "completed","mission_completion_verified","unsafe_approvals","execution_collisions","execution_unverified","decisions","recovered_faults")}
report["local_ticket_regression"]["pairs"]=len(after)
report["local_ticket_completed_process_cycles"]=comparison(*[[r["cycle_measurement"]["mission_process_cycles"]
                                                   for r in data if r["completed"]] for data in (before,after)])
report["local_ticket_plan_cycles"]=comparison(*[[c for r in data for c in r["cycle_measurement"]["local_plan_cycles"]]
                                                for data in (before,after)])

before,after=(read(f"exact_hotpath_memory_{build}.json") for build in ("baseline","optimized"))
assert len(before)==len(after)==8
for a,b in zip(before,after):
    assert all(a[k]==b[k] for k in a if k!="peak_python_bytes")
report["peaks_python_bytes"]=comparison(*[[r["peak_python_bytes"] for r in data] for data in (before,after)])


def compare_mission_rows(a,b):
    ignore={"process_peak_rss_kib","isolated_worker_peak_rss_kib","source_sha256","steps","mission_peak_traced_bytes"}
    assert a["graph_profile"]==b["graph_profile"]=="I"
    diff=[k for k in a if k not in ignore and a[k]!=b[k]]
    assert not diff,(a.get("scenario",a.get("case")),diff)
    assert len(a["steps"])==len(b["steps"])
    for x,y in zip(a["steps"],b["steps"]):
        assert all(x[k]==y[k] for k in x if k!="decision_peak_traced_bytes")
    row={k:a[k] for k in ("outcome","rotation_enabled","moves","graph_profile","mission_completion_verified",
                         "mission_completion_seen_free_cells","mission_completion_required_free_cells",
                         "unsafe_approvals","execution_collisions","execution_unverified",
                         "mission_v5_cost","independent_oracle_executed_segments")}
    row["mission_peak_traced_bytes"]=[a.get("mission_peak_traced_bytes"),b.get("mission_peak_traced_bytes")]
    row["process_peak_rss_kib"]=[a.get("process_peak_rss_kib"),b.get("process_peak_rss_kib")]
    return row


before,after=({(r["scenario"],r["rotation_enabled"]):r for r in read_rows(f"exact_hotpath_integrated_{build}.jsonl")}
              for build in ("baseline","optimized"))
assert before.keys()==after.keys() and len(before)==7
report["integrated_missions"]=[{"scenario":k[0],**compare_mission_rows(before[k],after[k])} for k in sorted(before)]
if (here/"exact_hotpath_open_banks_baseline.json").exists():
    a,b=(read(f"exact_hotpath_open_banks_{build}.json") for build in ("baseline","optimized"))
    report["integrated_open_banks"]=compare_mission_rows(a,b)
    report["integrated_open_banks"]["air_moves"]=[move for d in b["dispatches"]
        for move in d["executed_movements"] if move in {"TAKEOFF","FLY","LAND"}]

cohort=defaultdict(list)
by_case=defaultdict(dict)
for r in read_rows("exact_hotpath_portfolios.jsonl"):
    cohort[r["method"]].append(r)
    by_case[(r["scenario"],r["rotation_enabled"])][r["method"]]=r
assert len(by_case)==24 and len(cohort)==5
assert all(len(values)==24 for values in cohort.values())
ref="motion_primitive_search"
report["portfolio_comparison"]={}
for name,records in sorted(cohort.items()):
    shared=[(arms[ref],arms[name]) for arms in by_case.values() if arms[ref]["completed"] and arms[name]["completed"]]
    report["portfolio_comparison"][name]={k:sum(r[k] for r in records) for k in (
        "completed","mission_completion_verified","unsafe_approvals","execution_collisions","execution_unverified","decisions","recovered_faults")}
    report["portfolio_comparison"][name].update(trials=len(records),shared_completions=len(shared),
        median_v5_difference_vs_astar=statistics.median(b["mission_v5_cost"]-a["mission_v5_cost"] for a,b in shared),
        total_v5_difference_vs_astar=sum(b["mission_v5_cost"]-a["mission_v5_cost"] for a,b in shared),
        completed_cases_with_higher_v5_cost=sum(b["mission_v5_cost"]>a["mission_v5_cost"]+1e-9 for a,b in shared),
        mission_peak_python_bytes=describe(r["peak_traced_bytes"] for r in records),
        mission_geometry_segments=describe(r["local_operations"].get("geometry_segments",0) for r in records))

(here/"exact_hotpath_summary.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8",newline="\n")
print(json.dumps({k:v for k,v in report.items() if k not in ("geometry_parity","distance_parity")},indent=2))
