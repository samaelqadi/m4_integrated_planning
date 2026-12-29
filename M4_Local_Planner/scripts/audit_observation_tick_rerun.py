"""Compare a tick-corrected run with its paired historical checkpoint."""
from __future__ import annotations

import argparse
import json
from pathlib import Path


KEYS=("scenario","method","rotation_enabled")
STABLE_FIELDS=("completed","outcome","mission_completion_verified",
    "unsafe_approvals","execution_collisions","false_blocks","global_replans",
    "rejected_replans","recovery_events","fault_events","recovered_faults",
    "movement_distance_m","mission_v5_cost","turns","flight_segments",
    "directed_transitions","repeat_endpoints","repeated_path_segments","decisions",
    "simulated_ticks","provider_operations","v5_operations","oracle_operations")


def load(path: Path):
    rows={}
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row=json.loads(line)
        key=(row["scenario"],row["method"],bool(row["rotation_enabled"]))
        if key in rows:
            raise ValueError(f"duplicate arm in {path}: {key}")
        rows[key]=row
    return rows


def normalized_operations(row):
    local={key:value for key,value in row.get("local_operations",{}).items()
           if key!="strategy_generator_calls"}
    trace={key:value for key,value in row.get("per_decision_operation_counts",{}).items()
           if key!="local.strategy_generator_calls"}
    return local,trace


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("historical",type=Path)
    parser.add_argument("corrected",type=Path)
    parser.add_argument("--json",type=Path,required=True)
    args=parser.parse_args()
    historical=load(args.historical); corrected=load(args.corrected)
    missing=sorted(set(historical)-set(corrected))
    added=sorted(set(corrected)-set(historical))
    differences=[]
    coverage_changed=0
    for key in sorted(set(historical)&set(corrected)):
        left=historical[key]; right=corrected[key]
        if (left.get("coverage_fraction"),left.get("coverage_seen_cells")) != (
                right.get("coverage_fraction"),right.get("coverage_seen_cells")):
            coverage_changed+=1
        fields=[name for name in STABLE_FIELDS if left.get(name)!=right.get(name)]
        if normalized_operations(left)!=normalized_operations(right):
            fields.append("operation_counts")
        if fields:
            differences.append({"arm":key,"fields":fields})
    result={"historical_file":str(args.historical),
        "corrected_file":str(args.corrected),"historical_arms":len(historical),
        "corrected_arms":len(corrected),"missing_arms":missing,"added_arms":added,
        "coverage_changed_arms":coverage_changed,"stable_metric_differences":differences,
        "stable_metric_fields_checked":list(STABLE_FIELDS),
        "stable_metrics_match":not missing and not added and not differences,
        "timers_used":False}
    args.json.parent.mkdir(parents=True,exist_ok=True)
    args.json.write_text(json.dumps(result,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"historical_arms":len(historical),"corrected_arms":len(corrected),
        "coverage_changed_arms":coverage_changed,"stable_metric_differences":len(differences),
        "stable_metrics_match":result["stable_metrics_match"]},sort_keys=True))
    if missing or added or differences:
        raise SystemExit(1)


if __name__=="__main__":
    main()
