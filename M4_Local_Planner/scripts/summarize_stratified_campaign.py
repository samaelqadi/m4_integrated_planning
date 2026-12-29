"""Report paired Local Planner results by split, environment family and mode."""
from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path
import random

from summarize_campaign import operation_distribution, percentile, stats


def mode_scope(family):
    name=family.lower()
    if "transition" in name:
        return "2.5D WALK + authorized directed transitions + 3D FLY"
    if "flight" in name or name.startswith("fly_") or "multilevel" in name:
        return "3D FLY"
    return "2.5D WALK"


def load(paths):
    rows=[]
    for path in paths:
        rows.extend(json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
                    if line.strip())
    return rows


def summarize_group(rows):
    complete=[row for row in rows if row.get("completed")]
    faults=sum(row.get("fault_events",0) for row in rows)
    recovered=sum(row.get("recovered_faults",0) for row in rows)
    return {"runs":len(rows),"completed":len(complete),
        "completion_rate":len(complete)/max(1,len(rows)),
        "unsafe_approvals":sum(row.get("unsafe_approvals",0) for row in rows),
        "execution_collisions":sum(row.get("execution_collisions",0) for row in rows),
        "coverage_fraction":stats(row.get("coverage_fraction") for row in rows),
        "mission_v5_cost":stats(row.get("mission_v5_cost") for row in rows),
        "completed_mission_v5_cost":stats(row.get("mission_v5_cost") for row in complete),
        "movement_distance_m":stats(row.get("movement_distance_m") for row in rows),
        "turns":stats(row.get("turns") for row in rows),
        "flight_segments":stats(row.get("flight_segments") for row in rows),
        "directed_transitions":stats(row.get("directed_transitions") for row in rows),
        "repeated_path_segments":stats(row.get("repeated_path_segments") for row in rows),
        "decisions":stats(row.get("decisions") for row in rows),
        "candidate_trajectories":stats(row.get("local_operations",{}).get(
            "candidate_trajectories",0) for row in rows),
        "geometry_segments":stats(row.get("local_operations",{}).get(
            "geometry_segments",0) for row in rows),
        "v5_priced_segments":stats(row.get("v5_operations",{}).get(
            "priced_segments",0) for row in rows),
        "peak_traced_bytes":stats(row.get("peak_traced_bytes") for row in rows),
        "per_decision_peak_bytes":stats(value for row in rows
                                         for value in row.get("per_decision_peak_bytes",())),
        "fault_events":faults,"recovered_faults":recovered,
        "fault_recovery_rate":recovered/faults if faults else None,
        "mission_operations":operation_distribution(rows),
        "per_decision_operations":operation_distribution(rows,decision_level=True)}


PARETO_DIRECTIONS={
    "completion_rate":"max",
    "coverage_mean":"max",
    "fault_recovery_rate":"max",
    "completed_cost_median":"min",
    "movement_distance_median":"min",
    "repeated_path_segments_median":"min",
    "candidate_trajectories_median":"min",
    "geometry_segments_median":"min",
    "v5_priced_segments_median":"min",
    "peak_traced_bytes_median":"min",
}


def pareto_summary(candidates):
    """Safety-gated Pareto front; every metric remains a separate axis."""
    summarized={name:summarize_group(rows) for name,rows in candidates.items()}
    rejected={name for name,group in summarized.items()
              if group["unsafe_approvals"] or group["execution_collisions"]}
    eligible={name:group for name,group in summarized.items() if name not in rejected}
    values={name:{
        "completion_rate":group["completion_rate"],
        "coverage_mean":group["coverage_fraction"]["mean"],
        "fault_recovery_rate":group["fault_recovery_rate"],
        "completed_cost_median":group["completed_mission_v5_cost"]["median"],
        "movement_distance_median":group["movement_distance_m"]["median"],
        "repeated_path_segments_median":group["repeated_path_segments"]["median"],
        "candidate_trajectories_median":group["candidate_trajectories"]["median"],
        "geometry_segments_median":group["geometry_segments"]["median"],
        "v5_priced_segments_median":group["v5_priced_segments"]["median"],
        "peak_traced_bytes_median":group["peak_traced_bytes"]["median"],
    } for name,group in eligible.items()}
    dimensions=[key for key in PARETO_DIRECTIONS
                if values and all(record[key] is not None for record in values.values())]
    front=[]
    for candidate,record in values.items():
        dominated=False
        for other,alternative in values.items():
            if other==candidate:
                continue
            no_worse=all((alternative[key]>=record[key] if PARETO_DIRECTIONS[key]=="max"
                          else alternative[key]<=record[key]) for key in dimensions)
            strictly_better=any((alternative[key]>record[key] if PARETO_DIRECTIONS[key]=="max"
                                 else alternative[key]<record[key]) for key in dimensions)
            if no_worse and strictly_better:
                dominated=True
                break
        if not dominated:
            front.append(candidate)
    return {"axes":dimensions,
        "directions":{key:PARETO_DIRECTIONS[key] for key in dimensions},
        "nondominated":sorted(front),"unsafe_oracle_rejected":sorted(rejected),
        "note":"No weighted or combined score. Completed-cost and fault-recovery axes are omitted for the whole block if any candidate lacks that value."}


def paired_difference(left,right,metric,seed,*,both_complete=False,repetitions=2000):
    a={row["scenario"]:row for row in left}
    b={row["scenario"]:row for row in right}
    differences=[]
    for key in sorted(a.keys()&b.keys()):
        if both_complete and not (a[key].get("completed") and b[key].get("completed")):
            continue
        x=float(a[key].get("completed",False)) if metric=="completed" else a[key].get(metric)
        y=float(b[key].get("completed",False)) if metric=="completed" else b[key].get(metric)
        if x is not None and y is not None:
            differences.append(float(x)-float(y))
    n=len(differences)
    rng=random.Random(seed)
    means=[math.fsum(differences[rng.randrange(n)] for _ in range(n))/n
           for _ in range(repetitions)] if n else []
    return {"n_pairs":n,"mean_left_minus_right":math.fsum(differences)/n if n else None,
        "ci95_left_minus_right":[percentile(means,.025),percentile(means,.975)] if means else [None,None],
        "both_complete":both_complete}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("inputs",nargs="+",type=Path)
    parser.add_argument("--json",type=Path,required=True)
    parser.add_argument("--markdown",type=Path,required=True)
    args=parser.parse_args()
    rows=load(args.inputs)
    grouped=defaultdict(list)
    for row in rows:
        key=(row.get("split","unknown"),row["family"],mode_scope(row["family"]),
             row["method"],bool(row["rotation_enabled"]),float(row.get("rotation_cost_per_rad",.5)))
        grouped[key].append(row)
    arms={}
    for key,values in sorted(grouped.items()):
        split,family,mode,method,rotation,cost=key
        label=f"{split}|{family}|{mode}|{method}|rotation={'on' if rotation else 'off'}|cost={cost:g}"
        arms[label]=summarize_group(values)
    blocks=defaultdict(dict)
    for key,values in grouped.items():
        split,family,mode,method,rotation,cost=key
        blocks[(split,family,mode,rotation,cost)][method]=values
    pairwise=[]
    pareto_fronts={}
    for block,candidates in sorted(blocks.items()):
        split,family,mode,rotation,cost=block
        front_key=f"{split}|{family}|{mode}|rotation={'on' if rotation else 'off'}|cost={cost:g}"
        pareto_fronts[front_key]=pareto_summary(candidates)
        names=sorted(candidates)
        for i,left_name in enumerate(names):
            for right_name in names[i+1:]:
                for metric,completed_only in (("completed",False),("coverage_fraction",False),
                                               ("mission_v5_cost",False),
                                               ("mission_v5_cost",True)):
                    seed=433455+sum(map(ord,f"{split}{family}{left_name}{right_name}{metric}"))
                    pairwise.append({"split":split,"family":family,"mode_scope":mode,
                        "rotation_enabled":rotation,"rotation_cost_per_rad":cost,
                        "left":left_name,"right":right_name,"metric":metric,
                        **paired_difference(candidates[left_name],candidates[right_name],metric,
                                            seed,both_complete=completed_only)})
    result={"source_files":[str(path) for path in args.inputs],"actual_run_count":len(rows),
        "arm_count":len(arms),"arms":arms,"paired_confidence_intervals":pairwise,
        "safety_gated_pareto_fronts":pareto_fronts,
        "mode_scope_definitions":{"2.5D WALK":"walking-only family",
            "3D FLY":"flight-only family",
            "2.5D WALK + authorized directed transitions + 3D FLY":"mixed directed transition family"},
        "timers_used":False,"cpu_cycles":"N/A (no valid Jetson PMU counters available)"}
    args.json.parent.mkdir(parents=True,exist_ok=True)
    args.json.write_text(json.dumps(result,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    lines=["# Stratified Local Planner results","",
        f"Actual runs: **{len(rows)}** across **{len(arms)}** split/family/mode/algorithm/configuration arms.",
        "Environment is the paired statistical unit. Confidence intervals are paired bootstrap intervals; candidates are not combined into an aggregate score.",
        "All unresolved missions remain in coverage and mission-cost summaries; completed-only cost is shown separately.","",
        "| Split | Family | Mobility scope | Method | Rotation | Runs | Complete | Unsafe approvals | Oracle collisions | Coverage mean | Mission V5 cost median | Completed cost median | Decisions p95 | Peak bytes p95 |",
        "|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    fmt=lambda value:"N/A" if value is None else f"{value:.5g}"
    for label,row in sorted(arms.items()):
        split,family,mode,method,rotation,cost=label.split("|")
        lines.append(f"| {split} | {family} | {mode} | {method} | {rotation.split('=')[1]} | {row['runs']} | {row['completed']}/{row['runs']} | {row['unsafe_approvals']} | {row['execution_collisions']} | {fmt(row['coverage_fraction']['mean'])} | {fmt(row['mission_v5_cost']['median'])} | {fmt(row['completed_mission_v5_cost']['median'])} | {fmt(row['decisions']['p95'])} | {fmt(row['peak_traced_bytes']['p95'])} |")
    lines += ["","## Paired confidence intervals","",
        "Differences are left method minus right method. Completed-only V5 cost uses scenarios completed by both methods.","",
        "| Split | Family | Mobility scope | Rotation | Left | Right | Measure | n | Mean difference | 95% paired interval |",
        "|---|---|---|---|---|---|---|---:|---:|---:|"]
    for item in pairwise:
        metric=item["metric"]+(" (both complete)" if item["both_complete"] else "")
        lo,hi=item["ci95_left_minus_right"]
        lines.append(f"| {item['split']} | {item['family']} | {item['mode_scope']} | {'on' if item['rotation_enabled'] else 'off'} | {item['left']} | {item['right']} | {metric} | {item['n_pairs']} | {fmt(item['mean_left_minus_right'])} | [{fmt(lo)}, {fmt(hi)}] |")
    lines += ["","## Safety-gated Pareto fronts","",
        "Each metric remains a separate axis. No combined score is calculated. Completed-cost and fault-recovery axes are omitted from a block if any candidate has no value for that metric.",
        "","| Split | Family | Rotation | Cost | Nondominated candidates | Safety-gate exclusions | Axes |","|---|---|---:|---:|---|---|---|"]
    for key,item in sorted(pareto_fronts.items()):
        split,family,mode,rotation,cost=key.split("|")
        lines.append(f"| {split} | {family} | {rotation.split('=')[1]} | {cost} | {', '.join(item['nondominated']) or 'N/A'} | {', '.join(item['unsafe_oracle_rejected']) or 'none'} | {', '.join(item['axes'])} |")
    lines += ["","The JSON report retains separate per-mission and per-decision operation distributions, fault recovery, distance, turns, flight, transitions, repeats and memory."]
    args.markdown.write_text("\n".join(lines)+"\n",encoding="utf-8")
    print(json.dumps({"actual_run_count":len(rows),"arm_count":len(arms),
                      "json":str(args.json),"markdown":str(args.markdown)},sort_keys=True))


if __name__=="__main__":
    main()
