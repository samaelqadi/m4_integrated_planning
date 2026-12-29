"""Join final deterministic and fresh paired development-validation evidence."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from scripts.summarize_integrated_matrix import owner_distribution, stats, step_owner_distribution
from scripts.summarize_campaign import bootstrap_mean_ci


def summarize(folder: Path):
    paths = sorted(folder.glob("final2_*.json"))
    fresh = sorted(folder.glob("fresh2_validation_*.json"))
    rows = [json.loads(path.read_text(encoding="utf-8")) for path in paths+fresh]
    if len(paths)!=14 or len(fresh)!=8:
        raise ValueError("expected fourteen deterministic controls and eight fresh paired arms")
    identities = {(row["source_sha256"],row["runner_sha256"],row["smoke_sha256"]) for row in rows}
    if len(identities)!=1:
        raise ValueError("qualification rows do not share the same source")
    fresh_rows = rows[len(paths):]
    by_pair = {(row["fixture"]["random_index"],row["rotation_enabled"]):row for row in fresh_rows}
    if set(by_pair)!={(i,rotation) for i in range(7,11) for rotation in (True,False)}:
        raise ValueError("missing or duplicate fresh paired keys")
    differences=[]
    completion_differences=[]
    for i in range(7,11):
        on, off = by_pair[i,True],by_pair[i,False]
        if on["fixture"]!=off["fixture"]:
            raise ValueError("paired fixtures differ")
        completion_differences.append(float(on["mission_completion_verified"])-float(off["mission_completion_verified"]))
        if on["mission_completion_verified"] and off["mission_completion_verified"]:
            differences.append(on["mission_v5_cost"]-off["mission_v5_cost"])
    owners = {"local":"local_operations","motion_control":"provider_operations",
              "graph_generation":"graph_generation_operations","global":"actual_stack_global_planner_operations",
              "mapping":"map_evidence_operations","executed_v5":"executed_v5_operations"}
    decision_owners = {"local":"local_operations","motion_control":"provider_operations",
                       "graph_generation":"graph_generation_operations","global":"global_planner_operations",
                       "mapping":"map_evidence_operations","stack_v5":"stack_v5_operations"}
    flags=("unsafe_approvals","execution_collisions","execution_unverified",
           "unauthorized_dispatches","duplicate_dispatches","execution_pricing_failures")
    arms=[]
    for path,row in zip(paths+fresh,rows):
        completed=row["mission_completion_verified"]
        segments=[(tuple(a),tuple(b)) for dispatch in row["dispatches"]
                  for a,b in zip(dispatch.get("executed_poses",()),dispatch.get("executed_poses",())[1:])]
        distances=[math.dist(a[:3],b[:3]) for a,b in segments]
        seen=set()
        repeated=backtracked=0
        for a,b in segments:
            if a[:3]!=b[:3]:
                repeated+=int((a[:3],b[:3]) in seen)
                backtracked+=int((b[:3],a[:3]) in seen)
                seen.add((a[:3],b[:3]))
        arms.append({"file":path.name,"case":row["case"],"fixture":row["fixture"],
                     "rotation_enabled":row["rotation_enabled"],"outcome":row["outcome"],
                     "passed":row["acceptance"]["passed"],"completed":completed,
                     "required_cells":row["mission_completion_required_free_cells"],
                     "seen_cells":row["mission_completion_seen_free_cells"],
                     "moves":row["moves"],"executed_distance_m":math.fsum(distances),
                     "repeated_translation_segments":repeated,"backtracked_translation_segments":backtracked,
                     "mission_v5_cost":row["mission_v5_cost"],
                     "mission_v5_cost_by_movement":row["mission_v5_cost_by_movement"],
                     "global_replans":row["global_replans"],"peak_python_bytes":row["mission_peak_traced_bytes"],
                     "publish_count":len(row["observation_publications"]),
                     **{flag:row[flag] for flag in flags}})
    return {"master_seed":433455,"locked_arms":0,"deterministic_controls":len(paths),
            "fresh_layouts":4,"fresh_paired_arms":len(fresh),"actual_run_count":len(rows),
            "all_gates_pass":all(arm["passed"] for arm in arms),
            "completed_missions":sum(arm["completed"] for arm in arms),
            "classified_noncompletion":sum(arm["passed"] and not arm["completed"] for arm in arms),
            "safety_and_pricing_totals":{flag:sum(arm[flag] for arm in arms) for flag in flags},
            "fresh_paired_v5_on_minus_off":bootstrap_mean_ci(differences,433455),
            "fresh_paired_completion_on_minus_off":bootstrap_mean_ci(completion_differences,433456),
            "mission_counters":{owner:owner_distribution(rows,field) for owner,field in owners.items()},
            "stack_v5_priced_edges":stats([row["v5_priced_edges"] for row in rows]),
            "stack_v5_cache_hits":stats([row["v5_cache_hits"] for row in rows]),
            "per_decision_counters":{owner:step_owner_distribution(rows,field) for owner,field in decision_owners.items()},
            "mission_peak_python_bytes":stats([row["mission_peak_traced_bytes"] for row in rows]),
            "local_decision_peak_python_bytes":stats([step.get("decision_peak_traced_bytes") for row in rows for step in row["steps"]]),
            "process_rss_kib":stats([row["process_peak_rss_kib"] for row in rows]),
            "cpu_cycles":None,"computational_timers":False,
            "source_identity":list(next(iter(identities))),"arms":arms}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    report=summarize(args.folder)
    with args.output.open("x",encoding="utf-8") as stream:
        json.dump(report,stream,indent=2)
    print(f"{report['actual_run_count']} arms, {report['completed_missions']} complete, "
          f"{report['classified_noncompletion']} classified, gates={report['all_gates_pass']}")
    raise SystemExit(0 if report["all_gates_pass"] else 1)
