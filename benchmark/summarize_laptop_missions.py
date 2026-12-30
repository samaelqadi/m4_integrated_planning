"""Summarize matched mission-level process cycle records."""
import json
from pathlib import Path
from collections import defaultdict
from statistics import median

root=Path(__file__).resolve().parent
rows=[json.loads(line) for line in (root/"laptop_mission_cycles.jsonl").read_text(encoding="utf-8").splitlines()]
assert len(rows)==32
def stats(values):
    values=sorted(values)
    if not values:
        return {"n":0}
    def quantile(p):
        x=(len(values)-1)*p
        i=int(x)
        return values[i]+(x-i)*(values[min(i+1,len(values)-1)]-values[i])
    return {"n":len(values),"median":median(values),"p95":quantile(.95),"p99":quantile(.99),"max":max(values)}

groups=defaultdict(list)
pairs=defaultdict(dict)
for row in rows:
    groups[row["method"]].append(row)
    key=(row["scenario"],row["rotation_enabled"])
    assert row["method"] not in pairs[key]
    pairs[key][row["method"]]=row
assert len(pairs)==8 and all(set(arms)==set(groups) for arms in pairs.values())
summary={}
for name,group in groups.items():
    complete=[r for r in group if r["completed"]]
    assert all(r["mission_completion_verified"] for r in complete)
    summary[name]={"runs":len(group),"completed":len(complete),
        "unsafe_approvals":sum(r["unsafe_approvals"] for r in group),
        "execution_collisions":sum(r["execution_collisions"] for r in group),
        "execution_unverified":sum(r["execution_unverified"] for r in group),
        "attempt_cycles":stats([r["cycle_measurement"]["mission_process_cycles"] for r in group]),
        "completed_cycles":stats([r["cycle_measurement"]["mission_process_cycles"] for r in complete]),
        "plan_cycles":stats([v for r in group for v in r["cycle_measurement"]["local_plan_cycles"]]),
        "plan_calls":sum(len(r["cycle_measurement"]["local_plan_cycles"]) for r in group)}
paired={}
for name in groups:
    if name=="motion_primitive_search":
        continue
    matches=[(p["motion_primitive_search"],p[name]) for p in pairs.values()
             if p["motion_primitive_search"]["completed"] and p[name]["completed"]]
    paired[name]={"joint_completed":len(matches),
        "astar_cycles":stats([a["cycle_measurement"]["mission_process_cycles"] for a,b in matches]),
        "candidate_cycles":stats([b["cycle_measurement"]["mission_process_cycles"] for a,b in matches]),
        "A_star_minus_candidate_cycles":stats([a["cycle_measurement"]["mission_process_cycles"]-
                                   b["cycle_measurement"]["mission_process_cycles"] for a,b in matches])}
(root/"laptop_mission_cycle_summary.json").write_text(json.dumps({"runs":32,
    "scope":"fresh fixed local tickets; includes simulated providers, independent oracle and V5",
    "methods":summary,"paired_completed":paired},indent=2)+"\n",encoding="utf-8")
