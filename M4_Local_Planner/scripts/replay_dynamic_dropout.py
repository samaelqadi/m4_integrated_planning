"""Replay the seeded missed-moving-obstacle case with the current simulator."""
from __future__ import annotations

import json
from pathlib import Path

from local_planner.campaign import run_mission
from run_additional_validation import floorplan_case
from run_campaign import source_hash

ROOT=Path(__file__).resolve().parents[1]
OUTPUT=ROOT/"results"/"dynamic_dropout_compacted_replay.json"


def main():
    case=floorplan_case(16)
    record=run_mission(case,"dynamic_window",False,operation_trace=True)
    result={"case_index":16,"scenario":case.case_id,"method":"dynamic_window",
        "rotation_enabled":False,"source_sha256":source_hash(),"timers_used":False,
        "record":record}
    OUTPUT.write_text(json.dumps(result,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"result_file":str(OUTPUT),"scenario":case.case_id,
        "outcome":record["outcome"],"unresolved_reason":record["unresolved_reason"],
        "unsafe_approvals":record["unsafe_approvals"],
        "execution_collisions":record["execution_collisions"],
        "maximum_known_free_regions":max((x.get("evidence_region_counts",{}).get(
            "known_free",0) for x in record["per_decision_trace"]),default=0),
        "decisions":record["decisions"]},sort_keys=True))


if __name__=="__main__":
    main()
