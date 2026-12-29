"""Compare untracked-motion bounds on the seeded missed-mover replay."""
from __future__ import annotations

from dataclasses import replace
import hashlib
import json
from pathlib import Path

from local_planner.campaign import run_mission
from run_additional_validation import floorplan_case
from run_campaign import source_hash

ROOT=Path(__file__).resolve().parents[1]
OUTPUT=ROOT/"results"/"dynamic_dropout_sensitivity.json"


def main():
    base=floorplan_case(16)
    bounds=(
        ("no_future_motion_bound",0.0,0.0),
        ("sampled_fixture_bound",base.sensor.untracked_motion_speed_bound_mps,
         base.sensor.untracked_motion_acceleration_bound_mps2),
        ("two_x_fixture_bound",2*base.sensor.untracked_motion_speed_bound_mps,
         2*base.sensor.untracked_motion_acceleration_bound_mps2),
    )
    rows=[]
    for name,speed,acceleration in bounds:
        sensor=replace(base.sensor,untracked_motion_speed_bound_mps=speed,
                       untracked_motion_acceleration_bound_mps2=acceleration)
        case=replace(base,sensor=sensor)
        record=run_mission(case,"dynamic_window",False,operation_trace=True)
        rows.append({"condition":name,"untracked_speed_bound_mps":speed,
                     "untracked_acceleration_bound_mps2":acceleration,
                     "record":record})
    result={"scenario":base.case_id,"scenario_index":16,
        "candidate_method":"dynamic_window","rotation_enabled":False,
        "master_seed":433455,"actual_run_count":len(rows),
        "source_sha256":source_hash(),"timers_used":False,
        "cpu_cycles":"N/A (no valid Jetson PMU counters available)",
        "conditions":rows}
    OUTPUT.write_text(json.dumps(result,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"result_file":str(OUTPUT),"source_sha256":result["source_sha256"],
        "conditions":[{"condition":row["condition"],
            "unsafe_approvals":row["record"]["unsafe_approvals"],
            "execution_collisions":row["record"]["execution_collisions"],
            "outcome":row["record"]["outcome"],
            "dilations":sum(item.get("local",{}).get("dynamic_unknown_dilations",0)
                            for item in row["record"].get("per_decision_trace",()))}
            for row in rows]},sort_keys=True),flush=True)


if __name__=="__main__":
    main()
