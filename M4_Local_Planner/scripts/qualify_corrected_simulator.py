"""Replay corrected simulator contracts without computational timers."""
from __future__ import annotations

import json
from pathlib import Path

from local_planner.contracts import Outcome
from local_planner.providers import FaultPlan
from scripts.integrated_mission_smoke import run_full_mission
from scripts.run_additional_validation import floorplan_case
from local_planner.campaign import run_mission
from run_campaign import source_hash

ROOT=Path(__file__).resolve().parents[1]
OUTPUT=ROOT/"results"/"corrected_simulator_qualification.json"


def main():
    rows=[]
    dynamic_case=floorplan_case(16)
    dynamic=run_mission(dynamic_case,"dynamic_window",False,operation_trace=True)
    rows.append({"qualification":"missed_dynamic_replay","raw":dynamic})

    common={"rotation_enabled":True,"environment_name":"open_room_development",
            "flight_authorized":False,"can_stop":True,"can_hover":False,
            "max_decisions":96}
    complete=run_full_mission("open_room","dynamic_window",**common)
    rows.append({"qualification":"actual_stack_complete_dynamic_window_mission",
                 "raw":complete})

    fallback=run_full_mission("open_room","dynamic_window",**common,
                              force_first_fallback=True)
    rows.append({"qualification":"actual_stack_local_refusal_global_fallback",
                 "raw":fallback})

    partial=run_full_mission("open_room","global_replan_only",**common,
        faults=FaultPlan(execute_outcomes=((1,Outcome.PARTIAL),)))
    rows.append({"qualification":"actual_stack_partial_execution_recovery",
                 "raw":partial})

    stale=run_full_mission("open_room","global_replan_only",**common,
        faults=FaultPlan(stale_feedback_calls=frozenset({1})))
    rows.append({"qualification":"actual_stack_stale_feedback_reconciliation",
                 "raw":stale})

    transition=run_full_mission("takeoff_regions","global_replan_only",
        rotation_enabled=True,environment_name="takeoff_regions_development",
        flight_authorized=True,can_stop=True,can_hover=True,max_decisions=96,
        transition_interruption=Outcome.PARTIAL)
    rows.append({"qualification":"authorized_3d_partial_transition_oracle",
                 "raw":transition})

    report={"master_seed":433455,"actual_run_count":len(rows),
        "timers_used":False,"cpu_cycles":"N/A (no valid Jetson PMU counters available)",
        "locked_sets_read":False,"source_sha256":source_hash(),"runs":rows}
    OUTPUT.write_text(json.dumps(report,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"result_file":str(OUTPUT),"actual_run_count":len(rows),
        "source_sha256":report["source_sha256"],
        "runs":[{"qualification":row["qualification"],
                  "outcome":row["raw"].get("outcome"),
                  "unsafe_approvals":row["raw"].get("unsafe_approvals"),
                  "execution_collisions":row["raw"].get("execution_collisions"),
                  "global_replans":row["raw"].get("global_replans"),
                  "mission_completion_verified":row["raw"].get("mission_completion_verified")}
                 for row in rows]},sort_keys=True))


if __name__=="__main__":
    main()
