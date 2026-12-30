"""Fresh unlocked local-mission parity with actual Windows process cycles."""
from dataclasses import replace
import importlib.util
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

from laptop_cycles import cycles

root=Path(sys.argv[1]).resolve()
output=Path(sys.argv[2])
sys.path[:0]=[str(root/"M4_Local_Planner"),str(root)]
dll=os.add_dll_directory("C:/msys64/ucrt64/bin")
from local_planner import algorithms
study=Path(sys.argv[3]).resolve()
spec=importlib.util.spec_from_file_location("local_planner.primitive_v2_campaign",study/"local_planner/campaign.py")
campaign=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=campaign
spec.loader.exec_module(campaign)
from local_planner.scenarios import _make_case, M4_SIMULATION_GEOMETRY
from scripts.compare_controlled_packages import FAMILIES, make_case

# Avoid allocation tracing during the CPU cycle measurement. Remove its fields.
campaign.tracemalloc=SimpleNamespace(start=lambda:None,stop=lambda:None,reset_peak=lambda:None,
                                    get_traced_memory=lambda:(0,0))
method="motion_primitive_search"
split="primitive_optimization_v3_development"
controlled=[make_case(family,index,split) for family in FAMILIES for index in (98,99)]
partial=[]
for family in ("cluttered_walk","branch_loop","uneven_terrain","occluded_rooms",
               "fly_crossing","fly_corridor","authorized_transition","dead_end"):
    scenario=_make_case(split,family,100)
    partial.append(replace(scenario,base_capabilities=replace(scenario.base_capabilities,
                       robot_geometry=M4_SIMULATION_GEOMETRY)))
with output.open("x",encoding="utf-8") as stream:
    scenarios=controlled+partial
    if len(sys.argv)>4:
        scenarios=[case for case in scenarios if case.family==sys.argv[4]]
    for scenario in scenarios:
        for rotation in (False,True):
            decision_cycles=[]
            outputs=[]
            def planner_for(*args,**kwargs):
                planner=algorithms.LocalPlanner(*args,**kwargs)
                plan=planner.plan
                def counted_plan(*a,**kw):
                    start=cycles()
                    result=plan(*a,**kw)
                    decision_cycles.append(cycles()-start)
                    outputs.append({"kind":result["kind"],"trajectory_digest":
                        algorithms.trajectory_digest(result["trajectory"]) if "trajectory" in result else None,
                        "quote_v5":result.get("quote_v5"),"reason":result.get("reason")})
                    return result
                planner.plan=counted_plan
                return planner
            campaign.LocalPlanner=planner_for
            start=cycles()
            row=campaign.run_mission(scenario,method,rotation,params=dict(algorithms.LocalPlanner.M4_PARAMETERS),
                                     local_retry_budget=12,operation_trace=False)
            elapsed=cycles()-start
            row.pop("peak_traced_bytes",None)
            row.pop("per_decision_peak_bytes",None)
            row["observation_cohort"]="full_fixture" if scenario in controlled else "incremental_sensor_fixture"
            row["decision_outputs"]=outputs
            row["cycle_measurement"]={"mission_process_cycles":elapsed,"local_plan_cycles":decision_cycles,
                 "counter":"QueryProcessCycleTime","scope":"local ticket simulation; includes oracle, execution, pricing and recovery; allocation tracing disabled"}
            stream.write(json.dumps(row,separators=(",",":"))+"\n")
            stream.flush()
            print(scenario.case_id,rotation,row["outcome"],flush=True)
