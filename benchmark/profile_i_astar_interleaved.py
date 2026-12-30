"""Interleave exact A* variants in one laptop process on fresh clearances."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import sys

from laptop_cycles import cycles

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--root",type=Path,required=True)
parser.add_argument("--reference",type=Path,required=True)
parser.add_argument("--output",type=Path,required=True)
args=parser.parse_args()
root=args.root.resolve()
reference=args.reference.resolve()
package="M4_Local_Planner/local_planner"
for name in ("geometry.py","contracts.py","providers.py"):
    assert (root/package/name).read_bytes()==(reference/package/name).read_bytes(),name
sys.path[:0]=[str(root/"M4_Local_Planner"),str(root)]
dll=os.add_dll_directory("C:/msys64/ucrt64/bin")
from local_planner import algorithms
from local_planner.contracts import GlobalEdgeTicket, Mode, Movement
from local_planner.providers import IntegratedV5QuoteAdapter, SimMotionControl
from scripts.compare_controlled_packages import make_case

spec=importlib.util.spec_from_file_location("local_planner.astar_cycle_reference",reference/package/"algorithms.py")
previous=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=previous
spec.loader.exec_module(previous)
classes={"baseline":previous.LocalPlanner,"optimized":algorithms.LocalPlanner}
rows=[]
calibration=make_case("clear",109,"astar_interleaved_development")
for cls in classes.values():
    cls.for_m4(SimMotionControl(calibration.capabilities(False)),IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5))

for family_index,family in enumerate(("static_walk","mixed_walk","static_flight","mixed_flight")):
    for index in (110,111):
        case=make_case(family,index,"astar_interleaved_development")
        observation=case.observe(case.start,0,map_revision=1,obstacle_revision=1,localization_revision=1)
        move=Movement.FLY if case.mode is Mode.FLY else Movement.FORWARD
        ticket=GlobalEdgeTicket(case.case_id,"map",1,1,1,10,1,1,2,move,case.start,case.targets[0])
        for rotation in (False,True):
            outputs=[]
            for repetition in range(4):
                arms=("baseline","optimized") if (family_index+index+rotation+repetition)%2==0 else ("optimized","baseline")
                pair={}
                for arm in arms:
                    planner=classes[arm].for_m4(SimMotionControl(case.capabilities(rotation)),
                                 IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5))
                    start=cycles()
                    result=planner.plan(ticket,observation,case.start)
                    cpu_cycles=cycles()-start
                    behavior={"decision":result["kind"],"quote":result.get("quote_v5"),
                              "trajectory_digest":algorithms.trajectory_digest(result["trajectory"])
                              if "trajectory" in result else None,"operations":planner.counters}
                    pair[arm]=(cpu_cycles,behavior)
                assert pair["baseline"][1]==pair["optimized"][1],(family,index,rotation,repetition)
                outputs.append({"repetition":repetition,"order":arms,"baseline_cycles":pair["baseline"][0],
                                "optimized_cycles":pair["optimized"][0],"decision_and_counters":pair["baseline"][1]})
            rows.append({"scenario":case.case_id,"rotation":rotation,"paired_repetitions":outputs})
        print(family,index,flush=True)
with args.output.open("x",encoding="utf-8",newline="\n") as stream:
    json.dump({"counter":"QueryProcessCycleTime","seed":433455,"locked_used":False,"rows":rows},stream,indent=2)
