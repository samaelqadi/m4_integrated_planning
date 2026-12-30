"""Paired Python allocation peaks for obstructed M4 decisions, without timers."""
import argparse
import gc
import json
from pathlib import Path
import sys
import tracemalloc

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("root",type=Path)
parser.add_argument("output",type=Path)
args=parser.parse_args()
root=args.root.resolve()
sys.path[:0]=[str(root/"M4_Local_Planner"),str(root)]

from local_planner.algorithms import LocalPlanner, trajectory_digest
from local_planner.contracts import GlobalEdgeTicket, Mode, Movement
from local_planner.providers import IntegratedV5QuoteAdapter, SimMotionControl
from scripts.compare_controlled_packages import make_case

rows=[]
for family in ("static_walk","mixed_walk","static_flight","mixed_flight"):
    case=make_case(family,105,"profile_i_memory_development")
    obs=case.observe(case.start,0,map_revision=1,obstacle_revision=1,localization_revision=1)
    ticket=GlobalEdgeTicket(case.case_id,"map",1,1,1,10,1,1,2,
                     Movement.FLY if case.mode==Mode.FLY else Movement.FORWARD,case.start,case.targets[0])
    for rotation in (False,True):
        planner=LocalPlanner.for_m4(SimMotionControl(case.capabilities(rotation)),
                                    IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5))
        gc.collect()
        tracemalloc.start()
        try:
            decision=planner.plan(ticket,obs,case.start)
            _,peak=tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        rows.append({"scenario":case.case_id,"rotation":rotation,"peak_python_bytes":peak,
                     "decision":decision["kind"],"trajectory_digest":trajectory_digest(decision["trajectory"])
                            if "trajectory" in decision else None,"v5":decision.get("quote_v5"),
                     "counters":planner.counters})
with args.output.open("x",encoding="utf-8") as stream:
    json.dump(rows,stream,indent=2)
