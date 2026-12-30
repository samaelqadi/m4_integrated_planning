"""Measure complete local-ticket attempts on a fresh matched laptop cohort."""
import importlib.util
import json
from pathlib import Path
import random
import sys
from types import SimpleNamespace

from laptop_cycles import cycles

root=Path(sys.argv[1]).resolve()
study=Path(sys.argv[2]).resolve()
output=Path(sys.argv[3])
sys.path[:0]=[str(root/"M4_Local_Planner"),str(root)]
from local_planner import algorithms
from scripts.compare_controlled_packages import make_case


def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec)
    sys.modules[name]=module
    spec.loader.exec_module(module)
    return module

candidate=load("local_planner.comparison_candidates",study/"local_planner/comparison_candidates.py")
prototype=load("local_planner.laptop_prototypes",study/"local_planner/algorithms.py")
campaign=load("local_planner.laptop_campaign",study/"local_planner/campaign.py")
campaign.tracemalloc=SimpleNamespace(start=lambda:None,stop=lambda:None,reset_peak=lambda:None,
                                    get_traced_memory=lambda:(0,0))
arms=("motion_primitive_search",candidate.DWA,candidate.MPPI,candidate.TEB)
with output.open("x",encoding="utf-8") as stream:
    for family in ("static_walk","mixed_walk","static_flight","mixed_flight"):
        scenario=make_case(family,93,"package_development_v1")
        for rotation in (False,True):
            order=list(arms)
            random.Random(f"{family}-{rotation}").shuffle(order)
            for name in order:
                decision_cycles=[]
                def planner_for(method,*a,**kw):
                    cls=algorithms.LocalPlanner if method==arms[0] else prototype.LocalPlanner
                    planner=cls(method,*a,**kw)
                    plan=planner.plan
                    def counted_plan(*args,**kwargs):
                        start=cycles()
                        result=plan(*args,**kwargs)
                        decision_cycles.append(cycles()-start)
                        return result
                    planner.plan=counted_plan
                    return planner
                campaign.LocalPlanner=planner_for
                start=cycles()
                r=campaign.run_mission(scenario,name,rotation,params=dict(algorithms.LocalPlanner.M4_PARAMETERS),
                                       local_retry_budget=12,operation_trace=False)
                elapsed=cycles()-start
                r.pop("peak_traced_bytes",None)
                r.pop("per_decision_peak_bytes",None)
                for row in r.get("per_decision_trace",()):
                    row.pop("peak_bytes",None)
                r["cycle_measurement"]={"mission_process_cycles":elapsed,
                    "local_plan_cycles":decision_cycles,"counter":"QueryProcessCycleTime",
                    "scope":"fixed local ticket simulation; includes oracle, simulated execution, pricing and recovery; Python allocation tracing disabled"}
                stream.write(json.dumps(r,separators=(",",":"))+"\n")
                stream.flush()
                print(family,name,rotation,r["outcome"],flush=True)
