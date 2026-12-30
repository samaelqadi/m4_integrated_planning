"""Paired unlocked M4 local-ticket algorithm comparison on identical evidence."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import importlib.util
import json
from pathlib import Path
import random
import sys

from local_planner import algorithms
from scripts.compare_controlled_packages import make_case


METHOD="motion_primitive_search"
SAMPLING="continuous_trajectory_sampling"


def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    result=importlib.util.module_from_spec(spec)
    sys.modules[name]=result
    spec.loader.exec_module(result)
    return result


def run_cell(job):
    study,family,index,rotation=job
    campaign=module("local_planner.profile_i_comparison_campaign",study/"local_planner/campaign.py")
    candidates=module("local_planner.comparison_candidates",study/"local_planner/comparison_candidates.py")
    prototype=module("local_planner.profile_i_comparison_prototype",study/"local_planner/algorithms.py")
    scenario=make_case(family,index,"profile_i_local_candidate_development_v1")
    methods=[METHOD,SAMPLING,candidates.DWA,candidates.MPPI,candidates.TEB,"global_replan_only"]
    random.Random(f"433455-{family}-{index}-{rotation}").shuffle(methods)
    out=[]
    for order,method in enumerate(methods):
        campaign.LocalPlanner=(algorithms.LocalPlanner if method in (METHOD,SAMPLING,"global_replan_only")
                               else prototype.LocalPlanner)
        r=campaign.run_mission(scenario,method,rotation,params=dict(algorithms.LocalPlanner.M4_PARAMETERS),
                               local_retry_budget=12,operation_trace=False)
        r["paired_order"]=order
        out.append(r)
    return out


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--workers",type=int,default=4)
    args=parser.parse_args()
    families=("static_walk","mixed_walk","static_flight","mixed_flight","dynamic_flight","transition")
    jobs=[(args.study.resolve(),family,index,on) for family in families for index in (103,104) for on in (False,True)]
    with args.output.open("x",encoding="utf-8") as stream, ProcessPoolExecutor(args.workers) as pool:
        for item in as_completed([pool.submit(run_cell,job) for job in jobs]):
            rows=item.result()
            for row in rows:
                stream.write(json.dumps(row,separators=(",",":"))+"\n")
            stream.flush()
            print(rows[0]["scenario"],rows[0]["rotation_enabled"],sum(r["completed"] for r in rows),flush=True)
