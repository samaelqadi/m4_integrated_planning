"""Compare M4 A* against deterministic and continuous sampling portfolios."""
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
from dataclasses import replace
import json
from pathlib import Path
import random

from local_planner.algorithms import LocalPlanner
from local_planner.scenarios import M4_SIMULATION_GEOMETRY,_make_case
from scripts.compare_controlled_packages import make_case
from profile_i_compare_local import module

METHODS=("motion_primitive_search","primitive_then_continuous_sampling",
         "primitive_then_deterministic_sampling","continuous_sampling_then_primitive",
         "deterministic_sampling_then_primitive")


def run(job):
    study,cohort,family,index,rotation=job
    campaign=module("local_planner.exact_portfolio_campaign",study/"local_planner/campaign.py")
    if cohort=="controlled":
        scenario=make_case(family,index,"exact_portfolio_controlled_development")
    else:
        scenario=_make_case("exact_portfolio_incremental_development",family,index)
        scenario=replace(scenario,base_capabilities=replace(scenario.base_capabilities,
                                                          robot_geometry=M4_SIMULATION_GEOMETRY))
    order=list(METHODS)
    random.Random(f"433455-{cohort}-{family}-{index}-{rotation}").shuffle(order)
    rows=[]
    for sequence,method in enumerate(order):
        row=campaign.run_mission(scenario,method,rotation,params=dict(LocalPlanner.M4_PARAMETERS),
                                local_retry_budget=12,operation_trace=False)
        row.update(observation_cohort=cohort,paired_order=sequence)
        rows.append(row)
    return rows


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--workers",type=int,default=3)
    args=parser.parse_args()
    setups=(("controlled","mixed_walk"),("controlled","mixed_flight"),
            ("controlled","dynamic_flight"),("incremental","cluttered_walk"),
            ("incremental","occluded_rooms"),("incremental","fly_crossing"))
    jobs=[(args.study.resolve(),c,f,i,r) for c,f in setups for i in (120,121) for r in (False,True)]
    with args.output.open("x",encoding="utf-8",newline="\n") as stream, ProcessPoolExecutor(args.workers) as pool:
        for task in as_completed([pool.submit(run,job) for job in jobs]):
            group=task.result()
            for row in group:
                stream.write(json.dumps(row,separators=(",",":"))+"\n")
            stream.flush()
            print(group[0]["scenario"],group[0]["rotation_enabled"],sum(r["completed"] for r in group),flush=True)
