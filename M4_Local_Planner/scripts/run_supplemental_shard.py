"""Run a disjoint floorplan or tiny-directed-graph comparison shard."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.campaign import run_mission
from local_planner.scenarios import MASTER_SEED, rng_for
from run_additional_validation import floorplan_case, graph_case
from run_campaign import source_hash

LIMITS={"floorplans":40,"tiny_directed_graphs":120}


def make_case(dataset,index):
    if dataset=="floorplans":
        case=floorplan_case(index)
        metadata={"floorplan_topology":case.family,
            "obstacle_count":len(case.obstacles_truth),
            "moving_obstacle_count":len(case.dynamic_truth)}
        return case,metadata
    case,metadata=graph_case(index)
    return case,metadata


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--dataset",choices=tuple(LIMITS),required=True)
    parser.add_argument("--start",type=int,required=True)
    parser.add_argument("--end",type=int,required=True)
    parser.add_argument("--methods",nargs="+",choices=LocalPlanner.METHODS,
                        default=list(LocalPlanner.METHODS))
    parser.add_argument("--rotation",nargs="+",choices=("enabled","disabled"),
                        default=("enabled","disabled"))
    parser.add_argument("--rotation-cost",type=float,default=.5)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    if not 0<=args.start<args.end<=LIMITS[args.dataset]:
        raise SystemExit(f"index range must be inside [0,{LIMITS[args.dataset]})")
    rotations=tuple(value=="enabled" for value in args.rotation)
    run_count=(args.end-args.start)*len(args.methods)*len(rotations)
    output=args.output; output.parent.mkdir(parents=True,exist_ok=True)
    manifest={"dataset":args.dataset,"scenario_range":[args.start,args.end],
        "master_seed":MASTER_SEED,"candidate_methods":list(args.methods),
        "rotation_conditions":["enabled" if value else "disabled" for value in rotations],
        "rotation_cost_per_rad":args.rotation_cost,"actual_run_count":run_count,
        "source_sha256":source_hash(),"timers_used":False,
        "cpu_cycles":"N/A (no valid Jetson PMU counters available)",
        "locked_sets_read":False,
        "run_order":"independent scenario stream campaign_run_order"}
    output.with_suffix(output.suffix+".manifest.json").write_text(
        json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    completed=0
    with output.open("w",encoding="utf-8") as stream:
        for index in range(args.start,args.end):
            case,metadata=make_case(args.dataset,index)
            paired=[(method,rotation) for method in args.methods for rotation in rotations]
            rng_for(case.split,case.index,case.family,"campaign_run_order").shuffle(paired)
            for method,rotation in paired:
                row=run_mission(case,method,rotation,
                    rotation_cost_per_rad=args.rotation_cost)
                row.update({"dataset_kind":args.dataset,**metadata})
                stream.write(json.dumps(row,sort_keys=True,separators=(",",":"))+"\n")
                stream.flush(); completed+=1
                if completed%50==0 or completed==run_count:
                    print(json.dumps({"dataset":args.dataset,"completed_arms":completed,
                        "actual_run_count":run_count}),flush=True)
    print(json.dumps({"result_file":str(output),**manifest},sort_keys=True),flush=True)


if __name__=="__main__":
    main()
