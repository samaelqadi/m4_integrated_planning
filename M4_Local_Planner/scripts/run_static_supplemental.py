"""Run 12 paired static-only Local Planner environments from seed 433455."""
from __future__ import annotations

from dataclasses import replace
import hashlib
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.campaign import run_mission
from local_planner.scenarios import MASTER_SEED, _make_case, rng_for
from run_campaign import source_hash

ROOT=Path(__file__).resolve().parents[1]
FAMILIES=("open_room","open_room","corridor","corridor",
          "branch_loop","branch_loop","cluttered_walk","cluttered_walk",
          "fly_corridor","fly_corridor","fly_crossing","authorized_transition")


def static_cases():
    cases=[]
    for index,family in enumerate(FAMILIES):
        case=_make_case("static_supplemental",family,index)
        cases.append(replace(case,dynamic_truth=()))
    return tuple(cases)


def main():
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--rotation-cost",type=float,default=.5)
    args=parser.parse_args()
    cases=static_cases()
    methods=tuple(LocalPlanner.METHODS)
    rotations=(False,True)
    run_count=len(cases)*len(methods)*len(rotations)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    manifest={"dataset":"static_supplemental","scenarios":len(cases),
        "scenario_families":list(FAMILIES),"moving_obstacles_per_scenario":0,
        "master_seed":MASTER_SEED,"candidate_methods":list(methods),
        "rotation_conditions":["disabled","enabled"],
        "rotation_cost_per_rad":args.rotation_cost,"actual_run_count":run_count,
        "source_sha256":source_hash(),"runner_sha256":runner_sha256,
        "run_order":"per-environment deterministic shuffle with independent campaign_run_order stream",
        "timers_used":False,
        "cpu_cycles":"N/A (no valid Jetson PMU counters available)",
        "locked_sets_read":False}
    args.output.with_suffix(args.output.suffix+".manifest.json").write_text(
        json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    with args.output.open("w",encoding="utf-8") as stream:
        completed=0
        for case in cases:
            paired=[(method,rotation) for method in methods for rotation in rotations]
            rng_for(case.split,case.index,case.family,"campaign_run_order").shuffle(paired)
            for method,rotation in paired:
                row=run_mission(case,method,rotation,
                    rotation_cost_per_rad=args.rotation_cost)
                row.update({"dataset_kind":"static_supplemental",
                            "moving_obstacle_count":0})
                stream.write(json.dumps(row,sort_keys=True,separators=(",",":"))+"\n")
                stream.flush(); completed+=1
                if completed%50==0 or completed==run_count:
                    print(json.dumps({"completed_arms":completed,
                                      "actual_run_count":run_count}),flush=True)
    print(json.dumps({"result_file":str(args.output),**manifest},sort_keys=True),flush=True)


if __name__=="__main__":
    main()
