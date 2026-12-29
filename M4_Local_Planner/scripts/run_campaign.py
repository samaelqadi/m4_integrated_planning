"""Run paired, count-based Local Planner mission arms; never uses wall timers."""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
from collections import Counter
import hashlib
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.motion_models import SyntheticKinematicMotionModel
from local_planner.scenarios import CAMPAIGN_SPLITS, M4_SIMULATION_GEOMETRY, generate_dataset, rng_for
from local_planner.campaign import run_mission

ROOT=Path(__file__).resolve().parents[1]
METHODS=LocalPlanner.METHODS


def source_hash():
    digest=hashlib.sha256()
    paths=list((ROOT/"local_planner").glob("*.py")) + [
        ROOT/"scripts"/"run_campaign.py",
        ROOT/"scripts"/"run_campaign_shard.py",
        ROOT/"scripts"/"merge_campaign_shards.py",
        ROOT/"scripts"/"summarize_campaign.py",
        ROOT/"scripts"/"audit_current_results.py",
        ROOT/"scripts"/"audit_locked_campaigns.py",
        ROOT/"seed_manifest.json"]
    for path in sorted(paths):
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def verify_locked_freeze(split,output,freeze_manifest,rotation_cost,
                         requested_methods,requested_rotations,
                         requested_mpc_model_variant="nominal", requested_geometry=None,
                         requested_planner_params=None):
    freeze=Path(freeze_manifest)
    if not freeze.is_absolute():
        freeze=ROOT/freeze
    if not freeze.is_file():
        raise SystemExit(f"refusing to generate {split}: freeze manifest {freeze} is absent")
    record=json.loads(freeze.read_text(encoding="utf-8"))
    if record.get("source_sha256")!=source_hash():
        raise SystemExit(f"refusing to generate {split}: source changed after candidate freeze")
    if not record.get("locked_evaluation_authorized"):
        raise SystemExit(f"refusing to generate {split}: frozen candidate record is incomplete")
    methods=record.get("candidate_methods",())
    if not methods or len(methods)!=len(set(methods)) or not set(methods)<=set(METHODS):
        raise SystemExit(f"refusing to generate {split}: frozen method set is invalid")
    frozen=record.get("frozen_parameters",{})
    if list(requested_methods)!=record.get("candidate_methods"):
        raise SystemExit(f"refusing to generate {split}: requested methods differ from freeze")
    if list(requested_rotations)!=frozen.get("rotation_conditions"):
        raise SystemExit(f"refusing to generate {split}: requested rotations differ from freeze")
    if frozen.get("rotation_cost_per_rad")!=rotation_cost:
        raise SystemExit(f"refusing to generate {split}: rotation quote input differs from freeze")
    if frozen.get("mpc_model_variant")!=requested_mpc_model_variant:
        raise SystemExit(f"refusing to generate {split}: MPC model variant differs from freeze")
    if frozen.get("robot_geometry")!=requested_geometry:
        raise SystemExit(f"refusing to generate {split}: robot geometry differs from freeze")
    if frozen.get("planner_params",{})!=(requested_planner_params or {}):
        raise SystemExit(f"refusing to generate {split}: planner parameters differ from freeze")
    if frozen.get("local_retries_per_ticket")!=5:
        raise SystemExit(f"refusing to generate {split}: local retry budget differs from freeze")
    if split not in record.get("locked_splits",()):
        raise SystemExit(f"refusing to generate {split}: split is not authorized by this freeze")
    if split not in ("standard_v2_locked","ood_v2_locked"):
        raise SystemExit(f"refusing to generate {split}: only versioned final locked splits are accepted")
    audit=Path(output).with_suffix(Path(output).suffix+".freeze.json")
    audit.write_text(json.dumps({"split":split,"source_sha256":source_hash(),
        "freeze_manifest":str(freeze),"freeze_record":record},
        sort_keys=True,indent=2)+"\n",encoding="utf-8")


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--split",choices=CAMPAIGN_SPLITS,
                        default="development")
    parser.add_argument("--output",required=True)
    parser.add_argument("--methods",nargs="+",choices=METHODS,default=list(METHODS))
    parser.add_argument("--rotation",nargs="+",choices=("enabled","disabled"),
                        default=("enabled","disabled"))
    parser.add_argument("--rotation-cost",type=float,default=.5)
    parser.add_argument("--mpc-model-variant",choices=tuple(
        SyntheticKinematicMotionModel.PROFILES),default="nominal",
        help="synthetic model sensitivity profile for the MPC arm")
    parser.add_argument("--freeze-manifest",type=Path,default=ROOT/"freeze_manifest.json",
                        help="locked-evaluation freeze record; defaults to the historical manifest")
    parser.add_argument("--trace",action="store_true",
                        help="include detailed per-decision trajectories and evidence")
    parser.add_argument("--m4-geometry",action="store_true",
                        help="use drawing-based body and explicit synthetic transition and near-field fixtures")
    parser.add_argument("--indices",nargs="+",type=int,
                        help="select development or validation scenario indices for a diagnostic run")
    parser.add_argument("--reuse-segments",action="store_true")
    parser.add_argument("--longest-prefix-first",action="store_true")
    parser.add_argument("--dynamic-wait",action="store_true")
    parser.add_argument("--local-viewpoint-steps",action="store_true")
    args=parser.parse_args()
    output=Path(args.output)
    geometry = M4_SIMULATION_GEOMETRY if args.m4_geometry else None
    geometry_manifest = None if geometry is None else {
        "geometry": asdict(geometry), "simulated_near_range_m": .65}
    # Compare the serialized form, so tuples and JSON arrays have one
    # representation in freeze records.
    geometry_manifest=json.loads(json.dumps(geometry_manifest))
    planner_params={}
    if args.reuse_segments:
        planner_params["reuse_segment_checks"]=True
    if args.longest_prefix_first:
        planner_params["longest_prefix_first"]=True
    if args.dynamic_wait:
        planner_params["dynamic_wait_enabled"]=True
    if args.local_viewpoint_steps:
        planner_params["local_viewpoint_steps"]=True
    if args.split.endswith("_locked"):
        if args.indices is not None:
            parser.error("locked validation runs the full frozen split")
        verify_locked_freeze(args.split,args.output,args.freeze_manifest,args.rotation_cost,
                             args.methods,args.rotation,args.mpc_model_variant,geometry_manifest,planner_params)
    scenarios=generate_dataset(args.split)
    if args.indices is not None:
        if (len(set(args.indices))!=len(args.indices)
                or not set(args.indices)<={case.index for case in scenarios}):
            parser.error("indices must be distinct scenario indices present in the split")
        chosen=set(args.indices)
        scenarios=tuple(case for case in scenarios if case.index in chosen)
    if geometry is not None:
        scenarios=tuple(replace(case, sensor=replace(case.sensor,near_range_m=.65),
                                base_capabilities=replace(case.base_capabilities,robot_geometry=geometry))
                        for case in scenarios)
    rotations=tuple(value=="enabled" for value in args.rotation)
    run_count=len(scenarios)*len(args.methods)*len(rotations)
    output.parent.mkdir(parents=True,exist_ok=True)
    route_ticket_counts=dict(sorted(Counter(len(case.targets) for case in scenarios).items()))
    manifest={"split":args.split,"master_seed":433455,"scenarios":len(scenarios),
        "candidate_methods":args.methods,"rotation_conditions":["enabled" if x else "disabled" for x in rotations],
        "robot_geometry":geometry_manifest,"diagnostic_indices":args.indices,
        "planner_params":planner_params,
        "mpc_model_variant":args.mpc_model_variant,
        "rotation_cost_per_rad":args.rotation_cost,"actual_run_count":run_count,
        "source_sha256":source_hash(),"count_budget":{
            "route_ticket_count_by_scenario":route_ticket_counts,
            "total_route_tickets_per_candidate":sum(len(case.targets) for case in scenarios),
            "local_retries_per_ticket":5},
        "run_order":"per-environment deterministic shuffle with independent campaign_run_order stream",
        "detailed_trace":args.trace,"timers_used":False,
        "freeze_manifest":(str(args.freeze_manifest) if args.split.endswith("_locked") else None),
        "cpu_cycles":"N/A (no Jetson PMU counters available)"}
    output.with_suffix(output.suffix+".manifest.json").write_text(
        json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    completed=0
    arms=[]
    for case in scenarios:
        paired=[(method,rotation) for method in args.methods for rotation in rotations]
        rng_for(args.split,case.index,case.family,"campaign_run_order").shuffle(paired)
        arms.extend((case,method,rotation) for method,rotation in paired)
    with output.open("w",encoding="utf-8") as stream:
        for case,method,rotation in arms:
            record=run_mission(case,method,rotation,
                rotation_cost_per_rad=args.rotation_cost,operation_trace=args.trace,
                mpc_model_variant=args.mpc_model_variant,params=planner_params)
            stream.write(json.dumps(record,sort_keys=True,separators=(",",":"))+"\n")
            stream.flush()
            completed+=1
            if completed%50==0 or completed==run_count:
                print(json.dumps({"completed_arms":completed,"actual_run_count":run_count,
                                  "split":args.split}),flush=True)
    print(json.dumps({"result_file":str(output),**manifest},sort_keys=True),flush=True)


if __name__=="__main__":
    main()
