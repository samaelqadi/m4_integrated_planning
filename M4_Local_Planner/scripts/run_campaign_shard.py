"""Run a disjoint index range of a primary source-redacted campaign."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.campaign import run_mission
from local_planner.motion_models import SyntheticKinematicMotionModel
from local_planner.scenarios import MASTER_SEED, PRIMARY_SPLITS, generate_dataset, rng_for
from run_campaign import source_hash


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--split", choices=PRIMARY_SPLITS,
                        default="development")
    parser.add_argument("--methods",nargs="+",choices=LocalPlanner.METHODS,
                        default=list(LocalPlanner.METHODS))
    parser.add_argument("--rotation-cost",type=float,default=.5)
    parser.add_argument("--mpc-model-variant",choices=tuple(
        SyntheticKinematicMotionModel.PROFILES),default="nominal")
    parser.add_argument("--start", type=int, required=True)
    parser.add_argument("--end", type=int, required=True)
    parser.add_argument("--existing", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cases = generate_dataset(args.split)
    if not 0 <= args.start < args.end <= len(cases):
        raise SystemExit(f"scenario range must be within [0, {len(cases)})")
    existing = set()
    existing_path=Path(args.existing)
    output_path=Path(args.output)
    if existing_path.resolve()==output_path.resolve():
        raise SystemExit("checkpoint and shard output must be different files")
    if existing_path.exists():
        existing_manifest_path=existing_path.with_suffix(existing_path.suffix+".manifest.json")
        if not existing_manifest_path.is_file():
            raise SystemExit("checkpoint is missing its source manifest")
        existing_manifest=json.loads(existing_manifest_path.read_text(encoding="utf-8"))
        if (existing_manifest.get("split")!=args.split or
                existing_manifest.get("master_seed")!=MASTER_SEED or
                existing_manifest.get("source_sha256")!=source_hash() or
                existing_manifest.get("candidate_methods")!=list(args.methods) or
                existing_manifest.get("rotation_conditions")!=["enabled","disabled"] or
                existing_manifest.get("rotation_cost_per_rad")!=args.rotation_cost or
                existing_manifest.get("mpc_model_variant","nominal")!=args.mpc_model_variant):
            raise SystemExit("checkpoint source, split, method list, or conditions differ")
        for line in existing_path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                if (row.get("split")!=args.split or
                        row.get("rotation_cost_per_rad")!=args.rotation_cost or
                        (row.get("mpc_model_variant") is not None and
                         row.get("mpc_model_variant")!=args.mpc_model_variant) or
                        row.get("method") not in args.methods or
                        row.get("rotation_enabled") not in (True,False)):
                    raise SystemExit("checkpoint row has an incompatible split or arm condition")
                existing.add((row["scenario"], row["method"],
                              bool(row["rotation_enabled"])))
    methods = tuple(args.methods)
    rotations = (True, False)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    expected=len([case for case in cases if args.start<=case.index<args.end])*len(methods)*2
    initial_manifest={"split":args.split,"master_seed":MASTER_SEED,
        "scenario_range":[args.start,args.end],"candidate_methods":list(methods),
        "rotation_conditions":["enabled","disabled"],
        "rotation_cost_per_rad":args.rotation_cost,"actual_run_count":0,
        "mpc_model_variant":args.mpc_model_variant,
        "planned_run_count":expected,"existing_checkpoint":str(existing_path),
        "existing_checkpoint_arms_skipped":0,
        "existing_checkpoint_records_seen":len(existing),
        "source_sha256":source_hash(),"timers_used":False,
        "cpu_cycles":"N/A (no Jetson PMU counters available)"}
    output_path.with_suffix(output_path.suffix+".manifest.json").write_text(
        json.dumps(initial_manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    completed = skipped = 0
    with output_path.open("w", encoding="utf-8") as stream:
        for case in cases:
            if not args.start <= case.index < args.end:
                continue
            paired = [(method, rotation) for method in methods for rotation in rotations]
            rng_for(args.split, case.index, case.family,
                    "campaign_run_order").shuffle(paired)
            for method, rotation in paired:
                key = (case.case_id, method, rotation)
                if key in existing:
                    skipped += 1
                    continue
                record = run_mission(case, method, rotation,
                                     rotation_cost_per_rad=args.rotation_cost,
                                     mpc_model_variant=args.mpc_model_variant)
                stream.write(json.dumps(record, sort_keys=True,
                                        separators=(",", ":")) + "\n")
                stream.flush()
                completed += 1
                if completed and completed % 50 == 0:
                    print(json.dumps({"scenario_range": [args.start, args.end],
                                      "completed_arms": completed}), flush=True)
    manifest = {"split": args.split, "master_seed": MASTER_SEED,
        "scenario_range": [args.start, args.end], "candidate_methods": list(methods),
        "rotation_conditions": ["enabled", "disabled"],
        "rotation_cost_per_rad": args.rotation_cost, "actual_run_count": completed,
        "mpc_model_variant":args.mpc_model_variant,
        "existing_checkpoint": str(args.existing),
        "existing_checkpoint_arms_skipped": skipped,
        "existing_checkpoint_records_seen": len(existing),
        "source_sha256": source_hash(), "timers_used": False,
        "cpu_cycles": "N/A (no Jetson PMU counters available)"}
    output_path.with_suffix(output_path.suffix + ".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, sort_keys=True), flush=True)


if __name__ == "__main__":
    main()
