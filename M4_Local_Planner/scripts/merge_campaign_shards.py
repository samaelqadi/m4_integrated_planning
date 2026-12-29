"""Verify and merge a primary campaign checkpoint with disjoint shards."""
from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.motion_models import SyntheticKinematicMotionModel
from local_planner.scenarios import MASTER_SEED, PRIMARY_SPLITS, generate_dataset
from run_campaign import source_hash


def read_rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--split", choices=PRIMARY_SPLITS,
                        default="development")
    parser.add_argument("--methods",nargs="+",choices=LocalPlanner.METHODS,
                        default=list(LocalPlanner.METHODS))
    parser.add_argument("--rotation-cost",type=float,default=.5)
    parser.add_argument("--mpc-model-variant",choices=tuple(
        SyntheticKinematicMotionModel.PROFILES),default="nominal")
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--shards", nargs="+", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    inputs = [args.checkpoint, *args.shards]
    rows = []
    input_hashes=[]
    for path in inputs:
        if path.exists():
            manifest_path=path.with_suffix(path.suffix+".manifest.json")
            if not manifest_path.is_file():
                raise SystemExit(f"campaign input is missing its source manifest: {path}")
            item=json.loads(manifest_path.read_text(encoding="utf-8"))
            if (item.get("split")!=args.split or
                    item.get("master_seed")!=MASTER_SEED or
                    item.get("source_sha256")!=source_hash() or
                    item.get("candidate_methods")!=list(args.methods) or
                    item.get("rotation_conditions")!=["enabled","disabled"] or
                    item.get("rotation_cost_per_rad")!=args.rotation_cost or
                    item.get("mpc_model_variant","nominal")!=args.mpc_model_variant):
                raise SystemExit(f"campaign input does not match the current source and conditions: {path}")
            input_hashes.append(item["source_sha256"])
            rows.extend(read_rows(path))
    cases = generate_dataset(args.split)
    methods = tuple(args.methods)
    rotations = (True, False)
    expected = {(case.case_id, method, rotation) for case in cases
                for method in methods for rotation in rotations}
    keys = [(row["scenario"], row["method"], bool(row["rotation_enabled"]))
            for row in rows]
    if len(keys) != len(set(keys)):
        raise SystemExit("duplicate scenario/method/rotation arm in merge inputs")
    if set(keys) != expected:
        raise SystemExit(f"incomplete development arms: found {len(set(keys))}, expected {len(expected)}")
    if any(row.get("rotation_cost_per_rad") != args.rotation_cost for row in rows):
        raise SystemExit("campaign arm has a different rotation quote coefficient")
    if any(row.get("mpc_model_variant") not in (None,args.mpc_model_variant)
           for row in rows):
        raise SystemExit("campaign arm has a different MPC motion-model variant")
    if any(row.get("split") != args.split for row in rows):
        raise SystemExit(f"non-{args.split} row in the {args.split} merge")

    ticket_counts = Counter(len(case.targets) for case in cases)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    checkpoint_copy = args.output.with_name(
        f"{args.split}_consistent_free_checkpoint_pre_shards.jsonl")
    if args.checkpoint.exists() and not checkpoint_copy.exists():
        checkpoint_copy.write_bytes(args.checkpoint.read_bytes())
    temporary = args.output.with_suffix(args.output.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n")
    temporary.replace(args.output)
    input_hashes=[]; method_hashes={}
    for path in inputs:
        manifest_path=path.with_suffix(path.suffix+".manifest.json")
        if manifest_path.is_file():
            item=json.loads(manifest_path.read_text(encoding="utf-8"))
            source=item.get("source_sha256")
            input_hashes.append(source)
            input_hashes.extend(item.get("input_source_sha256s",()))
            mapped=item.get("method_source_sha256s",{})
            for method in item.get("candidate_methods",()):
                if method not in mapped:
                    method_hashes.setdefault(method,set()).add(source)
            for method,hashes in mapped.items():
                method_hashes.setdefault(method,set()).update(hashes)
    manifest = {"split": args.split, "master_seed": MASTER_SEED,
        "scenarios": len(cases), "candidate_methods": list(methods),
        "rotation_conditions": ["enabled", "disabled"],
        "rotation_cost_per_rad": args.rotation_cost,
        "mpc_model_variant":args.mpc_model_variant,"actual_run_count": len(rows),
        "source_sha256": source_hash(),"input_source_sha256s":sorted(set(input_hashes)),
        "input_source_sha256s": sorted(set(value for value in input_hashes if value)),
        "method_source_sha256s": {method:sorted(value for value in hashes if value)
                                  for method,hashes in sorted(method_hashes.items())},
        "count_budget": {"route_ticket_count_by_scenario": dict(sorted(ticket_counts.items())),
            "total_route_tickets_per_candidate": sum(len(case.targets) for case in cases),
            "local_retries_per_ticket": 5},
        "execution_note": "The original checkpoint was retained; disjoint index shards completed missing keys and the full expected key set was verified before merge.",
        "timers_used": False,
        "cpu_cycles": "N/A (no Jetson PMU counters available)",
        "locked_sets_read": False, "inputs": [str(path) for path in inputs]}
    args.output.with_suffix(args.output.suffix + ".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, sort_keys=True), flush=True)


if __name__ == "__main__":
    main()
