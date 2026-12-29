"""Verify and merge checkpoint plus disjoint tiny-graph shard outputs."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.scenarios import MASTER_SEED
from run_campaign import source_hash
from run_additional_validation import graph_case


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--shards", nargs="+", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    inputs = [args.checkpoint, *args.shards]
    records = []
    for path in inputs:
        if path.exists():
            records.extend(json.loads(line) for line in
                           path.read_text(encoding="utf-8").splitlines()
                           if line.strip())
    expected = {(graph_case(index)[0].case_id, method, rotation)
                for index in range(120) for method in LocalPlanner.METHODS
                for rotation in (False, True)}
    keys = [(row["scenario"], row["method"], bool(row["rotation_enabled"]))
            for row in records]
    if len(keys) != len(set(keys)):
        raise SystemExit("duplicate graph/method/rotation arm in merge inputs")
    if set(keys) != expected:
        raise SystemExit(f"incomplete graph arms: found {len(set(keys))}, expected {len(expected)}")
    if not all(row.get("directed_graph_oracle_ok") for row in records):
        raise SystemExit("a selected directed route failed its graph oracle")
    transition_families = {}
    for row in records:
        if row["family"] == "tiny_directed_graph_transition":
            transition_families[row["scenario"]] = bool(row["authorized_transition"])
    if len(transition_families) != 40 or sum(transition_families.values()) != 32:
        raise SystemExit("transition authorization mix does not match 32/40")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    checkpoint_copy = args.output.with_name(
        "tiny_directed_graphs_checkpoint_pre_shards.jsonl")
    if args.checkpoint.exists() and not checkpoint_copy.exists():
        checkpoint_copy.write_bytes(args.checkpoint.read_bytes())
    temporary = args.output.with_suffix(args.output.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        for row in records:
            stream.write(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n")
    temporary.replace(args.output)
    manifest = {"master_seed": MASTER_SEED, "methods": list(LocalPlanner.METHODS),
        "rotation_conditions": ["disabled", "enabled"], "providers": 1,
        "repetitions": 1, "graphs": 120, "actual_run_count": len(records),
        "directed_graph_oracle": "check generated directed route and independently audit every swept trajectory against hidden geometry",
        "authorized_transition_fixtures": sum(transition_families.values()),
        "unauthorized_transition_fixtures": 40 - sum(transition_families.values()),
        "source_sha256": source_hash(), "timers_used": False,
        "cpu_cycles": "N/A (no valid Jetson PMU counters available)",
        "locked_sets_read": False, "inputs": [str(path) for path in inputs]}
    args.output.with_suffix(args.output.suffix + ".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, sort_keys=True), flush=True)


if __name__ == "__main__":
    main()
