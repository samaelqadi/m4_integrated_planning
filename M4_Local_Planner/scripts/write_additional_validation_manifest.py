"""Validate completed supplemental files and write their aggregate manifest."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.scenarios import MASTER_SEED
from run_additional_validation import floorplan_case, graph_case
from run_campaign import source_hash


def read_rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--results", type=Path, default=Path("results"))
    args = parser.parse_args()
    floor_path = args.results / "independent_floorplans_source_redacted.jsonl"
    graph_path = args.results / "tiny_directed_graphs_source_redacted.jsonl"
    floors = read_rows(floor_path)
    graphs = read_rows(graph_path)
    methods = tuple(LocalPlanner.METHODS)
    expected_floors = {(floorplan_case(i).case_id, method, rotation)
                       for i in range(40) for method in methods
                       for rotation in (False, True)}
    expected_graphs = {(graph_case(i)[0].case_id, method, rotation)
                       for i in range(120) for method in methods
                       for rotation in (False, True)}
    floor_keys = {(r["scenario"], r["method"], bool(r["rotation_enabled"]))
                  for r in floors}
    graph_keys = {(r["scenario"], r["method"], bool(r["rotation_enabled"]))
                  for r in graphs}
    if len(floor_keys) != len(floors) or floor_keys != expected_floors:
        raise SystemExit("independent floorplan file is incomplete or has duplicate arms")
    if len(graph_keys) != len(graphs) or graph_keys != expected_graphs:
        raise SystemExit("tiny directed graph file is incomplete or has duplicate arms")
    if not all(row.get("directed_graph_oracle_ok") for row in graphs):
        raise SystemExit("a tiny graph row failed its directed route oracle")
    transitions = {}
    for row in graphs:
        if row["family"] == "tiny_directed_graph_transition":
            transitions[row["scenario"]] = bool(row["authorized_transition"])
    if len(transitions) != 40 or sum(transitions.values()) != 32:
        raise SystemExit("transition fixture authorization mix is not 32/8")

    manifest = {"master_seed": MASTER_SEED, "methods": list(methods),
        "rotation_conditions": ["disabled", "enabled"], "providers": 1,
        "repetitions": 1,
        "independent_floorplans": {"environments": 40,
            "actual_run_count": len(floors), "raw_file": str(floor_path)},
        "tiny_directed_graphs": {"graphs": 120,
            "actual_run_count": len(graphs), "raw_file": str(graph_path),
            "authorized_transition_fixtures": 32,
            "unauthorized_transition_fixtures": 8,
            "oracle": "directed route membership and independent swept trajectory audit"},
        "actual_run_count": len(floors) + len(graphs),
        "source_sha256": source_hash(), "timers_used": False,
        "cpu_cycles": "N/A (no valid Jetson PMU counters available)",
        "locked_sets_read": False,
        "execution_note": "The 40 floorplans completed in the original runner. Ten tiny-graph checkpoint arms were preserved; disjoint graph-index shards filled the remaining key set, which was verified before merge."}
    output = args.results / "additional_validation_source_redacted.manifest.json"
    output.write_text(json.dumps(manifest, sort_keys=True, indent=2) + "\n",
                      encoding="utf-8")
    print(json.dumps(manifest, sort_keys=True), flush=True)


if __name__ == "__main__":
    main()
