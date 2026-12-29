"""Resume a bounded index range of the tiny directed-graph comparison."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from local_planner.campaign import run_mission
from local_planner.scenarios import MASTER_SEED, rng_for
from run_additional_validation import METHODS, graph_case
from run_campaign import source_hash


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--start", type=int, required=True)
    parser.add_argument("--end", type=int, required=True)
    parser.add_argument("--existing", type=Path, required=True,
                        help="checkpointed tiny graph output to preserve and skip")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not 0 <= args.start < args.end <= 120:
        raise SystemExit("graph range must be within [0, 120)")
    existing = set()
    if args.existing.exists():
        for line in args.existing.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                existing.add((row["scenario"], row["method"],
                              bool(row["rotation_enabled"])))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    completed = 0
    skipped = 0
    with args.output.open("w", encoding="utf-8") as stream:
        for index in range(args.start, args.end):
            case, metadata = graph_case(index)
            paired = [(method, rotation) for method in METHODS
                      for rotation in (False, True)]
            rng_for(case.split, case.index, case.family,
                    "campaign_run_order").shuffle(paired)
            for method, rotation in paired:
                key = (case.case_id, method, rotation)
                if key in existing:
                    skipped += 1
                    continue
                record = run_mission(case, method, rotation,
                                     rotation_cost_per_rad=.5)
                record.update({"dataset_kind": "tiny_directed_graph", **metadata})
                stream.write(json.dumps(record, sort_keys=True,
                                        separators=(",", ":")) + "\n")
                stream.flush()
                completed += 1
                if completed and completed % 50 == 0:
                    print(json.dumps({"graph_range": [args.start, args.end],
                                      "completed_arms": completed}), flush=True)
    manifest = {"master_seed": MASTER_SEED, "graph_range": [args.start, args.end],
                "candidate_methods": list(METHODS),
                "rotation_conditions": ["disabled", "enabled"],
                "actual_run_count": completed, "existing_checkpoint": str(args.existing),
                "existing_checkpoint_arms_skipped": skipped,
                "existing_checkpoint_records_seen": len(existing),
                "source_sha256": source_hash(), "timers_used": False,
                "cpu_cycles": "N/A (no valid Jetson PMU counters available)"}
    args.output.with_suffix(args.output.suffix + ".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, sort_keys=True), flush=True)


if __name__ == "__main__":
    main()
