"""Verify source-matched current standalone campaign counts and paired keys."""
from __future__ import annotations

import argparse
import collections
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.scenarios import generate_dataset
from run_additional_validation import floorplan_case, graph_case
from run_campaign import source_hash
from run_static_supplemental import static_cases


ROOT = Path(__file__).resolve().parents[1]
METHODS = tuple(LocalPlanner.METHODS)
ROTATIONS = (False, True)


def read_rows(path: Path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def verify_arm_file(name, path, cases, *, expected_cost=None, oracle_field=None):
    rows = read_rows(path)
    expected = {(case.case_id, method, rotation) for case in cases
                for method in METHODS for rotation in ROTATIONS}
    observed = {(row["scenario"], row["method"], bool(row["rotation_enabled"]))
                for row in rows}
    if len(rows) != len(expected) or observed != expected:
        raise SystemExit(f"{name}: paired keys differ ({len(observed)}/{len(expected)})")
    manifest_path = path.with_suffix(path.suffix + ".manifest.json")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    if name in ("development_v2","validation_v2") and manifest.get("split")!=name:
        raise SystemExit(f"{name}: manifest split differs from requested cohort")
    if manifest.get("actual_run_count") != len(expected):
        raise SystemExit(f"{name}: manifest run count differs from raw rows")
    if manifest.get("candidate_methods")!=list(METHODS):
        raise SystemExit(f"{name}: manifest candidate list differs from current source")
    if set(manifest.get("rotation_conditions",()))!={"enabled","disabled"}:
        raise SystemExit(f"{name}: both rotation conditions are not recorded")
    if manifest.get("source_sha256") != source_hash():
        raise SystemExit(f"{name}: source hash differs from current standalone source")
    if manifest.get("timers_used") is not False:
        raise SystemExit(f"{name}: timer use is not explicitly false")
    if expected_cost is not None and any(
            row.get("rotation_cost_per_rad") != expected_cost for row in rows):
        raise SystemExit(f"{name}: a row has the wrong rotation-cost input")
    if oracle_field and not all(row.get(oracle_field) for row in rows):
        raise SystemExit(f"{name}: at least one independent oracle check failed")
    return rows, {
        "name": name,
        "path": str(path),
        "environments": len(cases),
        "actual_run_count": len(rows),
        "completed": sum(bool(row.get("completed")) for row in rows),
        "unsafe_approvals": sum(row.get("unsafe_approvals", 0) for row in rows),
        "execution_collisions": sum(row.get("execution_collisions", 0) for row in rows),
        "outcomes": dict(sorted(collections.Counter(row.get("outcome") for row in rows).items())),
        "families": sorted({case.family for case in cases}),
        "source_sha256": manifest["source_sha256"],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--versioned-primary", action="store_true",
                        help="audit only fresh development_v2 and validation_v2 campaigns")
    parser.add_argument("--development", type=Path,
                        default=Path("results/requalification_v2/development_v2.jsonl"))
    parser.add_argument("--validation", type=Path,
                        default=Path("results/requalification_v2/validation_v2.jsonl"))
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()
    source = source_hash()
    if args.versioned_primary:
        groups = [
            ("development_v2",args.development,generate_dataset("development_v2"),.5,None),
            ("validation_v2",args.validation,generate_dataset("validation_v2"),.5,None),
        ]
    else:
        groups = [
            ("development", Path("results/observation_tick_corrected/development_c0_complete.jsonl"),
             generate_dataset("development"), 0.5, None),
            ("validation", Path("results/observation_tick_corrected/validation_all_seven.jsonl"),
             generate_dataset("validation"), 0.5, None),
            ("rotation_025", Path("results/rotation_sensitivity_c0/validation_rotation025_all7.jsonl"),
             generate_dataset("validation"), 0.25, None),
            ("rotation_1", Path("results/rotation_sensitivity_c0/validation_rotation1_all7.jsonl"),
             generate_dataset("validation"), 1.0, None),
            ("static", Path("results/supplemental_v2_current/static_12_all_seven.jsonl"),
             static_cases(), 0.5, None),
            ("independent_floorplans", Path("results/supplemental_v2_current/floorplans_all_seven.jsonl"),
             tuple(floorplan_case(i) for i in range(40)), 0.5, None),
            ("tiny_directed_graphs", Path("results/supplemental_v2_current/tiny_directed_graphs_all_seven.jsonl"),
             tuple(graph_case(i)[0] for i in range(120)), 0.5, "directed_graph_oracle_ok"),
        ]
    summaries = []
    for name, path, cases, coefficient, oracle_field in groups:
        _, summary = verify_arm_file(name, path, cases,
                                     expected_cost=coefficient,
                                     oracle_field=oracle_field)
        summaries.append(summary)
    report = {
        "source_sha256": source,
        "timers_used": False,
        "cpu_cycles": "N/A (no valid Jetson PMU counters available)",
        "locked_rows_included": False,
        "studies": summaries,
    }
    output=args.output or Path("results/requalification_v2_primary_audit.json" if
                               args.versioned_primary else
                               "results/current_experiment_audit.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, sort_keys=True, indent=2) + "\n",
                           encoding="utf-8")
    print(json.dumps({"output": str(output), "actual_run_count":
                      sum(row["actual_run_count"] for row in summaries),
                      "source_sha256": source}, sort_keys=True))


if __name__ == "__main__":
    main()
