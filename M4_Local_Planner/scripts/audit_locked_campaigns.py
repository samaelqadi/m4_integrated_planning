"""Verify frozen locked campaign manifests, paired keys, and family isolation."""
from __future__ import annotations

import argparse
import collections
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.scenarios import generate_dataset
from run_campaign import source_hash


ROOT = Path(__file__).resolve().parents[1]
ROTATIONS = (False, True)


def read_rows(path: Path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def check_split(split: str, path: Path, freeze: dict):
    if split not in freeze.get("locked_splits",()):
        raise SystemExit(f"{split}: split is not listed by the versioned freeze")
    manifest_path = path.with_suffix(path.suffix + ".manifest.json")
    freeze_audit_path = path.with_suffix(path.suffix + ".freeze.json")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    freeze_audit = json.loads(freeze_audit_path.read_text(encoding="utf-8"))
    rows = read_rows(path)
    cases = generate_dataset(split)
    expected = {(case.case_id, method, rotation)
                for case in cases for method in LocalPlanner.METHODS
                for rotation in ROTATIONS}
    observed = {(row["scenario"], row["method"], bool(row["rotation_enabled"]))
                for row in rows}
    if len(observed) != len(rows) or observed != expected:
        raise SystemExit(f"{split}: duplicate or missing paired arms: {len(observed)}/{len(expected)}")
    if manifest.get("split") != split or manifest.get("actual_run_count") != len(expected):
        raise SystemExit(f"{split}: wrong manifest split or actual run count")
    if manifest.get("candidate_methods") != list(LocalPlanner.METHODS):
        raise SystemExit(f"{split}: candidate list differs from frozen comparison")
    if freeze.get("candidate_methods") != list(LocalPlanner.METHODS):
        raise SystemExit(f"{split}: freeze record candidate list differs from current source")
    if set(manifest.get("rotation_conditions", ())) != {"enabled", "disabled"}:
        raise SystemExit(f"{split}: both rotation configurations are not recorded")
    if manifest.get("rotation_cost_per_rad") != freeze["frozen_parameters"]["rotation_cost_per_rad"]:
        raise SystemExit(f"{split}: rotation quote input differs from freeze")
    if manifest.get("source_sha256") != freeze["source_sha256"]:
        raise SystemExit(f"{split}: result source hash differs from freeze")
    if freeze_audit.get("freeze_record") != freeze:
        raise SystemExit(f"{split}: runner freeze audit differs from frozen record")
    if manifest.get("timers_used") is not False:
        raise SystemExit(f"{split}: timer use is not explicitly false")
    if any(row.get("split") != split or
           row.get("rotation_cost_per_rad") != freeze["frozen_parameters"]["rotation_cost_per_rad"]
           for row in rows):
        raise SystemExit(f"{split}: arm configuration differs from frozen run conditions")
    return rows, cases, {
        "split": split,
        "actual_run_count": len(rows),
        "environment_count": len(cases),
        "families": sorted({case.family for case in cases}),
        "completed": sum(bool(row.get("completed")) for row in rows),
        "unsafe_approvals": sum(row.get("unsafe_approvals", 0) for row in rows),
        "execution_collisions": sum(row.get("execution_collisions", 0) for row in rows),
        "outcomes": dict(sorted(collections.Counter(row.get("outcome") for row in rows).items())),
        "method_rotation": {
            f"{method}|rotation={'on' if rotation else 'off'}": {
                "runs": sum(row["method"] == method and
                            bool(row["rotation_enabled"]) == rotation for row in rows),
                "completed": sum(bool(row.get("completed")) and row["method"] == method and
                                 bool(row["rotation_enabled"]) == rotation for row in rows),
                "unsafe_approvals": sum(row.get("unsafe_approvals", 0) for row in rows
                                         if row["method"] == method and
                                         bool(row["rotation_enabled"]) == rotation),
                "execution_collisions": sum(row.get("execution_collisions", 0) for row in rows
                                             if row["method"] == method and
                                             bool(row["rotation_enabled"]) == rotation),
            }
            for method in LocalPlanner.METHODS for rotation in ROTATIONS
        },
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--standard", type=Path,
                        default=Path("results/locked_v2/standard_v2_locked.jsonl"))
    parser.add_argument("--ood", type=Path,
                        default=Path("results/locked_v2/ood_v2_locked.jsonl"))
    parser.add_argument("--freeze-manifest", type=Path,
                        default=ROOT/"freeze_manifest_v2.json",
                        help="versioned freeze record; the historical freeze file is preserved")
    parser.add_argument("--output", type=Path,
                        default=Path("results/locked_v2_evaluation_audit.json"))
    args = parser.parse_args()
    freeze_path=args.freeze_manifest
    if not freeze_path.is_absolute():
        freeze_path=ROOT/freeze_path
    freeze = json.loads(freeze_path.read_text(encoding="utf-8"))
    if not freeze.get("locked_evaluation_authorized") or freeze.get("source_sha256") != source_hash():
        raise SystemExit("locked evaluation is not authorized for the current source")
    if freeze.get("candidate_methods")!=list(LocalPlanner.METHODS):
        raise SystemExit("locked freeze candidate list differs from current source")
    if set(freeze.get("locked_splits",()))!={"standard_v2_locked","ood_v2_locked"}:
        raise SystemExit("versioned freeze must name both fresh locked split keys")
    frozen_parameters=freeze.get("frozen_parameters",{})
    if (frozen_parameters.get("rotation_conditions")!=["enabled","disabled"] or
            frozen_parameters.get("rotation_cost_per_rad")!=.5 or
            frozen_parameters.get("local_retries_per_ticket")!=5):
        raise SystemExit("versioned freeze parameters differ from the locked campaign protocol")

    standard_rows, standard_cases, standard = check_split("standard_v2_locked", args.standard, freeze)
    ood_rows, ood_cases, ood = check_split("ood_v2_locked", args.ood, freeze)
    dev_families = {case.family for case in generate_dataset("development_v2")}
    validation_families = {case.family for case in generate_dataset("validation_v2")}
    standard_families = {case.family for case in standard_cases}
    ood_families = {case.family for case in ood_cases}
    family_sets = [dev_families, validation_families, standard_families, ood_families]
    for left in range(len(family_sets)):
        for right in range(left + 1, len(family_sets)):
            if family_sets[left] & family_sets[right]:
                raise SystemExit("environment families overlap between study splits")
    report = {
        "freeze_id": freeze["freeze_id"],
        "freeze_manifest": str(freeze_path),
        "selection_status": freeze.get("selection_status"),
        "source_sha256": source_hash(),
        "timers_used": False,
        "cpu_cycles": "N/A (no valid Jetson PMU counters available)",
        "family_isolation": "PASS",
        "development_families": sorted(dev_families),
        "validation_families": sorted(validation_families),
        "standard_families": sorted(standard_families),
        "ood_families": sorted(ood_families),
        "standard": standard,
        "ood": ood,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, sort_keys=True, indent=2) + "\n",
                           encoding="utf-8")
    print(json.dumps({"output": str(args.output), "standard_rows": len(standard_rows),
                      "ood_rows": len(ood_rows), "source_sha256": source_hash(),
                      "family_isolation": "PASS"}, sort_keys=True))


if __name__ == "__main__":
    main()
