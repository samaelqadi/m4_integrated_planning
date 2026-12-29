"""Rerun arms affected by sensing and movement-provider contract repairs."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.campaign import run_mission
from local_planner.scenarios import generate_dataset, rng_for

ROOT = Path(__file__).resolve().parents[1]


def source_hash():
    digest = hashlib.sha256()
    for path in sorted((ROOT / "local_planner").glob("*.py")):
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    for path in (ROOT / "scripts" / "run_campaign.py",
                 ROOT / "scripts" / "run_targeted_retests.py",
                 ROOT / "seed_manifest.json"):
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    original = [json.loads(line) for line in args.source.read_text(encoding="utf-8").splitlines()
                if line.strip()]
    affected = set()
    for row in original:
        reason = row.get("unresolved_reason", "")
        family = row.get("family")
        affected_sensing_family = family in (
            "fly_corridor", "fly_crossing", "authorized_transition")
        yaw_mismatch = reason == (
            "Motion Control rejected trajectory: moving yaw rate exceeds provider bound")
        if affected_sensing_family or yaw_mismatch:
            affected.add((row["scenario"], row["method"], bool(row["rotation_enabled"]),
                          float(row["rotation_cost_per_rad"])))
    cases = {case.case_id: case for case in generate_dataset("development")}
    unknown = sorted({scenario for scenario, *_ in affected} - cases.keys())
    if unknown:
        raise SystemExit(f"affected scenarios are not in development source: {unknown}")
    arms_by_case = {}
    for scenario, method, rotation, cost in affected:
        arms_by_case.setdefault(scenario, []).append((method, rotation, cost))
    run_count = sum(map(len, arms_by_case.values()))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    manifest = {"source_sha256": source_hash(), "source_results": str(args.source),
                "affected_reasons": ["3D invalid-beam shadow and observation coverage corrected",
                    "authorized_transition family contract changed",
                    "provider moving-yaw rejections"],
                "candidate_methods": list(LocalPlanner.METHODS),
                "affected_scenario_count": len(arms_by_case), "actual_run_count": run_count,
                "supersedes_by_key": True, "timers_used": False,
                "cpu_cycles": "N/A (no valid Jetson PMU counters available)"}
    args.output.with_suffix(args.output.suffix + ".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    with args.output.open("w", encoding="utf-8") as stream:
        complete = 0
        for scenario in sorted(arms_by_case, key=lambda name: int(name.rsplit("-", 1)[-1])):
            case = cases[scenario]
            arms = arms_by_case[scenario]
            rng_for("development", case.index, case.family,
                    "campaign_run_order").shuffle(arms)
            for method, rotation, cost in arms:
                row = run_mission(case, method, rotation, rotation_cost_per_rad=cost)
                row["targeted_retest"] = True
                row["supersedes_key"] = {"scenario": scenario, "method": method,
                    "rotation_enabled": rotation, "rotation_cost_per_rad": cost}
                stream.write(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n")
                stream.flush()
                complete += 1
                if complete % 25 == 0 or complete == run_count:
                    print(json.dumps({"completed_arms": complete,
                        "actual_run_count": run_count, "scenario": scenario}), flush=True)
    print(json.dumps({"result_file": str(args.output), **manifest}, sort_keys=True))


if __name__ == "__main__":
    main()
