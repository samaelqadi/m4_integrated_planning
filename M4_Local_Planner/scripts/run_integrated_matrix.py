"""Run the Local Planner candidate arms through the actual upstream Stack."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import random

from local_planner.algorithms import LocalPlanner
from scripts.integrated_mission_smoke import run_full_mission

ROOT = Path(__file__).resolve().parents[1]
METHODS = LocalPlanner.METHODS
ENVIRONMENTS = ("open_room_development", "corridor_at_development",
                "flight_assisted_development", "takeoff_regions_development",
                "landing_regions_development")
MASTER_SEED = 433455


def source_hash():
    digest = hashlib.sha256()
    for path in sorted((ROOT / "local_planner").glob("*.py")):
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    for path in (ROOT / "scripts" / "integrated_mission_smoke.py",
                 ROOT / "scripts" / "run_integrated_matrix.py"):
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def main():
    output = ROOT / "results" / "integrated_stack_matrix.jsonl"
    arms = [(environment, method, rotation)
            for environment in ENVIRONMENTS
            for method in METHODS
            for rotation in (False, True)]
    rng = random.Random(MASTER_SEED ^ 0x4D34504C)
    rng.shuffle(arms)
    manifest = {"master_seed": MASTER_SEED, "source_sha256": source_hash(),
                "environments": list(ENVIRONMENTS), "methods": list(METHODS),
                "rotation_conditions": ["disabled", "enabled"],
                "actual_run_count": len(arms), "run_order": "seeded shuffle",
                "flight_authorized_only_for": ["flight_assisted_development",
                    "takeoff_regions_development", "landing_regions_development"],
                "timers_used": False,
                "cpu_cycles": "N/A (no valid Jetson PMU counters available)"}
    output.parent.mkdir(parents=True, exist_ok=True)
    output.with_suffix(".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    with output.open("w", encoding="utf-8") as stream:
        for i, (environment, method, rotation) in enumerate(arms, 1):
            family = environment.removesuffix("_development")
            result = run_full_mission(family, method, rotation_enabled=rotation,
                environment_name=environment,
                flight_authorized=(family in ("flight_assisted", "takeoff_regions",
                                               "landing_regions")), max_decisions=96)
            stream.write(json.dumps(result, sort_keys=True, separators=(",", ":")) + "\n")
            stream.flush()
            print(json.dumps({"completed_runs": i, "actual_run_count": len(arms),
                              "environment": environment, "method": method,
                              "rotation_enabled": rotation,
                              "outcome": result.get("outcome")}), flush=True)
    print(json.dumps({"result_file": str(output), **manifest}, sort_keys=True))


if __name__ == "__main__":
    main()
