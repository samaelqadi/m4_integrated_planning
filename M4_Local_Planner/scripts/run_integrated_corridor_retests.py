"""Replace only the invalid no-anchor corridor slice of the Stack matrix."""
from __future__ import annotations

import json
from pathlib import Path
import random

from local_planner.algorithms import LocalPlanner
from scripts.integrated_mission_smoke import run_full_mission
from scripts.run_integrated_matrix import MASTER_SEED, source_hash

ROOT = Path(__file__).resolve().parents[1]
METHODS = LocalPlanner.METHODS
ENVIRONMENT = "corridor_above_development"
OUTPUT = ROOT / "results" / "integrated_stack_corridor_above_retests.jsonl"


def main():
    arms = [(method, rotation) for method in METHODS for rotation in (False, True)]
    random.Random(MASTER_SEED ^ 0x434F5252).shuffle(arms)
    manifest = {"master_seed": MASTER_SEED, "environment": ENVIRONMENT,
                "methods": list(METHODS), "rotation_conditions": ["disabled", "enabled"],
                "actual_run_count": len(arms), "replaces": "corridor_at_development slice only",
                "source_sha256": source_hash(), "timers_used": False,
                "cpu_cycles": "N/A (no valid Jetson PMU counters available)"}
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.with_suffix(OUTPUT.suffix + ".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    with OUTPUT.open("w", encoding="utf-8") as stream:
        for index, (method, rotation) in enumerate(arms, 1):
            row = run_full_mission("corridor_above", method, rotation_enabled=rotation,
                environment_name=ENVIRONMENT, flight_authorized=False, max_decisions=96)
            row["matrix_segment"] = "corridor_above_targeted_retest"
            row["matrix_source_sha256"] = manifest["source_sha256"]
            stream.write(json.dumps(row, sort_keys=True, separators=(",", ":")) + "\n")
            stream.flush()
            print(json.dumps({"completed_runs": index, "actual_run_count": len(arms),
                "environment": ENVIRONMENT, "method": method,
                "rotation_enabled": rotation, "outcome": row.get("outcome")}), flush=True)
    print(json.dumps({"result_file": str(OUTPUT), **manifest}, sort_keys=True))


if __name__ == "__main__":
    main()
