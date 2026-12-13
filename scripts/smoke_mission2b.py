"""Bounded Mission 2B development smoke using the existing benchmark adapter."""

import argparse
import json
from pathlib import Path

from m4_planning_core.mission1_environments import environments
from scripts.benchmark_mission1 import HEADING_PRM, run_trial


CASES = ("open_room", "solid_wall", "partial_room")


def run(output: Path) -> int:
    fixtures = {env.family: env for env in environments(splits=("development",)) if env.family in CASES}
    output.mkdir(parents=True)
    passed = True
    with (output / "smoke.jsonl").open("x") as stream:
        for family in CASES:
            for method in HEADING_PRM:
                options = {"walk_target_positions": 24, "walk_attempts": 40}
                if method.endswith("_backfill"):
                    options["walk_candidate_check_budget"] = 8
                result = run_trial(fixtures[family], method, options=options)
                stream.write(json.dumps(result, allow_nan=False) + "\n")
                stream.flush()
                passed &= result["passed"]
    return 0 if passed else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True, type=Path)
    raise SystemExit(run(parser.parse_args().output_dir))
