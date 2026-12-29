"""Reproduce one exact randomized mission arm with a detailed evidence trace."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.campaign import run_mission
from local_planner.scenarios import generate_dataset


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--split", choices=("development", "validation",
                                             "standard_locked", "ood_locked"),
                        required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--method", choices=LocalPlanner.METHODS, required=True)
    parser.add_argument("--rotation", choices=("enabled", "disabled"), required=True)
    parser.add_argument("--rotation-cost", type=float, default=.5)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    case = next((item for item in generate_dataset(args.split)
                 if item.case_id == args.scenario), None)
    if case is None:
        raise SystemExit(f"scenario {args.scenario!r} is not in {args.split}")
    result = run_mission(case, args.method, args.rotation == "enabled",
                         rotation_cost_per_rad=args.rotation_cost,
                         operation_trace=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, sort_keys=True, indent=2) + "\n",
                           encoding="utf-8")
    print(json.dumps({key: result[key] for key in (
        "scenario", "family", "method", "rotation_enabled", "completed",
        "unresolved_reason", "coverage_fraction", "decisions",
        "unsafe_approvals", "execution_collisions")}, sort_keys=True))


if __name__ == "__main__":
    main()
