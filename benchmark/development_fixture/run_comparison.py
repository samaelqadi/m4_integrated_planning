"""Matched M4 comparison on existing unlocked fixtures. Run from the integrated root."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from pathlib import Path

from scripts import compare_controlled_packages as controlled
from scripts import qualify_autonomous_integrated as integrated
from local_planner.algorithms import LocalPlanner
from local_planner.campaign import run_mission
from local_planner.comparison_candidates import DWA, MPPI, TEB
from local_planner.scenarios import rng_for

ARMS = ("motion_primitive_search", DWA, MPPI, TEB)
ARM_PARAMETERS = dict(LocalPlanner.M4_PARAMETERS)
SETTINGS = Path("config/profiles/real_scale.yaml").resolve()
GRAPH_SOURCE = "2283cbe4d55b7eb6775fa9f685a5a9e1758950db"
GRAPH_TIP = "db1623e49523f0eaa5f412633ca35eef7a843c37"
INTEGRATED_REVISION = "1dac1b51abe74a4efc213dd24b11023800bf3d12"


def controlled_case(family, index, rotation, method, split, budget):
    case = controlled.make_case(family, index, split)
    result = run_mission(case, method, rotation, params=ARM_PARAMETERS, operation_trace=True,
                         local_retry_budget=budget)
    result["scenario_index"] = index
    return result


def integrated_case(case, method):
    from unittest.mock import patch

    smoke = integrated.smoke
    run = smoke.run_full_mission

    def with_method(family, placeholder, **kwargs):
        assert kwargs["graph_profile"] == "I"
        assert kwargs["graph_profile_file"] == SETTINGS
        assert kwargs["graph_profile_file"].exists()
        return run(family, method, **kwargs)

    with patch.object(smoke, "run_full_mission", with_method):
        result = integrated.run(case, profile_file=SETTINGS, profile="I")
    result.update({"method": method, "scenario": case, "completed": result["outcome"] == "COMPLETE"})
    return result


def execute(job):
    if job[0] == "integrated":
        return integrated_case(*job[1:])
    return controlled_case(*job[1:])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--split", choices=("package_development_v1", "package_validation_v1"),
                        default="package_validation_v1")
    parser.add_argument("--first", type=int, default=20)
    parser.add_argument("--replicates", type=int, default=3)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--decision-budget", type=int, default=12)
    parser.add_argument("--families", nargs="+", choices=controlled.FAMILIES, default=controlled.FAMILIES)
    parser.add_argument("--integrated", nargs="+", choices=("straight_off","gap_off","gap_on","gap_mixed_off"))
    args = parser.parse_args()
    if args.first < 0 or min(args.replicates,args.workers,args.decision_budget) < 1:
        parser.error("nonnegative first index and positive budgets required")
    if args.output.exists():
        parser.error("use a new file")

    jobs = []
    if args.integrated:
        for index, case in enumerate(args.integrated):
            arms = list(ARMS)
            rng_for("h2h_integrated_development", index, case, "arm_order").shuffle(arms)
            jobs.extend(("integrated", case, arm) for arm in arms)
    else:
        for family in args.families:
            for case_index in range(args.first, args.first + args.replicates):
                arms = [(method, rot) for method in ARMS for rot in (False, True)]
                rng_for(args.split, case_index, family, "h2h_arm_order").shuffle(arms)
                jobs.extend(("controlled", family, case_index, rot, method, args.split, args.decision_budget)
                            for method, rot in arms)
    root = Path(__file__).resolve().parent
    tracked = sorted((root / "local_planner").glob("*.py")) + [Path(__file__).resolve()]
    meta = {
        "planned_arms": len(jobs), "run_order": jobs, "methods": ARMS,
        "environment_mode": "Profile I incremental graph" if args.integrated else "fixed local tickets",
        "graph_profile": "I" if args.integrated else None, "graph_source": GRAPH_SOURCE,
        "checked_graph_tip": GRAPH_TIP, "integrated_source": INTEGRATED_REVISION,
        "rotation_quote": .5, "master_seed": 433455, "timers_used": False, "cpu_cycles": "N/A",
        "local_ticket_decision_budget": args.decision_budget if not args.integrated else None,
        "files": {p.name: sha256(p.read_bytes()).hexdigest() for p in tracked},
        "fixture_files": {Path(m.__file__).name: sha256(Path(m.__file__).read_bytes()).hexdigest()
                          for m in (controlled, integrated)},
        "locked_used": False,
    }
    args.output.with_suffix(".manifest.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    with args.output.open("x", encoding="utf-8") as data, ProcessPoolExecutor(max_workers=args.workers) as pool:
        for index, row in enumerate(pool.map(execute, jobs), 1):
            if not args.integrated:
                expected = row["completed"] == row["mission_completion_verified"]
                if not expected and row["completed"]:
                    raise AssertionError("completion is unverified")
            data.write(json.dumps(row, separators=(",", ":")) + "\n")
            data.flush()
            print(index, "/", len(jobs), row["scenario"], row["method"], row["outcome"], flush=True)


if __name__ == "__main__":
    main()
