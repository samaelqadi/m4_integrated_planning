"""Small heading-only smoke and endpoint alignment controls."""

import argparse
from dataclasses import replace
import json
from pathlib import Path

from m4_planning_core.mission1_environments import environments
from scripts.benchmark_mission1 import run_trial


def run(output, *, original_only=False):
    cases = {e.family: e for e in environments() if e.split == "development"
             and e.family in ("open_room", "maze_bottleneck_dead_end", "partial_room")}
    output.mkdir(parents=True)
    results = []
    with (output / "smoke.jsonl").open("x") as stream:
        for family, method in (("open_room", "h4"), ("maze_bottleneck_dead_end", "h8"), ("partial_room", "h8")):
            env = cases[family]
            variants = [("original", env)]
            if not original_only:
                query = env.queries[0]
                if family == "open_room":
                    heights = (.5625, .5625)
                elif family == "partial_room":
                    heights = (1.5625, 1.5625)
                else:
                    heights = (.5625, .5625, 2.5625, 2.5625, 2.5625)
                points = tuple((x, y_new, z) for (x, _, z), y_new in zip(query.waypoints, heights, strict=True))
                variants.append(("row_aligned_control", replace(env, queries=(replace(query, waypoints=points),))))
            for variant, candidate in variants:
                result = run_trial(candidate, method)
                result["variant"] = variant
                result["query_waypoints"] = [q.waypoints for q in candidate.queries]
                stream.write(json.dumps(result, allow_nan=False) + "\n")
                stream.flush()
                results.append(result)
    return int(not all(r["passed"] for r in results))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--original-only", action="store_true")
    args = parser.parse_args()
    raise SystemExit(run(args.output_dir, original_only=args.original_only))
