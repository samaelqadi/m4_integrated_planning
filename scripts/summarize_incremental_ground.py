"""Verify replay coverage and compare frozen recommendations without weights."""

import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from statistics import median

import numpy as np

from scripts.optimize_ground_mission3b import write_json
from scripts.summarize_ground_mission3c import case_index, labeled, read_rows, write_csv


def records(path, prefix):
    return [json.loads(line) for source in sorted(path.glob(f"{prefix}_*.jsonl"))
            for line in source.read_text().splitlines()]


def quantiles(values, prefix):
    if not values:
        return {}
    return {prefix + "_median": median(values), prefix + "_p95": float(np.quantile(values, .95)),
            prefix + "_worst": max(values)}


def summarize(destination):
    plan = json.loads((destination / "manifest.json").read_text())
    raw = records(destination, "replay")
    full = records(destination, "full")
    keys = {r["key"]: r for r in full}
    planned = {(j["id"] + j["sequence"], i): (j, frame)
               for j in plan["jobs"] for i, frame in enumerate(plan["snapshots"][j["sequence"]])}
    assert len(raw) == plan["slots"] == len(planned)
    assert {(r["chain"], r["step"]) for r in raw} == planned.keys()
    assert len(full) == len(keys) == plan["full_builds"]
    assert sum(not r["reused_cold"] for r in raw) == plan["maintenance_operations"]
    pairs = []
    buckets = defaultdict(list)
    for r in raw:
        job, frame = planned[r["chain"], r["step"]]
        reference = keys[r["full_key"]]
        assert r["world"] == frame["world"] == reference["world"] and r["split"] == "development"
        assert r["options"] == job["options"][r["step"]] == reference["options"]
        assert r["digest"] == reference["graph_digest"] and r["matches_full"] and r["passed"] and not r["findings"]
        work = r["work"]
        if work["changed_cells"] == 0 and r["step"] > 0:
            assert not work["topology_reconciled"] and work["validated_motions"] == work["validated_positions"] == 0
        for q in r["queries"]:
            if not q["reachable"]:
                continue
            a, b = q["routes"]["distance"], q["routes"]["rotation"]
            assert a["path_length_m"] <= b["path_length_m"] + 1e-12 and b["rotation_rad"] <= a["rotation_rad"] + 1e-12
        for profile in r["strategy"]:
            strategy = profile["strategy"]
            row = {k: r[k] for k in ("method", "seed", "fixture", "sequence", "step", "revision", "update_s",
                                      "update_cpu_s", "update_retained_bytes", "audit_s", "query_evaluation_s",
                                      "physical_positions", "states", "edges", "reused_cold")}
            row.update(work, strategy=strategy, full_s=reference["full_s"], full_cpu_s=reference["full_cpu_s"],
                       full_retained_bytes=reference["full_retained_bytes"],
                       cpu_saved_s=reference["full_cpu_s"] - r["update_cpu_s"],
                       wall_saved_s=reference["full_s"] - r["update_s"])
            pairs.append(row)
            buckets[r["method"], strategy].append((r, row))

    static_dir = Path("artifacts/mission_3c_1")
    static_panel = json.loads((static_dir / "manifest.json").read_text())["panel"]
    static = {label[:2]: case_index(group, static_panel) for label, group in labeled(
        read_rows(static_dir, "trial")).items() if label[2] == "recommended"}
    with (static_dir / "pareto.csv").open(newline="") as f:
        static_metrics = {(r["algorithm"], r["strategy"]): r for r in csv.DictReader(f)}
    outcome, replay_cases, vectors, summaries = {}, {}, {}, []
    failures = []
    for k, block in sorted(buckets.items()):
        cases = {}
        for r, row in block:
            for seed in ((43, 59) if r["method"] in ("h4", "h8") else (r["seed"],)):
                for q in r["queries"]:
                    ident = (r["sequence"], r["step"], seed, q["name"])
                    if q["expected"] == "feasible":
                        cases[ident] = q
                        if not q["reachable"]:
                            failures.append({"method": k[0], "strategy": k[1], "case": repr(ident),
                                             "links_start": q["start_links"], "links_goal": q["goal_links"],
                                             "status": q["status"]})
        replay_cases[k] = cases
        s_cases = static[k][0]
        stat = {i for i, q in s_cases.items() if q.get("reachable")}
        replay = {i for i, q in cases.items() if q.get("reachable")}
        outcome[k] = stat, replay
        active = [row for r, row in block if r["step"] > 0 and row["changed_cells"]]
        noops = [row for r, row in block if r["step"] > 0 and not row["changed_cells"]]
        summary = {"method": k[0], "strategy": k[1], "static_reached": len(stat), "static_feasible": len(s_cases),
                   "replay_reached": len(replay), "replay_feasible": len(cases), "changed_updates": len(active),
                   "noops": len(noops), "fallbacks_after_initial": sum(bool(row["fallback"]) for row in active),
                   "status_counts": json.dumps(Counter(q["status"] for r, _ in block for q in r["queries"]))}
        for field in ("update_s", "update_cpu_s", "full_s", "full_cpu_s", "update_retained_bytes",
                      "full_retained_bytes", "validated_positions", "validated_motions", "reused_checks",
                      "nodes_added", "nodes_removed", "nodes_updated", "edges_added", "edges_removed", "edges_updated",
                      "audit_s", "query_evaluation_s", "cpu_saved_s", "wall_saved_s"):
            summary.update(quantiles([r[field] for r in active], field))
        summary.update(quantiles([r["update_s"] for r in noops], "noop_s"))
        summaries.append(summary)
    common = set.intersection(*(replay for _, replay in outcome.values()))
    for row in summaries:
        k = row["method"], row["strategy"]
        stat = static_metrics[k]
        queries = replay_cases[k]
        for objective, metric in (("distance", "path_length_m"), ("rotation", "rotation_rad"),
                                  ("distance", "actions"), ("rotation", "actions")):
            row[f"common_{objective}_{metric}"] = median(queries[i]["routes"][objective][metric] for i in common)
        row.update(static_common_distance_m=float(stat["common_distance_median"]),
                   static_common_rotation_rad=float(stat["common_rotation_median"]),
                   static_generation_cpu_s=float(stat["paired_cpu_median"]),
                   static_retained_bytes=float(stat["paired_retained_median"]))
        vectors[k] = tuple(row[m] for m in (
            "common_distance_path_length_m", "common_rotation_rotation_rad", "static_common_distance_m",
            "static_common_rotation_rad", "static_generation_cpu_s", "static_retained_bytes",
            "update_cpu_s_p95", "update_retained_bytes_median"))
    for row in summaries:
        k = row["method"], row["strategy"]
        stat, replay = outcome[k]
        dominators = [other for other, v in vectors.items() if other != k
                      and outcome[other][0] >= stat and outcome[other][1] >= replay
                      and all(a <= b for a, b in zip(v, vectors[k], strict=True))
                      and (v != vectors[k] or outcome[other] != outcome[k])]
        row["front"] = not dominators
        row["dominated_by"] = ", ".join("/".join(r) for r in dominators)
    front = [r for r in summaries if r["front"]]
    # Prioritize reliable coverage, then the update tail among equally reliable profiles.
    chosen = min(front, key=lambda r: (-r["static_reached"], -r["replay_reached"],
                                       r["update_cpu_s_p95"], r["static_retained_bytes"]))
    write_csv(destination / "paired_updates.csv", pairs)
    write_csv(destination / "combined_pareto.csv", summaries)
    write_csv(destination / "failures.csv", failures)
    write_json(destination / "selection.json", {"recommended": chosen, "front": front, "common_replay_cases": len(common),
                                                "full_builds": len(full), "timed_maintenance": plan["maintenance_operations"],
                                                "replay_records": len(raw), "paired_slots": len(pairs),
                                                "feasible_misses": len(failures)})
    print(f'{len(raw)} replay records, {len(pairs)} profile slots, {len(full)} full builds, '
          f'{len(common)} common successful cases, selected {chosen["method"]}/{chosen["strategy"]}')


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("artifacts/mission_3c_2"))
    summarize(parser.parse_args().output)
