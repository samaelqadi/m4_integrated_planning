"""Summarize paired count-based Local Planner campaign records without timers."""
from __future__ import annotations

import argparse
import json
import math
import random
from collections import defaultdict
from pathlib import Path


def percentile(values, q):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[max(0, math.ceil(q * len(ordered)) - 1)]


def stats(values):
    values = [float(value) for value in values if value is not None]
    if not values:
        return {"n": 0, "median": None, "p95": None, "p99": None, "max": None,
                "mean": None}
    return {"n": len(values), "median": percentile(values, .5),
            "p95": percentile(values, .95), "p99": percentile(values, .99),
            "max": max(values), "mean": math.fsum(values) / len(values)}


def bootstrap_mean_ci(differences, seed, repetitions=10000):
    if not differences:
        return {"n": 0, "mean": None, "ci95": [None, None]}
    rng = random.Random(seed)
    n = len(differences)
    means = []
    for _ in range(repetitions):
        means.append(math.fsum(differences[rng.randrange(n)] for _ in range(n)) / n)
    return {"n": n, "mean": math.fsum(differences) / n,
            "ci95": [percentile(means, .025), percentile(means, .975)]}


def arm_key(row):
    return row["method"], bool(row["rotation_enabled"]), float(row["rotation_cost_per_rad"])


def operation_distribution(rows, decision_level=False):
    values = defaultdict(list)
    if decision_level:
        names = {name for row in rows
                 for name in row.get("per_decision_operation_counts", {})}
        for row in rows:
            counts = row.get("per_decision_operation_counts", {})
            for name in names:
                samples = counts.get(name, [])
                values[name].extend(samples)
                values[name].extend([0] * max(0, row.get("decisions", 0) - len(samples)))
    else:
        categories = ("local_operations", "provider_operations", "v5_operations",
                      "oracle_operations")
        for category in categories:
            names = {name for row in rows for name in row.get(category, {})}
            for name in names:
                values[f"{category}.{name}"].extend(
                    row.get(category, {}).get(name, 0) for row in rows)
    return {name: stats(samples) for name, samples in sorted(values.items())}


def mission_metrics(rows):
    names = ("coverage_fraction", "mission_v5_cost", "movement_distance_m", "turns",
             "flight_segments", "directed_transitions", "repeat_endpoints",
             "repeated_path_segments", "decisions", "global_replans", "recovery_events",
             "fault_events", "recovered_faults", "unsafe_approvals", "execution_collisions",
             "false_blocks", "peak_traced_bytes")
    result = {name: stats([row.get(name) for row in rows]) for name in names}
    complete = [row for row in rows if row.get("completed")]
    result["completed_missions"] = len(complete)
    result["completion_rate"] = len(complete) / max(1, len(rows))
    result["completed_mission_v5_cost"] = stats([row["mission_v5_cost"] for row in complete])
    result["per_decision_peak_bytes"] = stats(
        value for row in rows for value in row.get("per_decision_peak_bytes", ()))
    faults = sum(row.get("fault_events", 0) for row in rows)
    recovered = sum(row.get("recovered_faults", 0) for row in rows)
    result["fault_recovery_rate"] = recovered / faults if faults else None
    result["oracle_clean"] = not any(row.get("unsafe_approvals", 0) or
                                      row.get("execution_collisions", 0) for row in rows)
    result["one_sided_95_upper_mission_failure_bound"] = (
        1 - .05 ** (1 / len(rows)) if result["oracle_clean"] and rows else None)
    result["mission_operations"] = operation_distribution(rows)
    result["per_decision_operations"] = operation_distribution(rows, decision_level=True)
    operation_names = {name for row in rows for name in row.get("local_operations", {})}
    result["local_operation_mission_stats"] = {
        name: stats([row.get("local_operations", {}).get(name, 0) for row in rows])
        for name in sorted(operation_names)}
    return result


def pairwise_ci(left_rows, right_rows, left_name, right_name, metric, *, completed_only=False,
                seed=433455, rotation_enabled=None, rotation_cost=None):
    left = {row["scenario"]: row for row in left_rows}
    right = {row["scenario"]: row for row in right_rows}
    keys = sorted(left.keys() & right.keys())
    diffs = []
    for key in keys:
        a, b = left[key], right[key]
        if completed_only and not (a.get("completed") and b.get("completed")):
            continue
        if metric == "completed":
            x, y = float(a.get("completed", False)), float(b.get("completed", False))
        else:
            x, y = a.get(metric), b.get(metric)
        if x is not None and y is not None:
            diffs.append(float(x) - float(y))
    return {"left": left_name, "right": right_name, "metric": metric,
            "completed_only": completed_only,
            "rotation_enabled": rotation_enabled, "rotation_cost_per_rad": rotation_cost,
            **bootstrap_mean_ci(diffs, seed + sum(map(ord, left_name + right_name + metric)))}


def pareto_front(arm_rows):
    """Nondominated arms across mission, coverage, cost and separate work counters."""
    summaries = {name: mission_metrics(rows) for name, rows in arm_rows.items()}
    rejected = sorted(name for name, summary in summaries.items()
                      if not summary["oracle_clean"])
    eligible = {name: summary for name, summary in summaries.items()
                if summary["oracle_clean"]}
    dimensions = {
        "completion_rate": ("max", lambda s: s["completion_rate"]),
        "coverage_mean": ("max", lambda s: s["coverage_fraction"]["mean"]),
        "movement_distance_median": ("min", lambda s: s["movement_distance_m"]["median"]),
        "repeated_path_segments_median": ("min", lambda s: s["repeated_path_segments"]["median"]),
        "geometry_segments_median": ("min", lambda s: s["local_operation_mission_stats"].get(
            "geometry_segments", {}).get("median")),
        "candidate_trajectories_median": ("min", lambda s: s["local_operation_mission_stats"].get(
            "candidate_trajectories", {}).get("median")),
        "v5_quote_requests_median": ("min", lambda s: s["local_operation_mission_stats"].get(
            "v5_quote_requests", {}).get("median")),
        "peak_traced_bytes_median": ("min", lambda s: s["peak_traced_bytes"]["median"]),
        "fault_recovery_rate": ("max", lambda s: s["fault_recovery_rate"]),
        "completed_mission_v5_cost_median": ("min", lambda s: s[
            "completed_mission_v5_cost"]["median"]),
    }
    values = {name: {} for name in eligible}
    omitted = []
    for dimension, (_, getter) in dimensions.items():
        current = {name: getter(summary) for name, summary in eligible.items()}
        if not current or any(value is None or not math.isfinite(float(value))
                              for value in current.values()):
            omitted.append(dimension)
            continue
        for name, value in current.items():
            values[name][dimension] = float(value)
    active = [name for name in dimensions if name not in omitted]
    front = []
    for name, point in values.items():
        dominated = False
        for other_name, other in values.items():
            if other_name == name:
                continue
            no_worse = all((other[key] >= point[key] if dimensions[key][0] == "max"
                            else other[key] <= point[key]) for key in active)
            strictly_better = any((other[key] > point[key] if dimensions[key][0] == "max"
                                   else other[key] < point[key]) for key in active)
            if no_worse and strictly_better:
                dominated = True
                break
        if not dominated:
            front.append(name)
    return {"nondominated": sorted(front), "axes": active,
            "omitted_not_available": omitted, "safety_rejected": rejected}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("--json", type=Path, required=True)
    parser.add_argument("--markdown", type=Path, required=True)
    args = parser.parse_args()
    rows = [json.loads(line) for line in args.input.read_text(encoding="utf-8").splitlines()
            if line.strip()]
    groups = defaultdict(list)
    for row in rows:
        groups[arm_key(row)].append(row)
    arm_rows = {f"{method}|rotation={'on' if rotation else 'off'}|cost={cost:g}": values
                for (method, rotation, cost), values in sorted(groups.items())}
    arms = {name: mission_metrics(values) for name, values in arm_rows.items()}
    by_method = defaultdict(dict)
    for (method, rotation, cost), values in groups.items():
        by_method[(rotation, cost)][method] = values
    pairwise = []
    for (rotation, cost), candidates in sorted(by_method.items()):
        ordered = sorted(candidates)
        for i, left_name in enumerate(ordered):
            for right_name in ordered[i + 1:]:
                left, right = candidates[left_name], candidates[right_name]
                pairwise.extend((
                    pairwise_ci(left, right, left_name, right_name, "completed",
                                rotation_enabled=rotation, rotation_cost=cost),
                    pairwise_ci(left, right, left_name, right_name, "coverage_fraction",
                                rotation_enabled=rotation, rotation_cost=cost),
                    pairwise_ci(left, right, left_name, right_name, "mission_v5_cost",
                                rotation_enabled=rotation, rotation_cost=cost),
                    pairwise_ci(left, right, left_name, right_name, "mission_v5_cost",
                                completed_only=True, rotation_enabled=rotation,
                                rotation_cost=cost),
                ))
    fronts = {}
    for (rotation, cost), candidates in sorted(by_method.items()):
        key = f"rotation={'on' if rotation else 'off'}|cost={cost:g}"
        labels = {f"{method}|rotation={'on' if rotation else 'off'}|cost={cost:g}": values
                  for method, values in candidates.items()}
        fronts[key] = pareto_front(labels)
    result = {"source_file": str(args.input), "actual_run_count": len(rows),
              "arm_count": len(arms), "arms": arms, "paired_bootstrap_differences": pairwise,
              "pareto_fronts_by_rotation_and_cost": fronts}
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(result, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    lines = ["# Local Planner campaign analysis", "",
             f"Raw runs: **{len(rows)}** across **{len(arms)}** candidate and rotation arms.",
             "Bootstrap intervals are paired by scenario; the reported direction is left minus right.",
             "Percentiles use nearest rank. Timers were not used.", "",
             "| Arm | Complete | Coverage mean | V5 cost median (completed) | Oracle clean | Decisions median | Peak traced bytes median |",
             "|---|---:|---:|---:|:---:|---:|---:|"]
    for name, summary in sorted(arms.items()):
        def fmt(value): return "N/A" if value is None else f"{value:.4g}"
        lines.append("| {} | {}/{} | {} | {} | {} | {} | {} |".format(
            name, summary["completed_missions"], summary["decisions"]["n"],
            fmt(summary["coverage_fraction"]["mean"]),
            fmt(summary["completed_mission_v5_cost"]["median"]),
            "yes" if summary["oracle_clean"] else "no",
            fmt(summary["decisions"]["median"]),
            fmt(summary["peak_traced_bytes"]["median"])))
    lines += ["", "## Paired confidence intervals", "",
              "Differences are left candidate minus right candidate. Completed-only cost uses scenarios completed by both methods.", "",
              "| Rotation | Coefficient | Left | Right | Measure | n | Mean difference | 95% paired bootstrap interval |",
              "|---|---:|---|---|---|---:|---:|---:|"]
    for item in pairwise:
        metric = item["metric"] + (" (both complete)" if item["completed_only"] else "")
        lo, hi = item["ci95"]
        lines.append(f"| {'on' if item['rotation_enabled'] else 'off'} | {item['rotation_cost_per_rad']:g} | {item['left']} | {item['right']} | {metric} | {item['n']} | {fmt(item['mean'])} | [{fmt(lo)}, {fmt(hi)}] |")
    lines += ["", "## Pareto fronts", "",
              "Fronts retain safety-clean arms. Axes with N/A data are omitted for the whole block; N/A recovery is never treated as 100% and cost is not used when a candidate has no completed mission. Operation types remain separate. No combined score is calculated.", ""]
    for key, front in result["pareto_fronts_by_rotation_and_cost"].items():
        labels = ", ".join(front["nondominated"]) if front["nondominated"] else "none"
        axes = ", ".join(front["axes"]) if front["axes"] else "none"
        omitted = ", ".join(front["omitted_not_available"]) if front["omitted_not_available"] else "none"
        rejected = ", ".join(front["safety_rejected"]) if front["safety_rejected"] else "none"
        lines.append(f"- {key}: {labels}; axes: {axes}; omitted N/A: {omitted}; safety rejected: {rejected}")
    args.markdown.parent.mkdir(parents=True, exist_ok=True)
    args.markdown.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"actual_run_count": len(rows), "arm_count": len(arms),
                      "json": str(args.json), "markdown": str(args.markdown)}, sort_keys=True))


if __name__ == "__main__":
    main()
