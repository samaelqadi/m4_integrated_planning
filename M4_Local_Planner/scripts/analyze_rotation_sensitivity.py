"""Paired analysis of the runtime rotation-cost sweep on one split."""
from __future__ import annotations

import argparse
import json
import math
import random
from collections import defaultdict
from pathlib import Path

from summarize_stratified_campaign import pareto_summary


def percentile(values, q):
    if not values:
        return None
    return sorted(values)[max(0, math.ceil(q * len(values)) - 1)]


def stats(values):
    values = [float(value) for value in values if value is not None]
    return {"n": len(values), "mean": math.fsum(values) / len(values) if values else None,
            "median": percentile(values, .5), "p95": percentile(values, .95),
            "p99": percentile(values, .99), "maximum": max(values) if values else None}


def load(path):
    return [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines()
            if line.strip()]


def paired(left, right, metric, seed, *, both_complete=False, reps=10000):
    a = {row["scenario"]: row for row in left}
    b = {row["scenario"]: row for row in right}
    keys = sorted(a.keys() & b.keys())
    differences = []
    for key in keys:
        if both_complete and not (a[key].get("completed") and b[key].get("completed")):
            continue
        x = float(a[key].get("completed", False)) if metric == "completion" else a[key].get(metric)
        y = float(b[key].get("completed", False)) if metric == "completion" else b[key].get(metric)
        if x is not None and y is not None:
            differences.append(float(x) - float(y))
    rng = random.Random(seed)
    n = len(differences)
    samples = [math.fsum(differences[rng.randrange(n)] for _ in range(n)) / n
                for _ in range(reps)] if n else []
    return {"left_minus_right": f"{metric}: left minus right",
            "both_complete": both_complete, "n_pairs": n,
            "mean_difference": math.fsum(differences) / n if n else None,
            "ci95": [percentile(samples, .025), percentile(samples, .975)] if samples else [None, None]}


def method_groups(rows):
    result = defaultdict(list)
    for row in rows:
        if row.get("rotation_enabled"):
            result[(row["method"], float(row["rotation_cost_per_rad"]))].append(row)
    return result


def summarize_arm(rows):
    return {"n": len(rows), "completed": sum(bool(row.get("completed")) for row in rows),
            "completion_rate": sum(bool(row.get("completed")) for row in rows) / max(1, len(rows)),
            "unsafe_approvals": sum(row.get("unsafe_approvals", 0) for row in rows),
            "execution_collisions": sum(row.get("execution_collisions", 0) for row in rows),
            "coverage_fraction": stats(row.get("coverage_fraction") for row in rows),
            "mission_v5_cost": stats(row.get("mission_v5_cost") for row in rows),
            "completed_mission_v5_cost": stats(row.get("mission_v5_cost") for row in rows
                                                if row.get("completed")),
            "movement_distance_m": stats(row.get("movement_distance_m") for row in rows),
            "turns": stats(row.get("turns") for row in rows),
            "flight_segments": stats(row.get("flight_segments") for row in rows),
            "directed_transitions": stats(row.get("directed_transitions") for row in rows),
            "decisions": stats(row.get("decisions") for row in rows),
            "repeated_path_segments": stats(row.get("repeated_path_segments") for row in rows),
            "peak_traced_bytes": stats(row.get("peak_traced_bytes") for row in rows)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("baseline", type=Path)
    parser.add_argument("sensitivity", nargs="+", type=Path)
    parser.add_argument("--json", type=Path, required=True)
    parser.add_argument("--markdown", type=Path, required=True)
    args = parser.parse_args()
    rows = load(args.baseline)
    for path in args.sensitivity:
        rows.extend(load(path))
    groups = method_groups(rows)
    coefficients = sorted({coefficient for _, coefficient in groups})
    baseline = .5
    if baseline not in coefficients:
        raise SystemExit("baseline file must contain the documented .5 rotation coefficient")
    methods = sorted({method for method, _ in groups})
    arms = {f"{method}|rotation=on|cost={coefficient:g}": summarize_arm(group)
            for (method, coefficient), group in sorted(groups.items())}
    comparisons = []
    for method in methods:
        for coefficient in coefficients:
            if coefficient == baseline or (method, coefficient) not in groups:
                continue
            for metric in ("completion", "coverage_fraction", "mission_v5_cost",
                           "movement_distance_m", "turns", "flight_segments",
                           "directed_transitions", "decisions", "repeated_path_segments"):
                comparisons.append({"method": method, "left_coefficient": coefficient,
                    "right_coefficient": baseline, "metric": metric,
                    **paired(groups[(method, coefficient)], groups[(method, baseline)], metric,
                             433455 + round(coefficient * 100) + sum(map(ord, method + metric)))})
            comparisons.append({"method": method, "left_coefficient": coefficient,
                "right_coefficient": baseline, "metric": "mission_v5_cost",
                **paired(groups[(method, coefficient)], groups[(method, baseline)],
                         "mission_v5_cost", 433455 + round(coefficient * 100), both_complete=True)})
    coefficient_groups = defaultdict(dict)
    for (method, coefficient), values in groups.items():
        coefficient_groups[coefficient][method] = values
    pareto_by_coefficient = {str(coefficient): pareto_summary(candidates)
                             for coefficient, candidates in sorted(coefficient_groups.items())}
    splits=sorted({row.get("split",row.get("dataset_kind","unknown")) for row in rows})
    rotation_on_count=sum(bool(row.get("rotation_enabled")) for row in rows)
    result = {"baseline_file": str(args.baseline), "sensitivity_files": [str(p) for p in args.sensitivity],
              "actual_run_count": len(rows), "rotation_on_arm_count": rotation_on_count,
              "splits": splits, "rotation_enabled_only": True,
              "coefficients_per_radian": coefficients, "arms": arms,
              "paired_scenario_bootstrap_differences": comparisons,
              "safety_gated_pareto_by_coefficient": pareto_by_coefficient,
              "selection_note": "No aggregate score is calculated; report safety, completion, cost and other dimensions separately."}
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(result, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    lines = ["# Rotation coefficient sensitivity", "",
        f"Splits: {', '.join(splits)}; **{len(rows)} total runs**, including {rotation_on_count} rotation-enabled arms, across coefficients {', '.join(f'{x:g}' for x in coefficients)}. Paired intervals resample the same scenario IDs.",
        "Rotation remains a runtime quote input. The bundled V5 equations and defaults were not modified. Locked sets were not read.",
        "", "| Method | Coefficient | Complete | Unsafe approvals | Oracle collisions | Coverage mean | V5 cost median (completed) | Decisions median | Peak bytes median |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for key, arm in arms.items():
        method, _, coefficient = key.split("|")
        f = lambda x: "N/A" if x is None else f"{x:.5g}"
        lines.append(f"| {method} | {coefficient.split('=')[1]} | {arm['completed']}/{arm['n']} | {arm['unsafe_approvals']} | {arm['execution_collisions']} | {f(arm['coverage_fraction']['mean'])} | {f(arm['completed_mission_v5_cost']['median'])} | {f(arm['decisions']['median'])} | {f(arm['peak_traced_bytes']['median'])} |")
    lines += ["", "## Paired differences vs coefficient 0.5", "",
              "Differences are left coefficient minus 0.5. Completed-only cost includes scenarios both coefficients completed.", "",
              "| Method | Left coefficient | Measure | n | Mean difference | 95% paired bootstrap interval |", "|---|---:|---|---:|---:|---:|"]
    for item in comparisons:
        if item["metric"] == "mission_v5_cost" and item["both_complete"]:
            label = "V5 cost (both complete)"
        else:
            label = item["metric"]
        lo, hi = item["ci95"]
        f = lambda x: "N/A" if x is None else f"{x:.5g}"
        lines.append(f"| {item['method']} | {item['left_coefficient']:g} | {label} | {item['n_pairs']} | {f(item['mean_difference'])} | [{f(lo)}, {f(hi)}] |")
    lines += ["", "No combined score or final algorithm selection is produced."]
    lines += ["", "## Safety-gated Pareto sensitivity by coefficient", "",
        "Each coefficient is a separate operating assumption. The axes remain separate; no scalar ranking is calculated.",
        "", "| Coefficient | Nondominated candidates | Safety-gate exclusions |", "|---:|---|---|"]
    for coefficient, item in sorted(pareto_by_coefficient.items(), key=lambda pair: float(pair[0])):
        lines.append(f"| {coefficient} | {', '.join(item['nondominated']) or 'N/A'} | {', '.join(item['unsafe_oracle_rejected']) or 'none'} |")
    args.markdown.parent.mkdir(parents=True, exist_ok=True)
    args.markdown.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"actual_run_count": len(rows), "coefficients": coefficients,
                      "json": str(args.json), "markdown": str(args.markdown)}, sort_keys=True))


if __name__ == "__main__":
    main()
