"""Audit and summarize paired local-route packages and tuning profiles."""
from __future__ import annotations

import argparse
from collections import defaultdict
import itertools
import json
from pathlib import Path

from scripts.summarize_campaign import bootstrap_mean_ci, mission_metrics


def arm(row):
    return row["method"], row["parameter_profile"], row["rotation_enabled"]


def _verified_rows(path):
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line]
    manifest = json.loads(path.with_suffix(path.suffix+".manifest.json").read_text(encoding="utf-8"))
    expected = {(case["case_id"], method, profile, rotation)
                for case in manifest["cases"] for method in manifest["methods"]
                for profile in manifest["profiles"] for rotation in (True, False)}
    actual = [(row["scenario"], *arm(row)) for row in rows]
    if len(set(actual)) != len(actual) or set(actual) != expected:
        raise ValueError("incomplete or duplicate paired candidate keys")
    if manifest["actual_run_count"] != len(rows) or any(
            row["source_sha256"] != manifest["source_sha256"] for row in rows):
        raise ValueError("source manifest and result rows disagree")
    return rows,manifest


def summarize(paths):
    if isinstance(paths,Path):
        paths=[paths]
    rows=[]; case_ids=set(); reference=None
    for path in paths:
        members,manifest=_verified_rows(path)
        identity={key:manifest.get(key) for key in (
            "split","source_sha256","robot_geometry","methods","profiles","rotation_cost_per_rad")}
        if reference is None:
            reference=identity
        elif reference!=identity:
            raise ValueError("combined controlled inputs have different sources or conditions")
        ids={case["case_id"] for case in manifest["cases"]}
        if ids & case_ids:
            raise ValueError("combined controlled inputs repeat environments")
        case_ids.update(ids)
        rows.extend(members)
    groups = defaultdict(list)
    for row in rows:
        groups[arm(row)].append(row)
    summaries = {}
    for (method, profile, rotation), members in sorted(groups.items()):
        key = f"{method}|{profile}|rotation={rotation}"
        metrics = mission_metrics(members)
        metrics["oracle_clean"] = not any(
            row["unsafe_approvals"] or row["execution_collisions"] or row["execution_unverified"]
            for row in members)
        metrics["unverified_execution_events"] = sum(row["execution_unverified"] for row in members)
        metrics["execution_pricing_failures"] = sum(row.get("execution_pricing_failures", 0)
                                                   for row in members)
        metrics["family_completion"] = {
            family: {"completed": sum(row["completed"] for row in members if row["family"] == family),
                     "runs": sum(row["family"] == family for row in members)}
            for family in sorted({row["family"] for row in members})}
        # Diagnostic cases are stratified, and two rotations share each
        # environment. Do not present arm counts as independent safety trials.
        metrics["one_sided_95_upper_mission_failure_bound"] = None
        summaries[key] = metrics
    pairs = []
    for left, right in itertools.combinations(sorted(groups), 2):
        if left[2] != right[2]:
            continue
        a = {row["scenario"]: row for row in groups[left]}
        b = {row["scenario"]: row for row in groups[right]}
        keys = sorted(a.keys() & b.keys())
        paired = [(a[key], b[key]) for key in keys]
        both = [(x, y) for x, y in paired if x["completed"] and y["completed"]
                and x["mission_v5_cost"] is not None and y["mission_v5_cost"] is not None]
        pairs.append({"left": list(left), "right": list(right), "paired_environments": len(keys),
            "completion_difference": bootstrap_mean_ci(
                [float(x["completed"])-float(y["completed"]) for x, y in paired], 433455),
            "paired_completed_v5_cost_difference": bootstrap_mean_ci(
                [x["mission_v5_cost"]-y["mission_v5_cost"] for x, y in both], 433456),
            "paired_coverage_difference": bootstrap_mean_ci(
                [x["coverage_fraction"]-y["coverage_fraction"] for x,y in paired], 433457)})
    return {"scenarios": len(case_ids), "actual_run_count": len(rows),
        "source_sha256": manifest["source_sha256"], "study": manifest["study"],
        "paired_keys_verified": True, "packages": summaries, "paired_comparisons": pairs,
        "interpretation": "Controlled local route diagnostics. Completion is ticket/route completion. Confidence intervals describe sampled paired cases; small strata cannot establish general superiority."}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, nargs="+")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = summarize(args.input)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True)+"\n", encoding="utf-8")
    print("Verified", result["actual_run_count"], "arms across", result["scenarios"], "environments")
