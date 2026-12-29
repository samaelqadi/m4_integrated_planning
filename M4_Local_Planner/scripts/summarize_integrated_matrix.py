"""Summarize actual Integrated Stack candidate replays, keeping owners separate."""
from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path


def percentile(values, q):
    if not values:
        return None
    ordered = sorted(values)
    index = max(0, math.ceil(q * len(ordered)) - 1)
    return ordered[index]


def stats(values):
    values = [float(x) for x in values if x is not None]
    if not values:
        return {"n": 0, "median": None, "p95": None, "p99": None,
                "maximum": None}
    return {"n": len(values), "median": percentile(values, .5),
            "p95": percentile(values, .95), "p99": percentile(values, .99),
            "maximum": max(values)}


def owner_distribution(rows, field):
    counters = {key for row in rows for key in row.get(field, {})}
    return {key: stats([row.get(field, {}).get(key, 0) for row in rows])
            for key in sorted(counters)}


def step_owner_distribution(rows, field):
    steps = [step for row in rows for step in row.get("steps", ())]
    counters = {key for step in steps for key in step.get(field, {})}
    return {key: stats([step.get(field, {}).get(key, 0) for step in steps])
            for key in sorted(counters)}


def summarize(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[(row["family"], row["method"], bool(row["rotation_enabled"]))].append(row)
    result = {}
    for (family, method, rotation), arms in sorted(groups.items()):
        key = f"{family}|{method}|rotation={'on' if rotation else 'off'}"
        movements = defaultdict(int)
        outcomes = defaultdict(int)
        for row in arms:
            outcomes[row.get("outcome", "UNKNOWN")] += 1
            for step in row.get("steps", ()):
                movements[step.get("movement", "UNKNOWN")] += 1
        result[key] = {
            "runs": len(arms), "outcomes": dict(sorted(outcomes.items())),
            "global_terminal_statuses": dict(sorted({
                status: sum(row.get("global_terminal_status") == status for row in arms)
                for status in {row.get("global_terminal_status") for row in arms}}
                .items())),
            "movement_calls": dict(sorted(movements.items())),
            "independent_oracle_approved_segments": stats([
                row.get("independent_oracle_approved_segments", 0) for row in arms]),
            "independent_oracle_executed_segments": stats([
                row.get("independent_oracle_executed_segments", 0) for row in arms]),
            "unsafe_approvals": sum(row.get("unsafe_approvals", 0) for row in arms),
            "execution_collisions": sum(row.get("execution_collisions", 0) for row in arms),
            "decisions": stats([row.get("decisions", 0) for row in arms]),
            "v5_priced_edges": stats([row.get("v5_priced_edges", 0) for row in arms]),
            "v5_cache_hits": stats([row.get("v5_cache_hits", 0) for row in arms]),
            "route_references": stats([row.get("actual_stack_route_reference_count", 0)
                                        for row in arms]),
            "mission_peak_traced_bytes": stats([
                row.get("mission_peak_traced_bytes", 0) for row in arms]),
            "process_peak_rss_kib": stats([row.get("process_peak_rss_kib", 0) for row in arms]),
            "local_operations": owner_distribution(arms, "local_operations"),
            "provider_operations": owner_distribution(arms, "provider_operations"),
            "graph_generation_operations": owner_distribution(arms,
                                                              "graph_generation_operations"),
            "global_planner_operations": owner_distribution(arms,
                                                            "actual_stack_global_planner_operations"),
            "map_evidence_operations": owner_distribution(arms, "map_evidence_operations"),
            "per_decision_peak_traced_bytes": stats([
                step.get("decision_peak_traced_bytes") for row in arms
                for step in row.get("steps", ())]),
            "per_decision_local_operations": step_owner_distribution(arms, "local_operations"),
            "per_decision_provider_operations": step_owner_distribution(arms, "provider_operations"),
            "per_decision_graph_generation_operations": step_owner_distribution(
                arms, "graph_generation_operations"),
            "per_decision_map_evidence_operations": step_owner_distribution(
                arms, "map_evidence_operations"),
            "per_decision_stack_v5_operations": step_owner_distribution(
                arms, "stack_v5_operations"),
            "per_decision_global_planner_operations": step_owner_distribution(
                arms, "global_planner_operations"),
        }
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("--json", type=Path, required=True)
    parser.add_argument("--markdown", type=Path, required=True)
    args = parser.parse_args()
    rows = [json.loads(line) for line in args.input.read_text(encoding="utf-8").splitlines()
            if line.strip()]
    summary = {"actual_run_count": len(rows), "runs": summarize(rows),
               "statistical_note": "Each family is one actual upstream environment; this matrix validates integration and is not a repeated-environment performance study."}
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(summary, sort_keys=True, indent=2) + "\n", encoding="utf-8")
    lines = ["# Actual Integrated Stack candidate matrix", "",
             f"Actual runs: **{len(rows)}**. Each arm reports source-owned counts separately. No timer or CPU-cycle estimate is used.",
             "", "| Environment | Method | Rotation | Runs | Global outcomes | Oracle collisions | Approved / executed segments | V5 priced edges median | Route refs median | Local decisions median |",
             "|---|---|---|---:|---|---:|---:|---:|---:|---:|"]
    for key, row in summary["runs"].items():
        environment, method, rotation = key.split("|")
        lines.append(f"| {environment} | {method} | {rotation.split('=')[1]} | {row['runs']} | {row['outcomes']} | {row['unsafe_approvals'] + row['execution_collisions']} | {row['independent_oracle_approved_segments']['median']} / {row['independent_oracle_executed_segments']['median']} | {row['v5_priced_edges']['median']} | {row['route_references']['median']} | {row['decisions']['median']} |")
    lines += ["", "Per-arm JSON contains median, p95, p99 and maximum for each separate Graph Generation, Local Planner, provider, V5 and Global Planner counter. Completed flight and transition coverage is reported only if observed; terminal Stack statuses remain unresolved when not complete."]
    args.markdown.parent.mkdir(parents=True, exist_ok=True)
    args.markdown.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"actual_run_count": len(rows), "json": str(args.json),
                      "markdown": str(args.markdown)}, sort_keys=True))


if __name__ == "__main__":
    main()
