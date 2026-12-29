"""Report pooled, paired method differences within each primary split."""
from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

from summarize_stratified_campaign import load, paired_difference, summarize_group


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("development", type=Path)
    parser.add_argument("validation", type=Path)
    parser.add_argument("--json", type=Path, required=True)
    parser.add_argument("--markdown", type=Path, required=True)
    args = parser.parse_args()
    rows = load([args.development, args.validation])
    groups = defaultdict(list)
    for row in rows:
        groups[(row["split"], bool(row["rotation_enabled"]))].append(row)
    arms = {}
    pairwise = []
    methods = sorted({row["method"] for row in rows})
    for (split, rotation), values in sorted(groups.items()):
        by_method = {method: [row for row in values if row["method"] == method]
                     for method in methods}
        for method, method_rows in by_method.items():
            arms[f"{split}|rotation={'on' if rotation else 'off'}|{method}"] = summarize_group(method_rows)
        for index, left in enumerate(methods):
            for right in methods[index + 1:]:
                for metric, both_complete in (("completed", False),
                    ("coverage_fraction", False), ("mission_v5_cost", False),
                    ("mission_v5_cost", True)):
                    label = f"{split}{rotation}{left}{right}{metric}{both_complete}"
                    seed = 433455 + sum(map(ord, label))
                    pairwise.append({"split": split, "rotation_enabled": rotation,
                        "left": left, "right": right, "metric": metric,
                        **paired_difference(by_method[left], by_method[right], metric,
                                            seed, both_complete=both_complete)})
    result = {"actual_run_count": len(rows), "arms": arms,
        "paired_confidence_intervals": pairwise,
        "bootstrap_unit": "scenario; all candidates are paired within scenario",
        "bootstrap_repetitions": 2000,
        "multiple_comparison_correction": "none; intervals are descriptive",
        "timers_used": False,
        "cpu_cycles": "N/A (no valid Jetson PMU counters available)"}
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(result, sort_keys=True, indent=2) + "\n",
                         encoding="utf-8")
    fmt = lambda value: "N/A" if value is None else f"{value:.5g}"
    lines = ["# Pooled paired primary results", "",
        f"Actual raw runs: **{len(rows)}**. The independent statistical unit is each paired scenario.",
        "Intervals are descriptive 2,000-replicate paired bootstraps without a multiple-comparison correction.",
        "No aggregate score is calculated. Unresolved missions remain included in coverage and mission-cost results.", "",
        "| Split | Method | Rotation | Runs | Complete | Unsafe approvals | Oracle collisions | Coverage mean | Mission V5 median | Completed V5 median | Decisions p95 | Peak bytes p95 |",
        "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for label, summary in sorted(arms.items()):
        split, rotation, method = label.split("|", 2)
        lines.append(f"| {split} | {method} | {rotation.split('=')[1]} | {summary['runs']} | {summary['completed']}/{summary['runs']} | {summary['unsafe_approvals']} | {summary['execution_collisions']} | {fmt(summary['coverage_fraction']['mean'])} | {fmt(summary['mission_v5_cost']['median'])} | {fmt(summary['completed_mission_v5_cost']['median'])} | {fmt(summary['decisions']['p95'])} | {fmt(summary['peak_traced_bytes']['p95'])} |")
    lines += ["", "## Paired method differences", "",
        "Differences are left method minus right method. Completed-only V5 cost compares scenarios both methods completed.",
        "", "| Split | Rotation | Left | Right | Measure | Pairs | Mean difference | 95% interval |",
        "|---|---|---|---|---|---:|---:|---:|"]
    for item in pairwise:
        metric = item["metric"] + (" (both complete)" if item["both_complete"] else "")
        lo, hi = item["ci95_left_minus_right"]
        lines.append(f"| {item['split']} | {'on' if item['rotation_enabled'] else 'off'} | {item['left']} | {item['right']} | {metric} | {item['n_pairs']} | {fmt(item['mean_left_minus_right'])} | [{fmt(lo)}, {fmt(hi)}] |")
    args.markdown.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps({"actual_run_count": len(rows), "arm_count": len(arms),
                      "json": str(args.json), "markdown": str(args.markdown)}, sort_keys=True))


if __name__ == "__main__":
    main()
