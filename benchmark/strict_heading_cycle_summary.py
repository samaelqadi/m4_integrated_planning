"""Summarize the interleaved laptop cycle records and verify paired semantics."""
import json
import statistics
from pathlib import Path


root = Path(__file__).resolve().parent

def read_arm(arm):
    return [r for f in sorted(root.glob(f"strict_heading_cycles_{arm}_*.json"))
            for r in json.loads(f.read_text())["rows"]]


def describe(values):
    values = sorted(values)
    return {"median": statistics.median(values),
            "p95": values[int(.95 * (len(values) - 1))], "maximum": max(values)}


baseline, optimized = read_arm("baseline"), read_arm("optimized")
assert len(baseline) == len(optimized) == 64
pairs = list(zip(baseline, optimized))
for old, new in pairs:
    keys = ("scenario", "rotation", "repetition", "method")
    assert tuple(old[k] for k in keys) == tuple(new[k] for k in keys)

def fixed_heading_walk(record):
    return not record["rotation"] and "walk" in record["scenario"]

summary = {}
for label, selector in (("fixed_heading_walk", fixed_heading_walk),
                        ("other", lambda record: not fixed_heading_walk(record)),
                        ("all", lambda record: True)):
    rows = [(a, b) for a, b in pairs if selector(a)]
    compared = ("decision", "trajectory_digest", "quote")
    unchanged = sum(all(a[k] == b[k] for k in compared) for a, b in rows)
    summary[label] = {"n": len(rows), "decisions_and_trajectories_equal": unchanged,
                      "baseline": describe([a["cycles"] for a, _ in rows]),
                      "optimized": describe([b["cycles"] for _, b in rows]),
                      "paired_median_ratio": statistics.median(b["cycles"]/a["cycles"] for a, b in rows)}
assert summary["other"]["decisions_and_trajectories_equal"] == 48
(root/"strict_heading_cycle_summary.json").write_text(json.dumps(summary, indent=2)+"\n")
print(json.dumps(summary, indent=2))
