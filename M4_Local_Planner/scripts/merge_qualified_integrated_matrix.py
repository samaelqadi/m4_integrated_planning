"""Retain valid Stack arms and substitute the ten no-anchor corridor arms."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path


def read(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def key(row):
    return row["family"],row["method"],bool(row["rotation_enabled"])


def main():
    root=Path(__file__).resolve().parents[1]
    original=root/"results"/"integrated_stack_matrix_complete.jsonl"
    retest=root/"results"/"integrated_stack_corridor_above_retests.jsonl"
    output=root/"results"/"integrated_stack_matrix_qualified.jsonl"
    old=read(original)
    replacement=read(retest)
    excluded=[row for row in old if row["family"]=="corridor_at"]
    retained=[row for row in old if row["family"]!="corridor_at"]
    rows=retained+replacement
    keys=[key(row) for row in rows]
    if len(rows)!=50 or len(set(keys))!=50:
        raise SystemExit(f"qualified matrix has {len(rows)} rows and {len(set(keys))} unique arms")
    if len(excluded)!=10 or any(row.get("moves",0)!=0 or
            row.get("reason")!="Graph Generation produced no initial anchor node"
            for row in excluded):
        raise SystemExit("the replaced slice is not exactly the ten startup-failure arms")
    output.write_text("".join(json.dumps(row,sort_keys=True,separators=(",",":"))+"\n"
                                    for row in rows),encoding="utf-8")
    manifest={"effective_candidate_arms":50,"raw_stack_runs":60,
        "retained_prior_arms":len(retained),"replacement_corridor_above_arms":len(replacement),
        "excluded_no_anchor_corridor_at_arms":len(excluded),"duplicate_arm_keys":0,
        "prior_raw_matrix_sha256":hashlib.sha256(original.read_bytes()).hexdigest(),
        "corridor_retest_sha256":hashlib.sha256(retest.read_bytes()).hexdigest(),
        "raw_invalid_startup_arms_preserved":True,"timers_used":False,
        "cpu_cycles":"N/A (no valid Jetson PMU counters available)"}
    output.with_suffix(output.suffix+".manifest.json").write_text(
        json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(manifest,sort_keys=True))


if __name__=="__main__":
    main()
