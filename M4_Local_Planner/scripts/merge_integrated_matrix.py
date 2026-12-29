"""Merge preserved valid Stack rows and resumed rows into a checked matrix."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import random

from run_integrated_matrix import ENVIRONMENTS, MASTER_SEED, METHODS


def key(row):
    return (row["family"],row["method"],bool(row["rotation_enabled"]))


def read(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("existing",type=Path)
    parser.add_argument("resumed",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    original=read(args.existing); resumed=read(args.resumed)
    completed={key(row) for row in original}
    arms=[(environment.removesuffix("_development"),method,rotation)
          for environment in ENVIRONMENTS for method in METHODS
          for rotation in (False,True)]
    pending=[arm for arm in arms if arm not in completed]
    random.Random(MASTER_SEED ^ 0x4D34504C).shuffle(pending)
    if len(pending)!=len(resumed):
        raise SystemExit(f"resume row count does not match deterministic arm order: {len(resumed)} vs {len(pending)}")
    for index,(row,arm) in enumerate(zip(resumed,pending),1):
        expected=(arm[0],arm[1],arm[2])
        if "family" not in row:
            # The actual Stack returned before arm metadata was attached because
            # Graph Generation built no anchor. Recover only the outer matrix key
            # from the deterministic run order; retain and classify its raw result.
            if row.get("reason")!="Graph Generation produced no initial anchor node":
                raise SystemExit(f"resume row {index} has unexpected missing metadata")
            row.update({"family":expected[0],"method":expected[1],
                        "rotation_enabled":expected[2],
                        "rotation_cost_per_rad":.5,
                        "flight_authorized":expected[0] in
                            ("flight_assisted","takeoff_regions","landing_regions"),
                        "matrix_metadata_recovered_from_seeded_arm_order":True})
        if key(row)!=expected:
            raise SystemExit(f"resume row {index} does not match seeded arm order: {key(row)} != {expected}")
    rows=original+resumed
    keys=[key(row) for row in rows]
    if len(set(keys))!=len(keys):
        raise SystemExit("duplicate arm found in integrated matrix merge")
    if len(rows)!=50:
        raise SystemExit(f"integrated matrix is incomplete: {len(rows)} of 50 arms")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text("".join(json.dumps(row,sort_keys=True,separators=(",",":"))+"\n"
                                     for row in rows),encoding="utf-8")
    startup_failures=sum(row.get("reason")=="Graph Generation produced no initial anchor node"
                         for row in rows)
    manifest={"actual_run_count":len(rows),"reused_valid_arms":len(original),
        "resumed_arms":len(resumed),"duplicate_arm_keys":0,
        "graph_generation_no_anchor_unresolved_arms":startup_failures,
        "existing_sha256":hashlib.sha256(args.existing.read_bytes()).hexdigest(),
        "resumed_sha256":hashlib.sha256(args.resumed.read_bytes()).hexdigest(),
        "raw_source_files_preserved":True,"timers_used":False,
        "cpu_cycles":"N/A (no valid Jetson PMU counters available)"}
    args.output.with_suffix(args.output.suffix+".manifest.json").write_text(
        json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(manifest,sort_keys=True))


if __name__=="__main__":
    main()
