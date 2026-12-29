"""Resume valid actual-Stack matrix arms without repeating completed arms."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import random

from local_planner.algorithms import LocalPlanner
from scripts.integrated_mission_smoke import run_full_mission
from scripts.run_integrated_matrix import ENVIRONMENTS, MASTER_SEED

ROOT=Path(__file__).resolve().parents[1]
METHODS=LocalPlanner.METHODS


def key(row):
    return (row["family"],row["method"],bool(row["rotation_enabled"]))


def source_hash():
    digest=hashlib.sha256()
    paths=list((ROOT/"local_planner").glob("*.py")) + [
        ROOT/"scripts"/"integrated_mission_smoke.py",
        ROOT/"scripts"/"run_integrated_matrix.py",
        ROOT/"scripts"/"resume_integrated_matrix.py"]
    for path in sorted(paths):
        digest.update(path.name.encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def load_rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--existing",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    arms=[(environment.removesuffix("_development"),method,rotation)
          for environment in ENVIRONMENTS for method in METHODS
          for rotation in (False,True)]
    valid=set(arms)
    old=load_rows(args.existing)
    current=load_rows(args.output) if args.output.is_file() else []
    completed={key(row) for row in (*old,*current)}
    if len(completed)!=len(old)+len(current):
        raise SystemExit("duplicate completed arm found while resuming matrix")
    if not completed<=valid:
        raise SystemExit(f"existing rows do not match corrected matrix arms: {completed-valid}")
    pending=[arm for arm in arms if arm not in completed]
    random.Random(MASTER_SEED ^ 0x4D34504C).shuffle(pending)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    manifest={"master_seed":MASTER_SEED,"environments":list(ENVIRONMENTS),
        "methods":list(METHODS),"rotation_conditions":["disabled","enabled"],
        "total_actual_run_count":len(arms),"reused_valid_arms":len(old),
        "already_resumed_arms":len(current),"remaining_actual_run_count":len(pending),
        "source_sha256":source_hash(),"existing_file":str(args.existing),
        "timers_used":False,"cpu_cycles":"N/A (no valid Jetson PMU counters available)"}
    args.output.with_suffix(args.output.suffix+".manifest.json").write_text(
        json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    with args.output.open("a",encoding="utf-8") as stream:
        for index,(family,method,rotation) in enumerate(pending,1):
            environment=family+"_development"
            result=run_full_mission(family,method,rotation_enabled=rotation,
                environment_name=environment,
                flight_authorized=family in ("flight_assisted","takeoff_regions",
                                             "landing_regions"),max_decisions=96)
            result["matrix_segment"]="resumed"
            result["matrix_source_sha256"]=manifest["source_sha256"]
            stream.write(json.dumps(result,sort_keys=True,separators=(",",":"))+"\n")
            stream.flush()
            print(json.dumps({"resumed_runs":index,"remaining_actual_run_count":len(pending),
                "total_actual_run_count":len(arms),"environment":environment,
                "method":method,"rotation_enabled":rotation,
                "outcome":result.get("outcome")}),flush=True)
    print(json.dumps(manifest,sort_keys=True))


if __name__=="__main__":
    main()
