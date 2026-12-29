"""Run the corrected actual Stack matrix with Graph Generation timers disabled."""
from __future__ import annotations

import argparse
import hashlib
import importlib
import json
from pathlib import Path
import random

from local_planner.algorithms import LocalPlanner
from scripts.integrated_mission_smoke import run_full_mission

ROOT=Path(__file__).resolve().parents[1]
ENVIRONMENTS=("open_room_development","corridor_above_development",
              "flight_assisted_development","takeoff_regions_development",
              "landing_regions_development")
CAPABILITIES={
    "open_room_development":{"can_stop":True,"can_hover":False},
    "corridor_above_development":{"can_stop":True,"can_hover":False},
    "flight_assisted_development":{"can_stop":True,"can_hover":False},
    "takeoff_regions_development":{"can_stop":True,"can_hover":True},
    "landing_regions_development":{"can_stop":True,"can_hover":True},
}
METHODS=LocalPlanner.METHODS
MASTER_SEED=433455
OUTPUT=ROOT/"results"/"integrated_stack_matrix_current_capabilities.jsonl"


def source_hash():
    digest=hashlib.sha256()
    for path in sorted((ROOT/"local_planner").glob("*.py")):
        digest.update(path.name.encode()); digest.update(path.read_bytes())
    for path in (ROOT/"scripts"/"integrated_mission_smoke.py",Path(__file__)):
        digest.update(path.name.encode()); digest.update(path.read_bytes())
    provider=provider_source_manifest()
    digest.update(provider["source_sha256"].encode())
    return digest.hexdigest()


def provider_source_manifest():
    """Hash the exact imported v2 Stack tree and instrumented native bridge."""
    stack_module=importlib.import_module("integration.stack")
    root=Path(stack_module.__file__).resolve().parent.parent
    excluded={".git","__pycache__",".pytest_cache"}
    files=sorted(path for path in root.rglob("*")
                 if path.is_file() and not any(part in excluded for part in path.parts))
    digest=hashlib.sha256()
    per_file={}
    for path in files:
        relative=path.relative_to(root).as_posix()
        content_hash=hashlib.sha256(path.read_bytes()).hexdigest()
        per_file[relative]=content_hash
        digest.update(relative.encode())
        digest.update(bytes.fromhex(content_hash))
    return {"source_root":str(root),"source_file_count":len(files),
        "source_sha256":digest.hexdigest(),
        "native_bridge_sha256":per_file.get("integration/_native.so"),
        "key_source_sha256":{
            name:per_file[name] for name in (
                "integration/stack.py","integration/m4_costfunction.py",
                "integration/m4_global_planner.hpp","integration/native.cpp",
                "m4_planning_core/generation.py")}}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--environments",nargs="+",choices=ENVIRONMENTS,
                        default=list(ENVIRONMENTS))
    parser.add_argument("--output",type=Path,default=OUTPUT)
    parser.add_argument("--max-decisions",type=int,default=96)
    args=parser.parse_args()
    environments=tuple(args.environments)
    arms=[]
    for environment in environments:
        paired=[(method,rotation) for method in METHODS for rotation in (False,True)]
        seed=MASTER_SEED ^ int.from_bytes(hashlib.sha256(environment.encode()).digest()[:4],"big")
        random.Random(seed).shuffle(paired)
        arms.extend((environment,method,rotation) for method,rotation in paired)
    manifest={"master_seed":MASTER_SEED,"environments":list(environments),
        "methods":list(METHODS),"rotation_conditions":["disabled","enabled"],
        "actual_run_count":len(arms),"source_sha256":source_hash(),
        "provider_source":provider_source_manifest(),
        "run_order":"each environment uses an independent deterministic shuffled arm stream",
        "flight_authorized_only_for":["flight_assisted_development",
            "takeoff_regions_development","landing_regions_development"],
        "simulated_capabilities":CAPABILITIES,
        "timers_used":False,"graph_generation_perf_counter_stubbed":True,
        "max_decisions":args.max_decisions,
        "cpu_cycles":"N/A (no valid Jetson PMU counters available)"}
    output=args.output
    output.parent.mkdir(parents=True,exist_ok=True)
    output.with_suffix(output.suffix+".manifest.json").write_text(
        json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    with output.open("w",encoding="utf-8") as stream:
        for index,(environment,method,rotation) in enumerate(arms,1):
            family=environment.removesuffix("_development")
            row=run_full_mission(family,method,rotation_enabled=rotation,
                environment_name=environment,
                flight_authorized=family in ("flight_assisted","takeoff_regions",
                                               "landing_regions"),
                can_stop=CAPABILITIES[environment]["can_stop"],
                can_hover=CAPABILITIES[environment]["can_hover"],
                max_decisions=args.max_decisions)
            row["no_timer_matrix_source_sha256"]=manifest["source_sha256"]
            stream.write(json.dumps(row,sort_keys=True,separators=(",",":"))+"\n")
            stream.flush()
            print(json.dumps({"completed_runs":index,"actual_run_count":len(arms),
                "environment":environment,"method":method,"rotation_enabled":rotation,
                "outcome":row.get("outcome")}),flush=True)
    print(json.dumps({"result_file":str(output),**manifest},sort_keys=True))


if __name__=="__main__":
    main()
