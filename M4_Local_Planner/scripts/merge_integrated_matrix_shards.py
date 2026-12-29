"""Verify and merge actual Stack matrix environment shards."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from run_integrated_matrix_no_timers import CAPABILITIES, ENVIRONMENTS, METHODS, source_hash


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--shards",nargs="+",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    rows=[]; manifests=[]
    for path in args.shards:
        rows.extend(json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
                    if line.strip())
        manifest_path=path.with_suffix(path.suffix+".manifest.json")
        manifests.append(json.loads(manifest_path.read_text(encoding="utf-8")))
    expected={(environment.removesuffix("_development"),method,rotation)
              for environment in ENVIRONMENTS
              for method in METHODS for rotation in (False,True)}
    observed=[(row["family"],row["method"],bool(row["rotation_enabled"])) for row in rows]
    if len(observed)!=len(set(observed)) or set(observed)!=expected:
        raise SystemExit(f"integrated Stack matrix is incomplete or duplicated: {len(observed)} arms")
    if any(item.get("source_sha256")!=source_hash() for item in manifests):
        raise SystemExit("integrated Stack shard source hashes differ from current source")
    provider_sources=[item.get("provider_source") for item in manifests]
    if any(item!=provider_sources[0] for item in provider_sources[1:]):
        raise SystemExit("integrated Stack shards used different upstream provider trees")
    if not provider_sources[0] or not provider_sources[0].get("native_bridge_sha256"):
        raise SystemExit("integrated Stack shard lacks the instrumented native bridge identity")
    if any(item.get("timers_used") or not item.get("graph_generation_perf_counter_stubbed")
           for item in manifests):
        raise SystemExit("timer-disabled Stack fixture requirement failed")
    output=args.output; output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text("".join(json.dumps(row,sort_keys=True,separators=(",",":"))+"\n"
                                for row in rows),encoding="utf-8")
    manifest={"actual_run_count":len(rows),"environments":list(ENVIRONMENTS),
        "methods":list(METHODS),"rotation_conditions":["disabled","enabled"],
        "simulated_capabilities":CAPABILITIES,"master_seed":433455,
        "source_sha256":source_hash(),"timers_used":False,
        "provider_source":provider_sources[0],
        "graph_generation_perf_counter_stubbed":True,
        "cpu_cycles":"N/A (no valid Jetson PMU counters available)",
        "input_shards":[str(path) for path in args.shards]}
    output.with_suffix(output.suffix+".manifest.json").write_text(
        json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    print(json.dumps({"result_file":str(output),**manifest},sort_keys=True))


if __name__=="__main__":
    main()
