"""One development scenario per family and both rotation settings; diagnostics only."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.campaign import run_mission
from local_planner.scenarios import generate_dataset


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",required=True)
    args=parser.parse_args()
    cases=[]
    seen=set()
    for case in generate_dataset("development"):
        if case.family not in seen:
            seen.add(case.family)
            cases.append(case)
    output=Path(args.output)
    output.parent.mkdir(parents=True,exist_ok=True)
    with output.open("w",encoding="utf-8") as handle:
        for case in cases:
            for method in LocalPlanner.METHODS:
                for rotation in (False,True):
                    row=run_mission(case,method,rotation,operation_trace=True)
                    handle.write(json.dumps(row,separators=(",",":"))+"\n")
                    handle.flush()
                    failures=row["oracle_failures"]
                    print(case.case_id,method,int(rotation),row["outcome"],
                          len(failures),row["execution_collisions"],flush=True)


if __name__=="__main__":
    main()
