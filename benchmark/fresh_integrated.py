"""Fresh, matched Profile I closed-loop missions for optimization parity.

Run in WSL/Linux with the selected integrated source root in M4_PROVIDER_ROOT
and first on PYTHONPATH alongside its Local Planner. Pass the existing
comparison fixture directory as an explicit input.
"""
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import sys

study=Path(sys.argv[1]).resolve()
sys.path.append(str(study))
import local_planner
local_planner.__path__.append(str(study/"local_planner"))
from run_complex import execute

cases=(("room_loop",3,True,"motion_primitive_search"),
       ("mixed_clutter",3,False,"motion_primitive_search"),
       ("obstructed_flight_crossing",3,True,"motion_primitive_search"))

def execute_case(case):
    return execute(*case)

if __name__=="__main__":
    output=Path(sys.argv[2])
    with ProcessPoolExecutor(3) as pool, output.open("x",encoding="utf-8") as stream:
        for row in pool.map(execute_case,cases):
            stream.write(json.dumps(row,separators=(",",":"))+"\n")
            stream.flush()
            print(row["scenario"],row["outcome"],row["moves"],flush=True)
