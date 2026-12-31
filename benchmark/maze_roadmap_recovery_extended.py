"""Maze sensitivity with observations along independently audited executed paths."""
import json
from pathlib import Path
import sys
from unittest.mock import patch

study=Path(sys.argv[1]).resolve()
sys.path.append(str(study))
import local_planner
local_planner.__path__.append(str(study/"local_planner"))
import run_complex
from scripts import integrated_mission_smoke as smoke

run_complex.BUDGET=None
original=smoke.run_full_mission

def continuous(*args,**kwargs):
    kwargs["scan_traversed_path"]=True
    kwargs["edge_observation_targets"]=True
    kwargs["roadmap_recovery"]=True
    kwargs["roadmap_recovery_limit"]=10
    return original(*args,**kwargs)

with patch.object(smoke,"run_full_mission",continuous):
    row=run_complex.execute("bottleneck_maze",13,True,"motion_primitive_search")
with Path(sys.argv[2]).open("x",encoding="utf-8",newline="\n") as stream:
    json.dump(row,stream,separators=(",",":"))
print(row["outcome"],row["moves"],row["mission_completion_seen_free_cells"],row["mission_completion_required_free_cells"],flush=True)
