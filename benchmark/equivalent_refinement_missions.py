"""Equivalent observed-raster refinement on fixed-heading clutter and maze."""
from concurrent.futures import ProcessPoolExecutor,as_completed
import json
from pathlib import Path
import sys
from unittest.mock import patch

study=Path(sys.argv[1]).resolve();sys.path.append(str(study))
import local_planner
local_planner.__path__.append(str(study/"local_planner"))
import run_complex
from scripts import integrated_mission_smoke as smoke


def run(job):
    family,index,rotation,factor=job
    run_complex.BUDGET=None
    original=smoke.run_full_mission
    def refined(*a,**kw):
        kw["mapping_viewpoints"]=True
        kw["mapping_refinement_factor"]=factor
        kw["scan_traversed_path"]=True
        kw["edge_observation_targets"]=rotation
        kw["roadmap_recovery"]=rotation
        return original(*a,**kw)
    with patch.object(smoke,"run_full_mission",refined):
        row=run_complex.execute(family,index,rotation,"motion_primitive_search")
    return row


if __name__=="__main__":
    jobs=[("mixed_clutter",4,False,4),("bottleneck_maze",13,True,2)]
    with Path(sys.argv[2]).open("x",encoding="utf-8",newline="\n") as stream,ProcessPoolExecutor(2) as pool:
        for pending in as_completed([pool.submit(run,job) for job in jobs]):
            row=pending.result();stream.write(json.dumps(row,separators=(",",":"))+"\n");stream.flush()
            print(row['family'],row['outcome'],row['moves'],row['mission_completion_seen_free_cells'],row['mission_completion_required_free_cells'],flush=True)
