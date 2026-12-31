"""Fresh matched incremental Profile I missions with the actual full stack."""
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
import json
from pathlib import Path
import sys

from scripts import qualify_autonomous_integrated as autonomous

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("study",type=Path)
parser.add_argument("output",type=Path)
parser.add_argument("--workers",type=int,default=3)
args=parser.parse_args()
sys.path.append(str(args.study.resolve()))
import local_planner
local_planner.__path__.append(str(args.study.resolve()/"local_planner"))
import run_complex
from run_complex import execute,SETTINGS

run_complex.BUDGET=224


def run(job):
    family,index,rotation=job
    if family in ("gap_off","gap_on","straight_partial_off"):
        row=autonomous.run(family,index,"development",profile_file=SETTINGS,profile="I")
        row["scenario"]=f"development-{family}-{index}"
    else:
        row=execute(family,index,rotation,"motion_primitive_search")
    assert row["graph_profile"]=="I"
    assert row["observation_publications"][0]["unknown_ground_cells"]>0
    return row


if __name__=="__main__":
    jobs=[("room_loop",13,True),("mixed_clutter",13,True),("mixed_clutter",13,False),
          ("bottleneck_maze",13,True),("gap_off",152,False),("gap_on",152,True),
          ("straight_partial_off",None,False)]
    with args.output.open("x",encoding="utf-8",newline="\n") as stream, ProcessPoolExecutor(args.workers) as pool:
        for pending in as_completed([pool.submit(run,job) for job in jobs]):
            row=pending.result()
            stream.write(json.dumps(row,separators=(",",":"))+"\n")
            stream.flush()
            print(row["scenario"],row["rotation_enabled"],row["outcome"],row["moves"],
                  row["unsafe_approvals"],row["execution_collisions"],row["execution_unverified"],flush=True)
