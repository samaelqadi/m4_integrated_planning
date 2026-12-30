"""Count actual laptop process cycles inside separate pipeline stages."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import random
import os
import sys

from laptop_cycles import cycles

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("root",type=Path)
parser.add_argument("output",type=Path)
parser.add_argument("--runtime",required=True)
args=parser.parse_args()
root=args.root.resolve()
sys.path[:0]=[str(root/"M4_Local_Planner"),str(root)]
dll=os.add_dll_directory("C:/msys64/ucrt64/bin")
import numpy as np
from integration.stack import Stack
from m4_planning_core.world import GridGeometry,WorldModel
from m4_planning_core.graph import NodeMode
from m4_planning_core.robot_geometry import build_robot_config,load_robot_geometry
from local_planner.map_evidence import MapEvidenceAdapter
from local_planner.contracts import GlobalEdgeTicket, Mode, Movement, Pose

records=[]
robot=load_robot_geometry(root/"config/robots/m4_cylinder.yaml")
config=build_robot_config(robot,max_support_variation_m=.03,max_step_height_m=.08,flight_enabled=False)
for seed in (41729,51733,61739):
    rng=random.Random(seed)
    grid=GridGeometry(24,36,.125)
    truth=np.zeros((grid.rows,grid.cols),dtype=np.int8)
    for _ in range(6):
        x,y=rng.randrange(10,34),rng.randrange(7,22)
        truth[y:y+2,x:x+2]=1
    for replicate in range(2):
        stack=Stack(f"component-{seed}","map",config,None,rotation_cost_per_rad=.5,
                   profile_file=root/"config/profiles/real_scale.yaml",rotation_enabled=True)
        generator=stack.generator.update_heading
        price=stack._price
        collected={}
        def measured_generation(*a,**kw):
            start=cycles()
            result=generator(*a,**kw)
            collected["graph_generation"]=cycles()-start
            return result
        def measured_price(*a,**kw):
            start=cycles()
            result=price(*a,**kw)
            collected["price_and_delta"]=cycles()-start
            return result
        stack.generator.update_heading=measured_generation
        stack._price=measured_price
        anchor=(.6875,.6875,0.,0.,NodeMode.WALK)
        for publication,width in enumerate((14,24,36),1):
            occupancy=truth.copy()
            occupancy[:,width:]=-1
            elevation=np.zeros(occupancy.shape)
            elevation[occupancy<0]=np.nan
            world=WorldModel(grid,elevation,occupancy,frame_id="map")
            collected.clear()
            start=cycles()
            prices,hits=stack.observe(world,publication,publication,confirmed_pose=anchor)
            observe_cycles=cycles()-start
            rev=stack.revision
            if publication==1:
                i=next(i for i,p in rev.states.items() if p==anchor)
                assert stack.feedback(stack.id,rev.number,1,publication,i)
            evidence=MapEvidenceAdapter(obstacle_detection_probability=1.,false_positive_probability=0.)
            source=Pose(*anchor[:4],Mode.WALK)
            target=Pose(1.,.6875,0.,0.,Mode.WALK)
            ticket=GlobalEdgeTicket(stack.id,"map",rev.number,publication,1,10,rev.number,1,2,
                                    Movement.FORWARD,source,target)
            # Batch the small evidence build to avoid scheduler-counter quantization.
            start=cycles()
            for sample in range(16):
                evidence.build(world,ticket,sensor_tick=sample,localization_sigma_m=(.01,.01,.01),
                    detection_rng=random.Random(sample),false_positive_rng=random.Random(sample+100))
            evidence_cycles=cycles()-start
            records.append(dict(seed=seed,replicate=replicate,publication=publication,cycles=dict(collected),
                                observe_cycles=observe_cycles,evidence_build_cycles_batch=evidence_cycles,
                                evidence_builds=16,evidence_cells_processed=evidence.counters["evidence_cells_processed"],
                                nodes=len(rev.states),edges=len(rev.edges),priced=prices,cache_hits=hits))
        print(args.runtime,seed,replicate,flush=True)
args.output.write_text(json.dumps(dict(runtime=args.runtime,counter="QueryProcessCycleTime",
    locked_used=False,rows=records),indent=2)+"\n",encoding="utf-8")
