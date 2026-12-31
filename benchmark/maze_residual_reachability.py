"""Independent grid-resolution reachability and observation audit of the residual maze."""
import json
from pathlib import Path
import sys
import math
from collections import deque
import numpy as np
from scipy.ndimage import label

study=Path(sys.argv[1]).resolve()
sys.path.append(str(study))
import local_planner
local_planner.__path__.append(str(study/"local_planner"))
from run_complex import describe
from scripts import integrated_mission_smoke as smoke
from m4_planning_core.heading_validation import HeadingGroundState,HeadingGroundValidator
from m4_planning_core.overhead import OverheadWalk
from m4_planning_core.graph import NodeMode

r=json.loads(Path(sys.argv[2]).read_text())
env,start,*_=describe("bottleneck_maze",13)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
smoke._panoramic_scan(floor,(*start,0.,0.,NodeMode.WALK))
for dispatch in r['dispatches']:
    from local_planner.contracts import Pose,Mode
    points=tuple(Pose(*p[:4],Mode(p[4])) for p in dispatch['executed_poses'])
    for pose in smoke._traversed_observation_poses(points,floor.pitch/2):
        smoke._panoramic_scan(floor,pose)
    if dispatch['executed_poses']:
        p=dispatch['executed_poses'][-1];smoke._panoramic_scan(floor,(*p[:4],NodeMode(p[4])))
assert floor.mask.sum()==r['observation_publications'][-1]['observed_ground_cells']
observed=smoke._observed_world_snapshot(truth,floor,None)
missing=(floor.grid==0)&~floor.mask
checker=OverheadWalk(env.config.walk,env.config.rolling_height_m,env.config.overhead_policy)
validator=HeadingGroundValidator(env.config.walk,walk=checker,rotation_enabled=True)
# An independent support-and-swept-motion lattice witnesses feasible centres.
# It is an oracle diagnostic only; no hidden geometry reaches the planner.
step=truth.geometry.resolution_m/2
xs=np.arange(step/2,truth.geometry.cols*floor.pitch,step)
ys=np.arange(step/2,truth.geometry.rows*floor.pitch,step)
result={}
for name,world in (('observed',observed),('oracle_only_truth',truth)):
    admissible={}
    for iy,y in enumerate(ys):
        for ix,x in enumerate(xs):
            state=checker.check_state(world,float(x),float(y))
            if state.valid:admissible[ix,iy]=state.ground_z_m
    terminal=tuple(r['final_confirmed_pose'][:2]);root=min(admissible,key=lambda k:math.dist((xs[k[0]],ys[k[1]]),terminal))
    reachable={root};queue=deque([root]);observed_gain=np.zeros_like(missing)
    examples=[]
    while queue:
        x,y=queue.popleft();point=(float(xs[x]),float(ys[y]),admissible[x,y])
        probe=smoke.Sensor(floor.grid,floor.pitch);smoke._panoramic_scan(probe,(*point,0.,NodeMode.WALK))
        gain=probe.mask & missing
        if gain.any():
            if len(examples)<10:examples.append({'pose':point,'new_free_cells':int(gain.sum())})
            observed_gain|=gain
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nxt=(x+dx,y+dy)
            if nxt in reachable or nxt not in admissible:continue
            q=(float(xs[nxt[0]]),float(ys[nxt[1]]),admissible[nxt]);yaw=math.atan2(q[1]-point[1],q[0]-point[0])
            if validator.check_forward(world,HeadingGroundState(*point,yaw),HeadingGroundState(*q,yaw)):
                reachable.add(nxt);queue.append(nxt)
    result[name]={'admissible_centres':len(admissible),'reachable_centres':len(reachable),'missing_cells_visible':int(observed_gain.sum()),'examples':examples}
report={'missing_free_cells':int(missing.sum()),'resolution_m':step,'probe':result}
Path(sys.argv[3]).write_text(json.dumps(report,indent=2)+'\n')
print(report,flush=True)
