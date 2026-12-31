"""Inspect wholly unobserved connected components, including unknown obstacles."""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.ndimage import label
from primitive_v3_resolve_missions import SupportRayCrossing,run_complex,smoke
from local_planner.contracts import Pose,Mode
row=json.loads(Path(sys.argv[2]).read_text())
env,launch,*_=run_complex.describe('obstructed_flight_crossing',4)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
sky=smoke.Sensor(truth.airspace.occupancy,truth.airspace.geometry.resolution_m)
observer=SupportRayCrossing(env,True)
observer.scan(floor,sky,(*launch,0.,0.,smoke.NodeMode.WALK))
for dispatch in row['dispatches']:
    poses=tuple(Pose(*p[:4],Mode(p[4])) for p in dispatch['executed_poses'])
    for p in smoke._traversed_observation_poses(poses,floor.pitch/2):
        observer.scan(floor,sky,p)
    if poses:
        p=poses[-1]
        observer.scan(floor,sky,(*p.xyz(),p.yaw_rad,smoke.NodeMode(p.mode)))
assert floor.mask.sum()==row['observation_publications'][-1]['observed_ground_cells']
assert sky.mask.sum()==row['observation_publications'][-1]['observed_air_cells']
from scripts.qualify_autonomous_integrated import _position
from integration.stack import Stack
missing=(sky.grid==0)&~sky.mask
assert missing.sum()==1
point=sky.points[missing.ravel()][0]
current=(*row['final_confirmed_pose'][:4],smoke.NodeMode(row['final_confirmed_pose'][4]))
observed=smoke._observed_world_snapshot(truth,floor,sky)
stack=Stack('flight-view-oracle',truth.frame_id or 'map',env.config,None,profile='I',profile_file=run_complex.SETTINGS,
            sensor_range=None,near_range=0.,seed=smoke.SPEC['seed'],rotation_enabled=True,rotation_cost_per_rad=.5)
stack.observe(observed,1,1,confirmed_pose=current)
# Consider every supplied state and edge, including disconnected and denied
# edges, so the oracle gives a generous upper bound on candidate viewpoints.
points=[_position(p) for p in stack.revision.states.values()]
state_count=len(points)
for _,(_,_,motion) in stack.revision.edges.items():
    a,b=_position(motion.source),_position(motion.target)
    count=max(1,int(np.ceil(np.linalg.norm(np.asarray(a)-b)/(sky.pitch/8))))
    points.extend(tuple(x+(y-x)*j/count for x,y in zip(a,b)) for j in range(1,count))
points=np.unique(np.asarray(points),axis=0)
delta=point-points
radius=smoke.SPEC['range_m']
candidates=np.flatnonzero(np.einsum('ij,ij->i',delta,delta)<=radius**2)
steps=int(np.ceil(2*radius/sky.pitch))
target_cell=np.floor(point/sky.pitch).astype(int)
for f in np.arange(1,steps)/steps:
    indices=np.floor((points[candidates]+f*delta[candidates])/sky.pitch).astype(int)
    inside=np.all((indices>=0)&(indices<np.asarray(sky.grid.shape[::-1])),axis=1)
    valid=np.zeros(len(candidates),dtype=bool)
    ix=indices[inside]
    valid[inside]=(sky.grid[tuple(ix.T[::-1])]==0)|np.all(ix==target_cell,axis=1)
    candidates=candidates[valid]
    if not len(candidates):
        break
result={'remaining_cell':point.tolist(),'graph_states':state_count,'graph_edges':len(stack.revision.edges),
        'distinct_viewpoints':len(points),'sample_step_m':sky.pitch/8,'visible_viewpoints':len(candidates),
        'examples':points[candidates[:10]].tolist(),'includes_disconnected_and_unauthorized_edges':True}
Path(sys.argv[3]).write_text(json.dumps(result,indent=2)+'\n')
print(result)
