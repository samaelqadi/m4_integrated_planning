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
unknown=~sky.mask
components,n=label(unknown,structure=np.ones((3,3,3)))
missing=(sky.grid==0)&unknown
summaries=[]
for key in np.unique(components[missing]):
    subset=components==key
    xyz=sky.points[subset.ravel()]
    summaries.append({'unknown_cells':int(subset.sum()),'missing_free_cells':int((missing&subset).sum()),'bounds_m':[xyz.min(axis=0).tolist(),xyz.max(axis=0).tolist()],'extents_m':(xyz.max(axis=0)-xyz.min(axis=0)+sky.pitch).tolist()})
result={'unknown_components_with_missing_free_cells':summaries,'unknown_cells':int(unknown.sum())}
Path(sys.argv[3]).write_text(json.dumps(result,indent=2)+'\n')
print(result)
