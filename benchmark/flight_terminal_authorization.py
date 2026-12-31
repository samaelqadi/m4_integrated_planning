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
from scripts.qualify_reconnaissance_flight import ReconnaissanceObservation
from integration.stack import Stack
class ReconCrossing(SupportRayCrossing,ReconnaissanceObservation):
    pass
recon=ReconCrossing(env,True)
recon.visited=observer.visited.copy()
recon.origin_padding_cells=row['observation_publications'][-1].get('origin_padding_cells',0)
current=(*row['final_confirmed_pose'][:4],smoke.NodeMode(row['final_confirmed_pose'][4]))
observed=recon.publish(smoke._observed_world_snapshot(truth,floor,sky))
result={}
def authorize(revision,weights):
    permitted=recon.air_permissions(observed,revision,weights,current)
    result.update(recon.last_recon_diagnostic)
    result['permitted_air_edges']=len(permitted)
    result['events']=recon.events
    return permitted
stack=Stack('flight-terminal-review',truth.frame_id or 'map',env.config,authorize,profile='I',profile_file=run_complex.SETTINGS,
            sensor_range=None,near_range=0.,seed=smoke.SPEC['seed'],rotation_enabled=True,rotation_cost_per_rad=.5)
stack.observe(observed,1,1,confirmed_pose=current)
Path(sys.argv[3]).write_text(json.dumps(result,indent=2,default=str)+'\n')
print(result)
