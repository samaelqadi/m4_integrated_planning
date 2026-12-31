"""Reconstruct the observed final flight map and diagnose denied flight routes."""
import json
from pathlib import Path
import sys
from collections import Counter,defaultdict
from unittest.mock import patch

from primitive_v3_resolve_missions import SupportRayCrossing,run_complex,smoke
from scripts import qualify_autonomous_integrated as auth
from scripts import qualify_incremental_cheaper_flight as cheaper
from local_planner.contracts import Movement,GlobalEdgeTicket
from local_planner.algorithms import trajectory_from_path
from local_planner import geometry
from integration.stack import Stack

source=Path(sys.argv[2]); out=Path(sys.argv[3])
row=next(r for r in map(json.loads,source.read_text().splitlines()) if r['family']=='obstructed_flight_crossing')
env,launch,tracks,faults,flight,loc,_=run_complex.describe('obstructed_flight_crossing',4)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
sky=smoke.Sensor(truth.airspace.occupancy,truth.airspace.geometry.resolution_m)
observer=SupportRayCrossing(env,True,origin_padding_cells=1)
observer.scan(floor,sky,(*launch,0.,0.,smoke.NodeMode.WALK))
for dispatch in row['dispatches']:
    for point in dispatch['executed_poses'][-1:]:
        observer.scan(floor,sky,(*point[:4],smoke.NodeMode(point[4])))
current=(*row['final_confirmed_pose'][:4],smoke.NodeMode(row['final_confirmed_pose'][4]))
observed=observer.publish(smoke._observed_world_snapshot(truth,floor,sky))
assert floor.mask.sum()==row['observation_publications'][-1]['observed_ground_cells']
assert sky.mask.sum()==row['observation_publications'][-1]['observed_air_cells']
from scripts.qualify_reconnaissance_flight import ReconnaissanceObservation
class ReconCrossing(SupportRayCrossing,ReconnaissanceObservation):
    pass
recon=ReconCrossing(env,True)
recon.visited=observer.visited.copy()
recon.origin_padding_cells=1
report={}
def authorize(revision,weights):
    result=recon.air_permissions(observed,revision,weights,current)
    report.update(recon.last_recon_diagnostic)
    report["air_edges"]=len(result)
    report["events"]=recon.events
    return result
stack=Stack('flight-diagnostic',truth.frame_id or 'test',env.config,authorize,profile='I',profile_file=run_complex.SETTINGS,
            sensor_range=None,near_range=0.,seed=smoke.SPEC['seed'],rotation_enabled=True,rotation_cost_per_rad=.5)
stack.observe(observed,1,1,confirmed_pose=current)
out.write_text(json.dumps(report,indent=2,default=str)+'\n',encoding='utf-8')
print(report)
