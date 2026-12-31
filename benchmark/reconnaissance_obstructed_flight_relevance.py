"""Combined incremental gap qualification with certified cross-layer relevance."""
import json
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np

from primitive_v3_resolve_missions import SupportRayCrossing,run_complex,smoke
from scripts.qualify_reconnaissance_flight import ReconnaissanceObservation
from scripts.rescue_relevance import RescueTargetModel


class ReconCrossing(SupportRayCrossing,ReconnaissanceObservation):
    pass


model=RescueTargetModel()
env,*_=run_complex.describe("obstructed_flight_crossing",4)
truth=env.observed_world()
grid=truth.airspace.geometry
pitch=grid.resolution_m
shape=truth.airspace.occupancy.shape
assert truth.geometry.resolution_m==pitch
assert tuple(grid.origin_xyz_m)==(truth.geometry.origin_x_m,truth.geometry.origin_y_m,0.)
assert shape[1:]==truth.occupancy.shape
points=(np.indices(shape)[::-1].reshape(3,-1).T+.5)*pitch+grid.origin_xyz_m
solid=np.zeros(len(points),dtype=bool)
# Simulated Mapping certifies whole solid voxels only when the range
# observation actually reports that occupied voxel. Truth is confined
# to the mapping simulator and independent oracle reference.
for region in env.air_truth.obstacles:
    solid|=np.all((points-pitch/2>=region.box.lower)&(points+pitch/2<=region.box.upper),axis=1)
solid=solid.reshape(shape)
height=model.minimum_diameter_m+2*model.geometry_uncertainty_m
layers=int(np.ceil(height/pitch))

def exclusion_masks(certified):
    # Ground support below a certified solid volume is not searchable free
    # space. It is still retained in the actual ground occupancy publication.
    ground=np.all(certified[:layers],axis=0)
    return ground,np.zeros(shape,dtype=bool)

oracle=exclusion_masks(solid)

def mapping_provider(observed):
    return exclusion_masks(solid & (observed.airspace.occupancy>0))

run_complex.BUDGET=None
original=smoke.run_full_mission

def configured(*a,**kw):
    kw.update(scan_traversed_path=True,rescue_exclusion_provider=mapping_provider,rescue_oracle_exclusions=oracle)
    return original(*a,**kw)

with patch.object(run_complex,"OccludedCrossing",ReconCrossing),patch.object(smoke,"run_full_mission",configured):
    result=run_complex.execute("obstructed_flight_crossing",4,True,"motion_primitive_search")
result["target_model"]={"minimum_diameter_m":model.minimum_diameter_m,"geometry_uncertainty_m":model.geometry_uncertainty_m,
    "certified_ground_solid_columns":layers}
with Path(sys.argv[2]).open("x",encoding="utf-8",newline="\n") as stream:
    json.dump(result,stream,separators=(",",":"))
print(result['outcome'],result['moves'],result['mission_completion_seen_free_cells'],result['mission_completion_required_free_cells'],
      result['mission_completion_excluded_free_cells'],result['unsafe_approvals'],result['execution_collisions'],flush=True)
