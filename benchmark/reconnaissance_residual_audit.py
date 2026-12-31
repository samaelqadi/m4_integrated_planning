"""Audit remaining free cells after the original obstructed-gap flight."""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.ndimage import label
from primitive_v3_resolve_missions import SupportRayCrossing,run_complex,smoke
from scripts.rescue_relevance import RescueTargetModel,certified_non_target_cells

row=json.loads(Path(sys.argv[2]).read_text())
env,start,*_=run_complex.describe("obstructed_flight_crossing",4)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
sky=smoke.Sensor(truth.airspace.occupancy,truth.airspace.geometry.resolution_m)
observer=SupportRayCrossing(env,True)
observer.scan(floor,sky,(*start,0.,0.,smoke.NodeMode.WALK))
for d in row["dispatches"]:
    if d["executed_poses"]:
        p=d["executed_poses"][-1]
        observer.scan(floor,sky,(*p[:4],smoke.NodeMode(p[4])))
assert floor.mask.sum()==row["observation_publications"][-1]["observed_ground_cells"]
assert sky.mask.sum()==row["observation_publications"][-1]["observed_air_cells"]
missing_ground=(floor.grid==0)&~floor.mask
missing_air=(sky.grid==0)&~sky.mask
# Certified full-volume cells from the independent analytic sensor fixture.
# A partially occupied voxel is never certified solid. Only already observed
# solid cells are provided to the Mapping-side relevance classifier.
points=sky.points
half=sky.pitch/2
fully_solid=np.zeros(len(points),dtype=bool)
for region in env.air_truth.obstacles:
    lo=np.asarray(region.box.lower);hi=np.asarray(region.box.upper)
    fully_solid|=np.all((points-half>=lo)&(points+half<=hi),axis=1)
fully_solid=fully_solid.reshape(sky.grid.shape)
observed_solid=fully_solid & sky.mask
model=RescueTargetModel(subdivisions=4)
certified=certified_non_target_cells(observed_solid,sky.pitch,model)
true_excluded=certified_non_target_cells(fully_solid,sky.pitch,model)
assert not np.any(certified & ~true_excluded)
components,number=label(missing_air)
parts=[]
for i in range(1,number+1):
    subset=components==i
    xyz=points[subset.ravel()]
    parts.append({"count":len(xyz),"bounds":[xyz.min(axis=0).tolist(),xyz.max(axis=0).tolist()],"certified_excluded":int((subset&certified).sum()),"oracle_excluded":int((subset&true_excluded).sum())})
ground_details=[]
for gx,gy in floor.points[missing_ground.ravel()]:
    ix=int(gx/sky.pitch);iy=int(gy/sky.pitch)
    ground_details.append({"xy":[float(gx),float(gy)],"air_solid_column":sky.grid[:4,iy,ix].tolist(),"observed":sky.mask[:4,iy,ix].tolist(),"fully_solid":fully_solid[:4,iy,ix].tolist()})
report={"ground_details":ground_details,"missing_ground":int(missing_ground.sum()),"missing_air":int(missing_air.sum()),"ground_positions":floor.points[missing_ground.ravel()].tolist(),
        "certified_excluded_missing_air":int((missing_air&certified).sum()),"oracle_excluded_missing_air":int((missing_air&true_excluded).sum()),"air_components":parts}
Path(sys.argv[3]).write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
print(report,flush=True)
