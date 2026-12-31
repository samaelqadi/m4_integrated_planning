"""Assess the two sampled residual maze viewpoints against certified target relevance."""
import json
from pathlib import Path
import sys
import numpy as np

sys.path.append(str(Path(sys.argv[1]).resolve()))
import local_planner
local_planner.__path__.append(str(Path(sys.argv[1]).resolve()/"local_planner"))
from run_complex import describe,smoke
from scripts.rescue_relevance import RescueTargetModel,certified_non_target_cells
from local_planner.contracts import Pose,Mode
row=json.loads(Path(sys.argv[2]).read_text())
env,start,*_=describe('bottleneck_maze',13)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
smoke._panoramic_scan(floor,(*start,0.,0.,smoke.NodeMode.WALK))
for dispatch in row['dispatches']:
    poses=tuple(Pose(*p[:4],Mode(p[4])) for p in dispatch['executed_poses'])
    for pose in smoke._traversed_observation_poses(poses,floor.pitch/2):
        smoke._panoramic_scan(floor,pose)
    if poses:
        p=poses[-1];smoke._panoramic_scan(floor,(*p.xyz(),p.yaw_rad,smoke.NodeMode.WALK))
assert floor.mask.sum()==row['observation_publications'][-1]['observed_ground_cells']
solid=np.zeros(len(floor.points),dtype=bool)
for region in env.ground_truth.obstacles:
    solid|=np.all((floor.points-floor.pitch/2>=region.box.lower)&(floor.points+floor.pitch/2<=region.box.upper),axis=1)
solid=solid.reshape(floor.grid.shape)
model=RescueTargetModel()
certified=certified_non_target_cells(solid&floor.mask,floor.pitch,model)
reference=certified_non_target_cells(solid,floor.pitch,model)
assert not (certified&~reference).any()
missing=(floor.grid==0)&~floor.mask
checks=[]
for record in json.loads(Path(sys.argv[3]).read_text())['probe']['observed']['examples']:
    probe=smoke.Sensor(floor.grid,floor.pitch)
    smoke._panoramic_scan(probe,(*record['pose'],0.,smoke.NodeMode.WALK))
    cells=probe.mask&missing
    checks.append({'pose':record['pose'],'visible_free_cells':floor.points[cells.ravel()].tolist(),
                   'certified_excluded':int((cells&certified).sum()),'truth_excluded':int((cells&reference).sum())})
report={'missing_free_cells':int(missing.sum()),'certified_excluded_missing_free_cells':int((missing&certified).sum()),'truth_excluded_missing_free_cells':int((missing&reference).sum()),'checks':checks}
Path(sys.argv[4]).write_text(json.dumps(report,indent=2)+'\n')
print(report)
