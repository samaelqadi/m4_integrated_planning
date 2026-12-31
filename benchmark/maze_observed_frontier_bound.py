"""Diagnostic: conservative observed-support reachability of unknown frontiers."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.ndimage import binary_dilation
sys.path.append(str(Path(sys.argv[1]).resolve()))
import local_planner
local_planner.__path__.append(str(Path(sys.argv[1]).resolve()/'local_planner'))
from run_complex import describe,smoke
from local_planner.contracts import Pose,Mode
from continuous_ground_reachability import possible_centres,visible_outer_bound
r=json.loads(Path(sys.argv[2]).read_text());env,start,*_=describe(r['family'],r['scenario_index']);w=env.observed_world();s=smoke.Sensor(w.occupancy,w.geometry.resolution_m)
smoke._panoramic_scan(s,(*start,0.,0.,smoke.NodeMode.WALK))
for d in r.get('combined_dispatches',r['dispatches']):
 p=tuple(Pose(*x[:4],Mode(x[4])) for x in d['executed_poses'])
 for v in smoke._traversed_observation_poses(p,s.pitch/2):smoke._panoramic_scan(s,v)
 selected=d.get('selected_observation_pose')
 if selected:smoke._panoramic_scan(s,(*selected[:4],smoke.NodeMode(selected[4])))
 if p:a=p[-1];smoke._panoramic_scan(s,(*a.xyz(),a.yaw_rad,smoke.NodeMode.WALK))
assert s.mask.sum()==r['observation_publications'][-1]['observed_ground_cells']
grid=s.observed(); radius=env.config.walk.footprint_radius_m
centres,half,n=possible_centres(grid,s.pitch,radius,start,8)
all_unknown='--all-unknown' in sys.argv
frontiers=np.argwhere(grid<0 if all_unknown else (grid<0)&binary_dilation(grid==0,structure=np.ones((3,3),bool)))
remaining=[]
for iy,ix in frontiers:
 target=(np.asarray((ix,iy))+.5)*s.pitch
 # Relax this particular endpoint's occupancy for visibility, while keeping
 # the original conservative, known-support centre set.
 rays=np.where(grid<0,0,grid) if all_unknown else grid.copy();rays[iy,ix]=0
 possible,examined,witness=visible_outer_bound(rays,s.pitch,smoke.SPEC['range_m'],centres,half,target,5,radius)
 if possible:remaining.append({'target':target.tolist(),'potential_view':witness})
report={'observed_cells':int(s.mask.sum()),'unknown_frontiers':len(frontiers),'possibly_visible_frontiers':remaining}
print(report);Path(sys.argv[3]).write_text(json.dumps(report,indent=2)+'\n')
