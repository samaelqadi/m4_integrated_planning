"""Independent optimistic visibility audit for fixed-heading synthetic crawl."""
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.append(sys.argv[1])
import local_planner
local_planner.__path__.append(str(Path(sys.argv[1]).resolve()/"local_planner"))
from run_complex import describe, smoke, M4_SIMULATION_GEOMETRY
from local_planner.contracts import Mode, Pose

row = next(r for r in map(json.loads, Path(sys.argv[2]).read_text().splitlines())
           if r['family'] == 'mixed_clutter')
env, start, *_ = describe('mixed_clutter', 4)
truth = env.observed_world()
floor = smoke.Sensor(truth.occupancy, truth.geometry.resolution_m)
smoke._panoramic_scan(floor, (*start, 0., 0., smoke.NodeMode.WALK))
for dispatch in row['dispatches']:
    poses = tuple(Pose(*p[:4], Mode(p[4])) for p in dispatch['executed_poses'])
    for pose in smoke._traversed_observation_poses(poses, floor.pitch / 2):
        smoke._panoramic_scan(floor, pose)
    if poses:
        p = poses[-1]
        smoke._panoramic_scan(floor, (*p.xyz(), p.yaw_rad, smoke.NodeMode.WALK))
assert floor.mask.sum() == row['observation_publications'][-1]['observed_ground_cells']
# Ignore dynamic obstacles and all safety margins: this can only enlarge the
# attainable set of viewpoints. The analytic static barrier bounds the ray.
body = M4_SIMULATION_GEOMETRY.rolling
lower_x, upper_x = body.low_m[0], body.high_m[0]
lo = start[0]
y = start[1]
hi = env.ground_truth.bounds.upper[0] - upper_x
for region in env.ground_truth.obstacles:
    box = region.box
    if box.upper[0] < lo + lower_x or box.lower[1] > y + body.high_m[1] or box.upper[1] < y + body.low_m[1]:
        continue
    hi = min(hi, box.lower[0] - upper_x)
assert hi >= row['final_confirmed_pose'][0]
missing = (floor.grid == 0) & ~floor.mask
radius = smoke.SPEC['range_m']
steps = math.ceil(2 * radius / floor.pitch)
fractions = np.arange(1, steps) / steps
visible = []
within_range = 0
for px, py in floor.points[missing.ravel()]:
    if abs(py - y) > radius:
        continue
    dx = math.sqrt(radius**2 - (py - y)**2)
    left, right = max(lo, px-dx), min(hi, px+dx)
    if right < left:
        continue
    within_range += 1
    # For each sampled ray, every possible occupancy change happens at a
    # column boundary. Check every open interval and its endpoints.
    boundaries = (np.arange(floor.grid.shape[1]+1) * floor.pitch)
    splits = (boundaries[None, :] - fractions[:, None] * px) / (1-fractions[:, None])
    cuts = np.unique(np.r_[left, right, splits[(splits > left) & (splits < right)]])
    candidates = np.r_[cuts, (cuts[:-1]+cuts[1:])/2]
    iy = np.floor((y + fractions * (py-y))/floor.pitch).astype(int)
    ix = np.floor((candidates[:, None]*(1-fractions) + fractions*px)/floor.pitch).astype(int)
    target_x, target_y = int(px/floor.pitch), int(py/floor.pitch)
    clear = np.all((floor.grid[iy, ix] == 0) | ((ix == target_x) & (iy == target_y)), axis=1)
    if clear.any():
        visible.append({'cell': [px, py], 'viewpoint_x': float(candidates[np.flatnonzero(clear)[0]])})
result = {'mission':row['outcome'], 'observed': int((~missing & (floor.grid == 0)).sum()),
          'unobserved': int(missing.sum()), 'optimistic_forward_interval_m': [lo, hi],
          'within_range': within_range, 'unobserved_visible_from_any_forward_pose': len(visible),
          'witnesses': visible, 'restriction': 'no rotation, no steering, no flight; disregard uncertainty and dynamic obstacles'}
Path(sys.argv[3]).write_text(json.dumps(result, indent=2)+'\n')
print(result)
