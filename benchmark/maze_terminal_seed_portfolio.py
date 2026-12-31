"""Test alternate actual Profile I publications on the same terminal observed maze."""
from concurrent.futures import ProcessPoolExecutor
from collections import defaultdict,deque
import json
from pathlib import Path
import sys

import numpy as np

sys.path.append(str(Path(sys.argv[1]).resolve()))
import local_planner
local_planner.__path__.append(str(Path(sys.argv[1]).resolve()/"local_planner"))
from run_complex import describe, SETTINGS
from scripts import integrated_mission_smoke as smoke
from integration.stack import Stack
from integration.exploration import edge_observation_target
from local_planner.contracts import Pose,Mode
from local_planner.scenarios import rng_for

row=json.loads(Path(sys.argv[2]).read_text())
env,start,*_=describe('bottleneck_maze',13)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
visited={tuple(start)}
smoke._panoramic_scan(floor,(*start,0.,0.,smoke.NodeMode.WALK))
for d in row['dispatches']:
    poses=tuple(Pose(*p[:4],Mode(p[4])) for p in d['executed_poses'])
    for p in smoke._traversed_observation_poses(poses,floor.pitch/2):
        smoke._panoramic_scan(floor,p)
        visited.add(p[:2])
    if poses:
        p=poses[-1]
        smoke._panoramic_scan(floor,(*p.xyz(),p.yaw_rad,smoke.NodeMode.WALK))
        visited.add(p.xyz()[:2])
assert floor.mask.sum()==row['observation_publications'][-1]['observed_ground_cells']
observed=smoke._observed_world_snapshot(truth,floor,None)
current=(*row['final_confirmed_pose'][:4],smoke.NodeMode.WALK)

def trial(attempt):
    seed=rng_for('roadmap_recovery',int(floor.mask.sum()),env.name,f'attempt_{attempt}').randrange(1,2**31)
    stack=Stack(f'maze-seed-{attempt}','map',env.config,None,profile='I',profile_file=SETTINGS,
                sensor_range=None,near_range=0.,rotation_enabled=True,rotation_cost_per_rad=.5,seed=seed)
    stack.observe(observed,1,1,confirmed_pose=current)
    anchor=next(i for i,p in stack.revision.states.items() if p==current)
    directed=[(i,a,b,stack._weights[i][0],m.movement.value) for i,(a,b,m) in stack.revision.edges.items() if i in stack._allowed]
    adj=defaultdict(list)
    for _,a,b,*_ in directed:
        adj[a].append(b)
    reachable={anchor};queue=deque([anchor])
    while queue:
        for b in adj[queue.popleft()]:
            if b not in reachable:
                reachable.add(b);queue.append(b)
    visible=lambda states:smoke._observed_mapping_viewpoints(states,observed.occupancy,floor.pitch,visited)
    targets=reachable & visible(stack.revision.states)
    edge=None if targets else edge_observation_target(stack.revision.states,directed,anchor,visible,floor.pitch/8)
    true_gain=np.zeros_like(floor.mask)
    for node in targets:
        probe=smoke.Sensor(floor.grid,floor.pitch)
        smoke._panoramic_scan(probe,stack.revision.states[node])
        true_gain|=probe.mask & ~floor.mask & (floor.grid==0)
    result={'true_free_observation_cells':int(true_gain.sum()),'attempt':attempt,'seed':seed,'nodes':len(stack.revision.states),'reachable':len(reachable),'reachable_targets':len(targets),'edge_view':edge}
    print(result,flush=True)
    return result

if __name__=='__main__':
    with ProcessPoolExecutor(3) as pool:
        results=list(pool.map(trial,range(2,10)))
    Path(sys.argv[3]).write_text(json.dumps(results,indent=2,default=str)+'\n')
