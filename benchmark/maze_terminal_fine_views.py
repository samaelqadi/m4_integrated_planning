"""Reconstruct final maze observations and seek an independently safe viewpoint."""
import json
from pathlib import Path
import sys
from collections import deque,defaultdict
import math
import numpy as np

sys.path.append(str(Path(sys.argv[1]).resolve()))
import local_planner
local_planner.__path__.append(str(Path(sys.argv[1]).resolve()/"local_planner"))
from run_complex import describe,SETTINGS,truth_raster_with_relief
from scripts import integrated_mission_smoke as smoke
from integration.stack import Stack
from local_planner.scenarios import M4_SIMULATION_GEOMETRY

row=json.loads(Path(sys.argv[2]).read_text())
env,start,_,_,_,loc,_=describe('bottleneck_maze',13)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
smoke._panoramic_scan(floor,(*start,0.,0.,smoke.NodeMode.WALK))
visited={tuple(start)}
for d in row['dispatches']:
    if not d['executed_poses']:continue
    from local_planner.contracts import Pose,Mode
    actual=tuple(Pose(*p[:4],Mode(p[4])) for p in d['executed_poses'])
    for p in smoke._traversed_observation_poses(actual,floor.pitch/2):
        smoke._panoramic_scan(floor,p)
        visited.add(tuple(p[:2]))
    pose=d['executed_poses'][-1]
    smoke._panoramic_scan(floor,(*pose[:4],smoke.NodeMode(pose[4])))
    visited.add(tuple(pose[:2]))
assert int(floor.mask.sum())==row['observation_publications'][-1]['observed_ground_cells']
observed=smoke._observed_world_snapshot(truth,floor,None)
pose=(*row['final_confirmed_pose'][:4],smoke.NodeMode.WALK)
stack=Stack('maze-terminal-observed','map',env.config,None,profile='I',profile_file=SETTINGS,
    sensor_range=None,near_range=0.,rotation_enabled=True,rotation_cost_per_rad=.5,seed=smoke.SPEC['seed'])
stack.observe(observed,1,1,confirmed_pose=pose)
anchor=next(i for i,p in stack.revision.states.items() if p==pose)
assert stack.feedback(stack.id,stack.revision.number,1,2,anchor)
targets=smoke._observed_mapping_viewpoints(stack.revision.states,observed.occupancy,floor.pitch,visited)
caps=smoke._stack_capabilities(stack.revision,rotation_enabled=True,flight_authorized=False,
    can_stop=True,can_hover=False,provider_revision=1,robot_geometry=M4_SIMULATION_GEOMETRY)
witness=smoke._remaining_ground_observation_witness(stack,env,truth_raster_with_relief(env),floor,caps,True,
    state_budget=len(stack.revision.states)+1)
adjacency=defaultdict(list)
for edge in stack._allowed:
    a,b,motion=stack.revision.edges[edge]
    adjacency[a].append((b,edge,motion))
reachable={anchor}
queue=deque([anchor])
while queue:
    for target,_,_ in adjacency[queue.popleft()]:
        if target not in reachable:
            reachable.add(target)
            queue.append(target)
edge_samples={}
parents={}
for source in sorted(reachable):
    for target,edge,motion in adjacency[source]:
        if motion.movement.value!="FORWARD":continue
        length=math.dist(motion.source[:3],motion.target[:3])
        subdivisions=max(1,math.ceil(length/(floor.pitch/8)))
        for i in range(1,subdivisions):
            f=i/subdivisions
            pt=tuple(a+(b-a)*f for a,b in zip(motion.source[:3],motion.target[:3]))
            key=len(edge_samples)
            edge_samples[key]=(*pt,motion.source[3],smoke.NodeMode.WALK)
            parents[key]=(source,target,edge)
views=smoke._observed_mapping_viewpoints(edge_samples,observed.occupancy,floor.pitch,visited)
missing=(floor.grid==0)&~floor.mask
witnesses=[]
for i in sorted(views):
    probe=smoke.Sensor(floor.grid,floor.pitch)
    smoke._panoramic_scan(probe,edge_samples[i])
    gain=int((probe.mask & missing).sum())
    if gain:
        witnesses.append({"edge":parents[i][2],"source_node":parents[i][0],"target_node":parents[i][1],"pose":edge_samples[i],"cells":gain})
report_edges={"reachable_nodes":len(reachable),"edge_sample_positions":len(edge_samples),"observed_only_viewpoints":len(views),"true_free_observation_witnesses":len(witnesses),"examples":witnesses[:10]}
record={'original_outcome':row['outcome'],'original_moves':row['moves'],'coverage_seen':row['mission_completion_seen_free_cells'],
        'coverage_required':row['mission_completion_required_free_cells'],'reconstructed_observed_map':True,
        'reconstructed_graph_nodes':len(stack.revision.states),'viewpoint_nodes':len(targets),'witness':witness,'edge_observation':report_edges}
Path(sys.argv[3]).write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')
print(record,flush=True)
