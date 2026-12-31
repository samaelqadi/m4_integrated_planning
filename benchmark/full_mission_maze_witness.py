"""Reconstruct final maze observations and seek an independently safe viewpoint."""
import json
from pathlib import Path
import sys
from collections import deque

sys.path.append(str(Path(sys.argv[1]).resolve()))
import local_planner
local_planner.__path__.append(str(Path(sys.argv[1]).resolve()/"local_planner"))
from run_complex import describe,SETTINGS,truth_raster_with_relief
from scripts import integrated_mission_smoke as smoke
from integration.stack import Stack
from local_planner.scenarios import M4_SIMULATION_GEOMETRY

row=next(r for r in map(json.loads,Path(sys.argv[2]).read_text().splitlines()) if r['family']=='bottleneck_maze')
env,start,_,_,_,loc,_=describe('bottleneck_maze',13)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
smoke._panoramic_scan(floor,(*start,0.,0.,smoke.NodeMode.WALK))
visited={tuple(start)}
for d in row['dispatches']:
    if not d['executed_poses']:continue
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
record={'original_outcome':row['outcome'],'original_moves':row['moves'],'coverage_seen':row['mission_completion_seen_free_cells'],
        'coverage_required':row['mission_completion_required_free_cells'],'reconstructed_observed_map':True,
        'reconstructed_graph_nodes':len(stack.revision.states),'viewpoint_nodes':len(targets),'witness':witness}
Path(sys.argv[3]).write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')
print(record,flush=True)
