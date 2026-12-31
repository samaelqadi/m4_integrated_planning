import json,sys,math
from pathlib import Path
sys.path.append(str(Path('benchmark/development_fixture').resolve()))
import local_planner
local_planner.__path__.append(str(Path('benchmark/development_fixture/local_planner').resolve()))
from run_complex import describe, smoke, M4_SIMULATION_GEOMETRY
from local_planner.contracts import Pose,Mode,Movement,GlobalEdgeTicket,Box
from local_planner.map_evidence import MapEvidenceAdapter
from local_planner.oracle import _static_separation,_pose_at
r=json.loads(Path(sys.argv[1] if len(sys.argv)>1 else 'benchmark/maze_roadmap_recovery.json').read_text()); env,start,*_=describe('bottleneck_maze',13)
truth=env.observed_world(); floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m); smoke._panoramic_scan(floor,(*start,0.,0.,smoke.NodeMode.WALK))
for d in r['dispatches']:
    poses=tuple(Pose(*p[:4],Mode(p[4])) for p in d['executed_poses'])
    for p in smoke._traversed_observation_poses(poses,floor.pitch/2): smoke._panoramic_scan(floor,p)
    selected=d.get('selected_observation_pose')
    if selected: smoke._panoramic_scan(floor,(*selected[:4],smoke.NodeMode(selected[4])))
    if poses:
        p=poses[-1]; smoke._panoramic_scan(floor,(*p.xyz(),p.yaw_rad,smoke.NodeMode.WALK))
assert floor.mask.sum()==r['observation_publications'][-1]['observed_ground_cells']
s=next(s for s in reversed(r['steps']) if s.get('local_kind')=='GLOBAL_REPLAN');a,b=(Pose(*s[k][:4],Mode(s[k][4])) for k in ('ticket_source','ticket_target'))
world=smoke._observed_world_snapshot(truth,floor,None)
ticket=GlobalEdgeTicket('diag','map',1,1,1,1,1,1,2,Movement.ROTATE,a,b)
e=smoke._map_evidence(MapEvidenceAdapter(1.,0.),world,ticket,env,r['moves']+1,localization_limit_m=r['localization_limit_m'])
body=M4_SIMULATION_GEOMETRY.rolling; turn=math.remainder(b.yaw_rad-a.yaw_rad,math.tau)
print('environment:',env.ground_truth,'heading',a,b,'localization',e.localization_sigma_m)
for kind,boxes,margin in [('static',e.observed_obstacles,tuple(x+e.obstacle_uncertainty_m for x in e.localization_sigma_m)),('unknown',e.unknown_regions,e.localization_sigma_m)]:
    nearby=[]
    for box in boxes:
        expanded=Box(tuple(x-m for x,m in zip(box.low,margin)),tuple(x+m for x,m in zip(box.high,margin)))
        gaps=[_static_separation(body,*_pose_at(a,b,turn,i/1000),expanded) for i in range(1001)]
        gap=min(gaps)
        if gap<.05: nearby.append((gap,box.source_id,box.low,box.high))
    print(kind,sorted(nearby)[:8]); print("other arc", min((_static_separation(body,*_pose_at(a,b,turn-math.copysign(math.tau,turn),i/1000),Box(tuple(x-m for x,m in zip(box.low,margin)),tuple(x+m for x,m in zip(box.high,margin)))) for box in boxes for i in range(1001)),default=999))
from local_planner.geometry import envelope_evidence_safe
from dataclasses import replace
caps=smoke._stack_capabilities(type('R',(),{'edges':{}})(),rotation_enabled=True,flight_authorized=False,can_stop=True,can_hover=False,provider_revision=1,robot_geometry=M4_SIMULATION_GEOMETRY)
e=replace(e,localization_sigma_m=(.005,.005,.005))
for d in range(-170,181,10):
    yaw=a.yaw_rad+math.radians(d)
    rot=replace(a,yaw_rad=yaw)
    turn_safe=envelope_evidence_safe(a,rot,body,max(.001,abs(math.radians(d))/1.2),e,{},start_s=e.sensor_tick)
    if turn_safe:
        b=Pose(a.x_m+.12*math.cos(yaw),a.y_m+.12*math.sin(yaw),a.z_m,yaw,Mode.WALK)
        fw=envelope_evidence_safe(rot,b,body,1.,e,{},start_s=e.sensor_tick)
        print(d,round(yaw,3),'turn safe',fw)