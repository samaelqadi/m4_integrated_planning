"""Observed-only preflight for local vantage and completed departure from a confirmed pose."""
import json,math,sys
from pathlib import Path
sys.path.append(str(Path(sys.argv[1]).resolve()))
import local_planner;local_planner.__path__.append(str(Path(sys.argv[1]).resolve()/'local_planner'))
from run_complex import describe,smoke,M4_SIMULATION_GEOMETRY
from scripts.edge_visibility import local_viewpoints
from m4_planning_core.overhead import OverheadWalk
from m4_planning_core.heading_validation import HeadingGroundValidator,HeadingGroundState
from local_planner.contracts import Pose,Mode
from local_planner.map_evidence import MapEvidenceAdapter
from local_planner.geometry import segment_evidence_safe
r=json.loads(Path(sys.argv[2]).read_text());env,start,*_=describe(r['family'],r['scenario_index']);truth=env.observed_world();floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
smoke._panoramic_scan(floor,(*start,0.,0.,smoke.NodeMode.WALK))
for d in r.get('combined_dispatches',r['dispatches']):
 p=tuple(Pose(*x[:4],Mode(x[4])) for x in d['executed_poses'])
 for a in smoke._traversed_observation_poses(p,floor.pitch/2):smoke._panoramic_scan(floor,a)
 s=d.get('selected_observation_pose')
 if s:smoke._panoramic_scan(floor,(*s[:4],smoke.NodeMode(s[4])))
 if p:a=p[-1];smoke._panoramic_scan(floor,(*a.xyz(),a.yaw_rad,smoke.NodeMode.WALK))
assert floor.mask.sum()==r['observation_publications'][-1]['observed_ground_cells']
w=smoke._observed_world_snapshot(truth,floor,None);checker=OverheadWalk(env.config.walk,env.config.rolling_height_m,env.config.overhead_policy);v=HeadingGroundValidator(env.config.walk,walk=checker,rotation_enabled=True)
def support_state(x,y):
 c=checker.check_state(w,x,y);return c.ground_z_m if c.valid else None
source=Pose(*r['final_confirmed_pose'][:4],Mode.WALK)
views=local_viewpoints(w.occupancy,floor.pitch,smoke.SPEC['range_m'],support_state,reachable_start=source.xyz(),footprint_radius=env.config.walk.footprint_radius_m)
from local_planner.scenarios import rng_for
from types import SimpleNamespace
caps=smoke._stack_capabilities(SimpleNamespace(edges={}),rotation_enabled=True,flight_authorized=False,can_stop=True,can_hover=False,provider_revision=1,robot_geometry=M4_SIMULATION_GEOMETRY)
loc=r['localization_limit_m'];adapter=MapEvidenceAdapter(1.,0.); loc_rng=rng_for("integrated",env.seed,env.name,f"localization_{r['moves']+1}"); sigma=tuple(loc_rng.uniform(.005,loc) for _ in range(3))
e=adapter.build_snapshot(w,graph_id='diag',frame_id='map',map_revision=1,source_pose=source,sensor_tick=1,localization_sigma_m=sigma,detection_rng=rng_for('diagnostic',13,'maze','a'),false_positive_rng=rng_for('diagnostic',13,'maze','b'))
def h(p):return HeadingGroundState(*p.xyz(),p.yaw_rad)
def safe_rotate(a,b):
 delta=abs(math.remainder(b.yaw_rad-a.yaw_rad,math.tau))
 return (delta<1e-9 or v.check_rotation(w,h(a),h(b))) and segment_evidence_safe(a,b,max(1e-9,delta/1.2),e,caps,{})
def safe_forward(a,b):
 length=math.dist(a.xyz(),b.xyz());dur=max(length/1.5,2*math.sqrt(length/1.5))
 return v.check_forward(w,h(a),h(b)) and segment_evidence_safe(a,b,dur,e,caps,{})
results=[]
for point,gain in views:
 yaw=math.atan2(point[1]-source.y_m,point[0]-source.x_m);a=Pose(*source.xyz(),yaw,Mode.WALK);b=Pose(*point,yaw,Mode.WALK)
 if not safe_rotate(source,a) or not safe_forward(a,b):continue
 exits=[]
 for heading in [yaw]+[i*math.pi/16 for i in range(-16,16)]:
  c=Pose(*point,heading,Mode.WALK)
  if not safe_rotate(b,c):continue
  for length in (.39,.26,.13):
   d=Pose(c.x_m+length*math.cos(heading),c.y_m+length*math.sin(heading),c.z_m,heading,Mode.WALK)
   if safe_forward(c,d):exits.append((heading,d.xyz()));break
 results.append({'point':point,'gain':gain,'entry_yaw':yaw,'exits':exits})
report={'current':r['final_confirmed_pose'],'supported_visible_views':len(views),'directly_approachable':len(results),'with_egress':sum(bool(v['exits']) for v in results),'options':sorted(results,key=lambda x:(-x['gain'],not bool(x['exits'])))}
Path(sys.argv[3]).write_text(json.dumps(report,indent=2));print(report['supported_visible_views'],report['directly_approachable'],report['with_egress'],report['options'][:3],flush=True)
