"""Reconstruct the observed final flight map and diagnose denied flight routes."""
import json
from pathlib import Path
import sys
from collections import Counter,defaultdict
from unittest.mock import patch

from primitive_v3_resolve_missions import SupportRayCrossing,run_complex,smoke
from scripts import qualify_autonomous_integrated as auth
from scripts import qualify_incremental_cheaper_flight as cheaper
from local_planner.contracts import Movement,GlobalEdgeTicket
from local_planner.algorithms import trajectory_from_path
from local_planner import geometry
from integration.stack import Stack

source=Path(sys.argv[2]); out=Path(sys.argv[3])
row=next(r for r in map(json.loads,source.read_text().splitlines()) if r['family']=='obstructed_flight_crossing')
env,launch,tracks,faults,flight,loc,_=run_complex.describe('obstructed_flight_crossing',4)
truth=env.observed_world()
floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
sky=smoke.Sensor(truth.airspace.occupancy,truth.airspace.geometry.resolution_m)
observer=SupportRayCrossing(env,True,origin_padding_cells=1)
observer.scan(floor,sky,(*launch,0.,0.,smoke.NodeMode.WALK))
for dispatch in row['dispatches']:
    for point in dispatch['executed_poses'][-1:]:
        observer.scan(floor,sky,(*point[:4],smoke.NodeMode(point[4])))
current=(*row['final_confirmed_pose'][:4],smoke.NodeMode(row['final_confirmed_pose'][4]))
observed=observer.publish(smoke._observed_world_snapshot(truth,floor,sky))
assert floor.mask.sum()==row['observation_publications'][-1]['observed_ground_cells']
assert sky.mask.sum()==row['observation_publications'][-1]['observed_air_cells']
report={'ground_seen':int(floor.mask.sum()),'air_seen':int(sky.mask.sum()),'current':row['final_confirmed_pose'],'route_checks':[]}
original=auth._verified_candidate

def counted(adjacency,source,goal,*,flight,check,excluded,initial_stage=0):
    raw=cheaper._lowest_cost(adjacency,source,goal,flight,initial_stage=initial_stage)
    before=set(excluded)
    result=original(adjacency,source,goal,flight=flight,check=check,excluded=excluded,initial_stage=initial_stage)
    report['route_checks'].append({'goal':goal,'raw_route':raw is not None,'verified_route':result is not None,
        'raw_cost':raw.get('cost_v5') if raw else None,'new_exclusions':sorted(excluded-before)})
    return result

def authorize(revision,weights):
    report['sealed_columns']=__import__('numpy').flatnonzero(__import__('numpy').all(observed.occupancy>0,axis=0)).tolist()
    report['edges_by_movement']=dict(Counter(m.movement.value for _,_,m in revision.edges.values()))
    report['nodes']=len(revision.states)
    report['candidate_targets']=len(observer.targets(observed,revision,current))
    with patch.object(auth,'_verified_candidate',counted):
        allowed=observer.air_permissions(observed,revision,weights,current)
    rejected={edge for r in report['route_checks'] for edge in r['new_exclusions']}
    report['rejected_edge_movements']=dict(Counter(revision.edges[e][2].movement.value for e in rejected))
    report['allowed_edges']=len(allowed)
    # Re-run the identical evidence predicate for rejected edges, retaining reason counters.
    caps=smoke._stack_capabilities(revision,rotation_enabled=True,flight_authorized=True,can_stop=True,can_hover=True,provider_revision=1,robot_geometry=auth.GEOMETRY)
    reasons=Counter()
    blocking_sources=Counter()
    examples=[]
    horizontal_check=geometry._horizontal_sweep_may_hit

    def record_collision(a,b,radius,obstacle,margin):
        result=horizontal_check(a,b,radius,obstacle,margin)
        if result:
            prefix=obstacle.source_id.rsplit("_",3)[0]
            blocking_sources[prefix]+=1
            blocking.append({"source":obstacle.source_id,"low":obstacle.low,"high":obstacle.high})
        return result
    for edge_id in sorted(rejected):
        a,b,motion=revision.edges[edge_id]
        poses=tuple(smoke.Pose(*p[:4],smoke._mode(p[4])) for p in (motion.source,motion.target))
        ticket=GlobalEdgeTicket('diagnostic',observed.frame_id,revision.number,revision.map_revision,1,edge_id,revision.number,a,b,Movement(motion.movement.value),*poses)
        evidence=smoke._map_evidence(observer.map_adapter,observed,ticket,env,revision.map_revision,localization_limit_m=auth.LOC)
        trajectory=trajectory_from_path(tuple(p.xyz() for p in poses),ticket,caps,{})
        counters={}
        blocking=[]
        with patch.object(geometry,"_horizontal_sweep_may_hit",record_collision):
            safe=smoke.trajectory_evidence_safe(trajectory,evidence,caps,counters)
        if not safe:
            reasons.update({k:v for k,v in counters.items() if 'reject' in k or 'exhausted' in k})
            if len(examples)<12:
                examples.append({'edge':edge_id,'movement':motion.movement.value,'source':list(motion.source),'target':list(motion.target),'counters':counters,'blocking_evidence':blocking})
    report['rejection_counts']=dict(reasons);report['blocking_sources']=dict(blocking_sources);report['rejected_examples']=examples
    return allowed

stack=Stack('flight-diagnostic',truth.frame_id or 'test',env.config,authorize,profile='I',profile_file=run_complex.SETTINGS,
            sensor_range=None,near_range=0.,seed=smoke.SPEC['seed'],rotation_enabled=True,rotation_cost_per_rad=.5)
stack.observe(observed,1,1,confirmed_pose=current)
report['raw_routes']=sum(r['raw_route'] for r in report['route_checks'])
report['verified_routes']=sum(r['verified_route'] for r in report['route_checks'])
out.write_text(json.dumps(report,indent=2,default=str)+'\n',encoding='utf-8')
print({k:v for k,v in report.items() if k not in ('route_checks','rejected_examples')})
