"""Closed-loop synthetic experiment. Truth and oracle stay outside Stack."""
from dataclasses import replace
import math
import resource
import sys
import json
from pathlib import Path
import numpy as np
from integration.stack import Stack
from m4_planning_core.mission1_environments import environments
from m4_planning_core.mission1_oracle import motion_verdict
from m4_planning_core.heading_reference import _raster_reason, _motion_reason
from m4_planning_core.heading_validation import HeadingGroundState
from m4_planning_core.heading_lattice import HeadingMotion
from m4_planning_core.multimodal_heading import ground_pose
from m4_planning_core.graph import MovementType
from m4_planning_core.flight_reference import FlightReference
from m4_planning_core.multimodal_heading_reference import audit_vertical

SPEC = json.loads(Path('manifest.json').read_text())


class Sensor:
    """Bounded synthetic forward observation of cell centers with occupancy occlusion."""
    def __init__(self, grid, pitch):
        self.grid = grid
        self.mask = np.zeros(grid.shape, bool)
        self.pitch = pitch
        self.points = (np.indices(grid.shape)[::-1].reshape(grid.ndim,-1).T + .5)*pitch

    def scan(self, pose):
        pos = np.array(pose[:self.grid.ndim])
        delta = self.points - pos
        dist2 = np.einsum('ij,ij->i',delta,delta)
        along = delta[:,0]*math.cos(pose[3])+delta[:,1]*math.sin(pose[3])
        near = dist2 <= SPEC['near_m']**2
        ids = np.flatnonzero(~self.mask.ravel() & (self.grid.ravel()!=-1) &
                             (near | ((dist2<=SPEC['range_m']**2) & (along>=0))))
        if not len(ids):
            return
        # Discrete rays, half-cell samples. The first occupied cell is visible.
        steps = math.ceil(2*SPEC['range_m']/self.pitch)
        for f in np.arange(1,steps)/steps:
            cells = ((pos+f*delta[ids])/self.pitch).astype(int)
            idx = np.ravel_multi_index(tuple(cells.T[::-1]), self.grid.shape)
            ids = ids[(idx==ids) | (self.grid.ravel()[idx]==0)]
            if not len(ids):
                return
        self.mask.ravel()[ids] = True

    def observed(self):
        return np.where(self.mask,self.grid,-1).astype(self.grid.dtype)


def audit(env, world, ref, m):
    a,b = m.source[:3],m.target[:3]
    kind = m.movement
    assert math.isclose(math.dist(a,b),m.length_m)
    assert math.isclose(math.dist(a[:2],b[:2]),m.horizontal_length_m)
    assert b[2]-a[2]==m.delta_z_m
    if isinstance(kind,HeadingMotion):
        assert not motion_verdict(env, MovementType.WALK, a,b)
        assert not _raster_reason(world,env.config.walk,a,b)
        assert not _motion_reason(HeadingGroundState(*m.source), HeadingGroundState(*m.target),
                                  kind,math.pi,min_turn=0)
        if kind == HeadingMotion.ROTATE:
            assert abs(math.remainder(m.target[3]-m.source[3]-m.turn_rad,math.tau))<1e-9
    elif kind == MovementType.FLY:
        assert not ref.check(a,b)
    else:
        if kind==MovementType.TAKEOFF:
            walk, fly, limits = a, b, env.config.takeoff
        else:
            assert kind==MovementType.LAND
            walk, fly, limits = b, a, env.config.land
        if limits.flight_half_height_m is None:
            assert not motion_verdict(env,kind,a,b)
        assert audit_vertical(env,world,walk,fly,env.config.walk,limits,ref)


def reference(m, k):
    # Separate scalar calculation for the generator's rectilinear/straight segments.
    a,b = m.source[:3],m.target[:3]
    h = math.hypot(b[0]-a[0], b[1]-a[1])
    dz = b[2]-a[2]
    up,down = max(dz,0),max(-dz,0)
    if m.movement == HeadingMotion.ROTATE:
        return k*abs(m.turn_rad)
    if m.movement == HeadingMotion.FORWARD:
        return max(0,math.hypot(h,dz)-down)+3.6800955107383198*up+0.4931611874530956*down
    shared = min(h,1.5*abs(dz))
    return (4.031114364130641*(h-shared)+5.198919461390942*up+4.021114364130641*down+
            3.3429331556028936*shared+3.3206293149596426*(m.movement==MovementType.TAKEOFF)+
            1.8958495755651545*(m.movement==MovementType.LAND))


def run(split, family, profile, k, *, diagnostics=False, attest_full=False, rotation_enabled=True,
        viewpoints=None, authorize_air=None, legacy_replay=False):
    auto=not legacy_replay and viewpoints is None
    env=next(e for e in environments(splits=(split,)) if e.name==family+'_'+split)
    truth=env.observed_world()
    grid=Sensor(truth.occupancy,truth.geometry.resolution_m)
    sky=Sensor(truth.airspace.occupancy,truth.airspace.geometry.resolution_m) if truth.airspace else None
    # Only the flight-required partition fixture grants synthetic air access.
    def permit(rev,weights):
        return set(weights) if legacy_replay and family=='flight_assisted' else set()
    s=Stack('trial',truth.frame_id or 'test',env.config,authorize_air if authorize_air is not None else permit,profile=profile,
            sensor_range=SPEC['range_m'] if auto else None,near_range=SPEC['near_m'],
            seed=SPEC['seed'],legacy_places=legacy_replay,rotation_cost_per_rad=k,rotation_enabled=rotation_enabled,
            completion_evidence=(lambda graph,version,obs: obs==published and all_free_seen()) if attest_full else None)
    # Frozen launch for each layout, shared across profiles. Clutter has
    # a protected entry lane at y=0.5 in the supplied fixture.
    y=env.queries[0].waypoints[0][1] if family=='clutter' else truth.geometry.rows*grid.pitch/2
    pose=ground_pose(HeadingGroundState(.625,y,0.,0.))
    assert not motion_verdict(env,MovementType.WALK,pose[:3],pose[:3])
    moves=turns=priced=hits=checks=published=reads=path_refs=0
    cost=yaw=0.
    initial=flights=transitions=attachment_checks=0
    checkpoint=None
    sensors=[grid]+([sky] if sky else [])
    if diagnostics:
        from collections import defaultdict
        samples=defaultdict(list)
        peaks=[]
        previous_ops={}
        confirmed_poses=set()
        confirmed_places=set()
        repeat_poses=repeat_places=turn_gain=turn_no_gain=0
        first_floor_full=first_full=None
        floor_free=truth.occupancy==0
        free_masks=[t.grid==0 for t in sensors]
        def all_free_seen():
            return all(t.mask[f].all() for t,f in zip(sensors,free_masks))
        def record_pose():
            nonlocal repeat_poses,repeat_places,first_floor_full,first_full
            repeat_poses+=int(pose in confirmed_poses)
            loc=(*pose[:3],pose[4])
            repeat_places+=int(loc in confirmed_places)
            confirmed_poses.add(pose);confirmed_places.add(loc)
            if first_floor_full is None and grid.mask[floor_free].all():
                first_floor_full=(moves,cost,turns)
            if first_full is None and all_free_seen():
                first_full=(moves,cost,turns)
        def sample_ops():
            nonlocal previous_ops,peaks
            if not hasattr(s._bridge,'metrics'):
                return
            now=s._bridge.metrics()
            for key,val in now.items():
                samples[key].append(val-previous_ops.get(key,0))
            previous_ops=now
            live=s._bridge.live_sizes()
            peaks=[max(a,b) for a,b in zip(peaks,live)] if peaks else live
    elif attest_full:
        raise ValueError('attestation requires diagnostic mode')
    def observe():
        nonlocal published,attachment_checks,priced,hits,checks,reads,world,ref,baseline
        air=replace(truth.airspace,occupancy=sky.observed()) if sky else None
        world=replace(truth,occupancy=grid.observed(),airspace=air,
                      elevation_m=np.where(grid.mask,truth.elevation_m,np.nan))
        ref=FlightReference(env,world,env.config.fly_clearance_m,
                            getattr(env.config.takeoff,"flight_half_height_m",None)) if sky else None
        published+=1
        n,h=s.observe(world,published,moves,confirmed_pose=pose if published==1 else None)
        priced+=n
        hits+=h
        work=s.generator._engine._last.work
        attachment_checks+=work.get('attachment_checks',0)
        checks+=work.get('ground_checks',0)+work.get('new_safety',0)
        reads+=len(s._allowed)
        baseline=[int(t.mask.sum()) for t in sensors]
        assert s._cost.revision==s.revision.number and s._weights.keys()==s.revision.edges.keys()
    world=ref=baseline=None
    def execute(m):
        nonlocal pose,moves,turns,cost,yaw,flights,transitions,checkpoint,turn_gain,turn_no_gain
        assert pose==m.source
        audit(env,world,ref,m)
        pose=m.target
        cost+=reference(m,k)
        moves+=1
        turns+=int(m.movement==HeadingMotion.ROTATE)
        yaw+=abs(m.turn_rad)
        flights+=int(m.movement==MovementType.FLY)
        transitions+=int(m.movement in (MovementType.TAKEOFF, MovementType.LAND))
        before=sum(int(t.mask.sum()) for t in sensors) if diagnostics else 0
        for sensor in sensors:
            sensor.scan(pose)
        if diagnostics:
            record_pose()
            if m.movement==HeadingMotion.ROTATE:
                gain=sum(int(t.mask.sum()) for t in sensors)>before
                turn_gain+=int(gain);turn_no_gain+=int(not gain)
        if moves==SPEC['checkpoint']:
            checkpoint=int((grid.mask & (truth.occupancy==0)).sum())
    for sensor in sensors:
        sensor.scan(pose)
    if diagnostics: record_pose()
    observe()
    initial=int((grid.mask & (truth.occupancy==0)).sum())
    node=next((i for i,q in s.revision.states.items() if q==pose),None)
    if node is not None:
        assert pose==s.revision.states[node]
        assert s.feedback(s.id,s.revision.number,1,0,node)
    status='BUDGET'
    while True:
        delta=[int(t.mask.sum())-n for t,n in zip(sensors,baseline)]
        if any(d>=SPEC['flush_fraction']*t.mask.size for d,t in zip(delta,sensors)):
            observe()
            delta=[0]*len(sensors)
        # Publish new evidence before the last decision, including at the cap.
        limit=moves>=SPEC['actions']
        if any(delta) and (limit or (attest_full and all_free_seen())):
            observe()
            delta=[0]*len(sensors)
        if auto and any(delta):
            assert s.scan(s.revision.number,s.revision.map_revision,s._seq,grid.observed(),sky.observed() if sky else None)
        if not auto and not legacy_replay and s._anchor_id is not None:
            rev=s.revision
            ids=viewpoints(rev,s._anchor_id,grid.observed(),sky.observed() if sky else None)
            assert s.update_targets(s.id,rev.number,rev.map_revision,s._seq,s._coverage+1,ids)
        d=s.next(budget_exhausted=limit)
        if diagnostics: sample_ops()
        if d['status']!='MOVE':
            if any(delta):
                observe()
                continue
            status=d['status']
            break
        c=d['command']
        r=s.revision
        source=node
        for e in c['movements']:
            a,b,_=r.edges[e['edge_id']]
            assert a==source and s._allowed[e['edge_id']]==e['edge_revision']
            source=b
            path_refs+=1
        first=c['movements'][0]
        m=s.resolve(s.id,c['execution_id'],**first)
        assert math.isclose(reference(m,k),s._weights[first['edge_id']][0],rel_tol=1e-12)
        execute(m)
        node=r.edges[first['edge_id']][1]
        assert s.feedback(s.id,r.number,moves+1,moves,node,c['execution_id'],**first,execution_status='SUCCEEDED')
    assert status!='COMPLETE' or (attest_full and all_free_seen())
    assert status in ('BUDGET','UNRESOLVED','NO_REACHABLE_TARGET','WAIT_GRAPH','COMPLETE')
    assert math.isclose(s._bridge.total(),cost,rel_tol=1e-12)
    free=truth.occupancy==0
    seen=int((grid.mask & free).sum())
    result=dict(split=split,family=family,profile=profile,k=k,status=status,initial_cells=initial,
                seen_free=seen,checkpoint_seen=seen if checkpoint is None else checkpoint,flights=flights,transitions=transitions,free=int(free.sum()),coverage=100*seen/int(free.sum()),
                observed_all=int(seen==free.sum()),moves=moves,turns=turns,radians=yaw,cost=cost,
                air_seen=int(sky.mask.sum()) if sky else 0,publications=published,checks=checks,attachment_checks=attachment_checks,
                priced=priced,hits=hits,arcs=reads,path_refs=path_refs,
                peak_KiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    if diagnostics:
        sample_ops()
        def quantiles(seq):
            x=sorted(seq)
            return [x[max(0,math.ceil(q*len(x))-1)] for q in (.5,.95,.99,1.)]
        result.update(first_floor_full=first_floor_full,first_full=first_full,
            unique_poses=len(confirmed_poses),unique_places=len(confirmed_places),repeat_poses=repeat_poses,
            repeat_places=repeat_places,turns_with_new_observations=turn_gain,turns_without_new_observations=turn_no_gain,
            planner_counts=previous_ops,planner_per_decision={k:quantiles(v) for k,v in samples.items()},
            planner_peak_live=peaks,air_free_seen=int((sky.mask & (sky.grid==0)).sum()) if sky else 0,
            air_free_total=int((sky.grid==0).sum()) if sky else 0,completion_test=attest_full)
    return result


if __name__=='__main__':
    print(json.dumps(run(*sys.argv[1:4],float(sys.argv[4]))))
