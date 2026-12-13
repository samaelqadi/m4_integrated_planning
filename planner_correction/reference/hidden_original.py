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
from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator, shortest_turn
from m4_planning_core.heading_lattice import connect_heading_poses, HeadingMotion
from m4_planning_core.multimodal_heading import ground_pose, motion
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
        assert not motion_verdict(env,kind,a,b)
        if kind==MovementType.TAKEOFF:
            assert audit_vertical(env,world,a,b,env.config.walk,env.config.takeoff,ref)
        else:
            assert kind==MovementType.LAND
            assert audit_vertical(env,world,b,a,env.config.walk,env.config.land,ref)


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


def approach(env, world, start, states):
    validator = HeadingGroundValidator(env.config.walk)
    targets = sorted((i for i,p in states.items() if p[4]=='WALK'),
                     key=lambda i:(math.dist(start[:3],states[i][:3]),abs(states[i][3]),i))
    for i in targets:
        if math.dist(start[:3],states[i][:3])>SPEC['approach_m']:
            break
        steps = connect_heading_poses(world,validator,HeadingGroundState(*start),
            HeadingGroundState(*states[i]),max_distance_m=SPEC['approach_m'])
        if steps is not None:
            return i,[motion(ground_pose(t.source),ground_pose(t.target),t.motion,
                      shortest_turn(t.source.yaw_rad,t.target.yaw_rad) if t.motion==HeadingMotion.ROTATE else 0.)
                      for t in steps]
    return None,[]


def run(split, family, profile, k):
    env=next(e for e in environments(splits=(split,)) if e.name==family+'_'+split)
    truth=env.observed_world()
    grid=Sensor(truth.occupancy,truth.geometry.resolution_m)
    sky=Sensor(truth.airspace.occupancy,truth.airspace.geometry.resolution_m) if truth.airspace else None
    # Only the flight-required partition fixture grants synthetic air access.
    def permit(rev,weights):
        return set(weights) if family=='flight_assisted' else set()
    s=Stack('trial',truth.frame_id or 'test',env.config,permit,profile=profile,
            seed=SPEC['seed'],rotation_cost_per_rad=k)
    # Frozen launch for each layout, shared across profiles. Clutter has
    # a protected entry lane at y=0.5 in the supplied fixture.
    y=env.queries[0].waypoints[0][1] if family=='clutter' else truth.geometry.rows*grid.pitch/2
    pose=ground_pose(HeadingGroundState(.625,y,0.,0.))
    assert not motion_verdict(env,MovementType.WALK,pose[:3],pose[:3])
    moves=turns=priced=hits=checks=published=reads=path_refs=0
    cost=yaw=0.
    initial=flights=transitions=0
    checkpoint=None
    sensors=[grid]+([sky] if sky else [])
    def observe():
        nonlocal published,priced,hits,checks,reads,world,ref,baseline
        air=replace(truth.airspace,occupancy=sky.observed()) if sky else None
        world=replace(truth,occupancy=grid.observed(),airspace=air,
                      elevation_m=np.where(grid.mask,truth.elevation_m,np.nan))
        ref=FlightReference(env,world,env.config.fly_clearance_m) if sky else None
        published+=1
        n,h=s.observe(world,published,moves)
        priced+=n
        hits+=h
        work=s.generator._engine._last.work
        checks+=work.get('ground_checks',0)+work.get('new_safety',0)
        reads+=len(s._allowed)
        baseline=[int(t.mask.sum()) for t in sensors]
        assert s._cost.revision==s.revision.number and s._weights.keys()==s.revision.edges.keys()
    world=ref=baseline=None
    def execute(m):
        nonlocal pose,moves,turns,cost,yaw,flights,transitions,checkpoint
        assert pose==m.source
        audit(env,world,ref,m)
        pose=m.target
        cost+=reference(m,k)
        moves+=1
        turns+=int(m.movement==HeadingMotion.ROTATE)
        yaw+=abs(m.turn_rad)
        flights+=int(m.movement==MovementType.FLY)
        transitions+=int(m.movement in (MovementType.TAKEOFF, MovementType.LAND))
        for sensor in sensors:
            sensor.scan(pose)
        if moves==SPEC['checkpoint']:
            checkpoint=int((grid.mask & (truth.occupancy==0)).sum())
    for sensor in sensors:
        sensor.scan(pose)
    observe()
    initial=int((grid.mask & (truth.occupancy==0)).sum())
    node,approach_steps=approach(env,world,pose,s.revision.states)
    for m in approach_steps:
        execute(m)
    if node is not None:
        assert pose==s.revision.states[node]
        assert s.feedback(s.id,s.revision.number,1,0,node)
    status='BUDGET'
    while moves<SPEC['actions']:
        delta=[int(t.mask.sum())-n for t,n in zip(sensors,baseline)]
        if any(d>=SPEC['flush_fraction']*t.mask.size for d,t in zip(delta,sensors)):
            observe()
            delta=[0]*len(sensors)
        d=s.next()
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
    assert status in ('BUDGET','UNRESOLVED','NO_REACHABLE_TARGET','WAIT_GRAPH')
    assert math.isclose(s._bridge.total()+sum(reference(m,k) for m in approach_steps),cost,rel_tol=1e-12)
    free=truth.occupancy==0
    seen=int((grid.mask & free).sum())
    return dict(split=split,family=family,profile=profile,k=k,status=status,initial_cells=initial,
                seen_free=seen,checkpoint_seen=seen if checkpoint is None else checkpoint,flights=flights,transitions=transitions,free=int(free.sum()),coverage=100*seen/int(free.sum()),
                observed_all=int(seen==free.sum()),moves=moves,turns=turns,radians=yaw,cost=cost,
                air_seen=int(sky.mask.sum()) if sky else 0,publications=published,checks=checks,
                priced=priced,hits=hits,arcs=reads,path_refs=path_refs,
                peak_KiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)


if __name__=='__main__':
    print(json.dumps(run(*sys.argv[1:4],float(sys.argv[4]))))
