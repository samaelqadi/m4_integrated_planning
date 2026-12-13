"""Permanent regression: proof independent of heading count; no proof means no completion."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from types import SimpleNamespace
from integration.stack import Stack
from m4_planning_core.mission1_environments import environments
from m4_planning_core.multimodal_heading import motion, Revision
from m4_planning_core.heading_lattice import HeadingMotion as H
from m4_planning_core.graph import NodeMode


def check():
    env=next(environments(splits=('development',)))
    world=env.observed_world()
    a=(1.,1.,0.,0.,NodeMode.WALK); h=(*a[:3],1.,a[4]); b=(2.,1.,0.,0.,a[4])
    states={1:a,2:h,3:b}
    edges={1:(1,2,motion(a,h,H.ROTATE,1.)),2:(2,1,motion(h,a,H.ROTATE,-1.)),
           3:(1,3,motion(a,b,H.FORWARD)),4:(3,1,motion(b,a,H.FORWARD))}
    s=Stack('certificate',world.frame_id or 'map',env.config,None,legacy_places=True,rotation_cost_per_rad=.5)
    # Same graph revision and same immutable containers: observed-map revision changed.
    s.generator.update_heading=lambda w,map_revision,anchor=None: SimpleNamespace(revision=Revision(1,map_revision,states,edges))
    s.observe(world,1,1)
    assert not s.attest_complete(s.id,1)
    assert s.feedback(s.id,1,1,1,1)
    assert not s.attest_complete(s.id,0)
    assert s.attest_complete(s.id,1) and s.next()['status']=='COMPLETE'
    assert s._bridge.remaining()==2
    s.observe(world,2,2)
    cmd=s.next()['command']; assert cmd['movements'][0]['edge_id']==3
    assert not s.attest_complete(s.id,1)
    assert s.feedback(s.id,1,2,2,3,cmd['execution_id'],3,1,'SUCCEEDED')
    assert s._bridge.remaining()==1
    assert s.attest_complete(s.id,1) and s.next()['status']=='COMPLETE'
    print('PASS trusted completion with deferred headings, stale proof invalidation, pending guard')

def rotation_free_integration():
    # Independent supplied graph, with a valid confirmed anchor and no ROTATE
    # edges. This tests the integration boundary, not the production generator.
    from m4_planning_core.graph import MovementType
    env=next(environments(splits=('development',)))
    world=env.observed_world()
    a=(1.,1.,0.,0.,NodeMode.WALK); b=(2.,1.,0.,0.,NodeMode.WALK)
    c=(2.,1.,1.,0.,NodeMode.FLY); d=(3.,1.,1.,0.,NodeMode.FLY)
    e=(3.,1.,0.,0.,NodeMode.WALK)
    states={i:p for i,p in enumerate((a,b,c,d,e),1)}
    kinds=(H.FORWARD,MovementType.TAKEOFF,MovementType.FLY,MovementType.LAND)
    edges={i:(i,i+1,motion(states[i],states[i+1],kind)) for i,kind in enumerate(kinds,1)}
    for profile in ('F','I','A'):
        s=Stack('no-rotation-'+profile,world.frame_id or 'map',env.config,lambda r,w:set(w),
                profile=profile,legacy_places=True,rotation_cost_per_rad=.5)
        s.generator.update_heading=lambda w,map_revision,anchor=None: SimpleNamespace(revision=Revision(1,map_revision,states,edges))
        s.observe(world,1,1)
        assert s.feedback(s.id,1,1,1,1)
        for i,kind in enumerate(kinds,1):
            cmd=s.next()['command']; ref=cmd['movements'][0]
            assert ref['edge_id']==i and s.resolve(s.id,cmd['execution_id'],**ref).movement==kind
            assert s.feedback(s.id,1,i+1,i+1,i+1,cmd['execution_id'],**ref,execution_status='SUCCEEDED')
        assert s.next()['status']=='UNRESOLVED'
        assert s.attest_complete(s.id,1) and s.next()['status']=='COMPLETE'
    print('PASS F/I/A anchored rotation-free crawl/takeoff/fly/land interface fixtures')

def termination():
    env=next(environments(splits=('development',)))
    world=env.observed_world()
    a=(1.,1.,0.,0.,NodeMode.WALK)
    h=(*a[:3],1.,a[4])
    states={1:a,2:h}
    edges={7:(1,2,motion(a,h,H.ROTATE,1.))}
    calls=[]
    def proof(g,v,obs):
        calls.append((g,v,obs))
        return obs==2
    s=Stack('end',world.frame_id or 'map',env.config,None,legacy_places=True,rotation_cost_per_rad=.5,
            rotation_enabled=True,completion_evidence=proof)
    s.generator.update_heading=lambda w,map_revision,anchor=None: SimpleNamespace(revision=Revision(1,map_revision,states,edges))
    s.observe(world,1,0)
    assert s.next()['status']=='WAIT_GRAPH' and not calls
    assert s.feedback('end',1,1,0,1)
    assert s.next()['status']==s.next()['status']=='UNRESOLVED'
    assert s.next(budget_exhausted=True)['status']=='BUDGET'
    assert calls==[('end',1,1)]
    s.observe(world,2,1)
    assert s.next(budget_exhausted=True)['status']=='COMPLETE'
    s.observe(world,3,2)
    assert s.next()['status']=='UNRESOLVED' and len(calls)==3
    print('PASS no heading sweep, missing anchor, independent proof at cap, no-op proof expiry')


def launch():
    from dataclasses import replace
    import numpy as np
    env=next(environments(splits=('development',)))
    world=env.observed_world()
    pose=(.625,1.,0.,.21,NodeMode.WALK)
    for p in ('F','I','A'):
        s=Stack(p,world.frame_id or 'map',env.config,None,profile=p,seed=433455,legacy_places=True,rotation_cost_per_rad=.5)
        s.observe(world,1,0,confirmed_pose=pose)
        rev=s.revision
        assert not any(m.movement==H.ROTATE for _,_,m in rev.edges.values())
        anchor=next(i for i,q in rev.states.items() if q==pose)
        assert s.next()['status']=='WAIT_GRAPH'
        assert s.feedback(p,rev.number,1,0,anchor)
        assert s.next(budget_exhausted=True)['status']=='BUDGET'
        c=s.next()['command']
        ref=c['movements'][0]
        m=s.resolve(p,c['execution_id'],**ref)
        assert m.source==pose and m.movement==H.FORWARD and m.target[3]==pose[3]
        assert s.next(budget_exhausted=True)['status']=='WAIT_EXECUTION'
        assert s.feedback(p,rev.number,2,1,anchor,c['execution_id'],**ref,execution_status='FAILED')
        assert s.next()['status']=='NO_REACHABLE_TARGET'
        changed=world.occupancy.copy()
        changed[-1,-1]=-1
        s.observe(replace(world,occupancy=changed),2,2)
        assert s.revision.states[anchor]==pose and s.next()['status']=='NO_REACHABLE_TARGET'
        s.observe(replace(world,occupancy=np.full_like(changed,-1)),3,3)
        assert anchor not in s.revision.states and s.next()['status']=='WAIT_GRAPH'
    print('PASS F/I/A exact off-grid no-turn launch, failure suppression, remap and unknown withdrawal')


if __name__=='__main__':
    check()
    rotation_free_integration()
    termination()
    launch()

    # In the archived I replay, scan 85 completed the room on the final action.
    import hidden
    cap=hidden.SPEC['actions']
    try:
        hidden.SPEC['actions']=85
        r=hidden.run('development','open_room','I',.5,legacy_replay=True,diagnostics=True,attest_full=True)
        assert r['status']=='COMPLETE' and r['first_full'][0]==r['moves']==85
        print('PASS last-action completion beats budget')
    finally:
        hidden.SPEC['actions']=cap
