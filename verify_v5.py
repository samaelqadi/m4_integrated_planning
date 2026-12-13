"""Independent V5 integration checks on directed, heading-dependent inputs."""
from types import SimpleNamespace
from math import pi
import json
from pathlib import Path
from hashlib import sha256
from zipfile import ZipFile
from check_stack import rejected
from integration.stack import Stack
from integration.m4_costfunction import WEIGHTS_TEXT
from m4_planning_core.mission1_environments import environments
from m4_planning_core.multimodal_heading import motion, Revision
from m4_planning_core.heading_lattice import HeadingMotion as H
from m4_planning_core.graph import NodeMode


def identity():
    with ZipFile('integration/V5_candidate.zip') as z:
        hashes = json.loads(z.read('RELEASE_MANIFEST.json'))['sha256']
        for name,digest in hashes.items():
            assert sha256(z.read(name)).hexdigest()==digest
        for f in ('M4Kernel.dfy','m4_costfunction.py','run_costfunction.py'):
            assert Path('integration',f).read_bytes()==z.read(f)
    assert WEIGHTS_TEXT==('1.0','3.6800955107383198','0.4931611874530956','4.031114364130641',
                          '5.198919461390942','4.021114364130641','3.3206293149596426',
                          '1.8958495755651545','3.3429331556028936')


def routes():
    env=next(environments(splits=('development',)))
    world=env.observed_world()
    origin=(1.,1.,0.,0.,NodeMode.WALK)
    south=(1.,1.,0.,-pi/2,NodeMode.WALK)
    onward=(1.,.99,0.,-pi/2,NodeMode.WALK)
    def revision(v,turn):
        edges = {1:(1,3,motion(origin,south,H.ROTATE,turn)),
            4:(3,4,motion(south,onward,H.FORWARD)),
            2:(1,2,motion(origin,east,H.FORWARD)),3:(3,1,motion(south,origin,H.ROTATE,pi/2))}
        if v==2:
            del edges[3]
        return Revision(v,v,states,edges)
    def build(k):
        s=Stack('check','map',env.config,None,legacy_places=True,rotation_cost_per_rad=k,rotation_enabled=True)
        s.generator.update_heading=lambda w,map_revision,anchor=None: SimpleNamespace(revision=revs[map_revision-1])
        return s
    for bad in (0,-1,None,float('nan'),float('inf')):
        rejected(lambda:build(bad))
    for k in (.05,.5,5.):
        east=(1.+2*k,1.,0.,0.,NodeMode.WALK)
        states={1:origin,2:east,3:south,4:onward}
        revs=[revision(1,-pi/2),revision(2,3*pi/2),revision(3,0.),revision(4,-pi/2)]
        s=build(k)
        assert s.observe(world,1,1)==(4,1)
        assert s._weights[1][0]==s._weights[3][0]==k*(pi/2) and s._weights[2][0]==east[0]-1.
        assert s.feedback('check',1,1,1,1)
        cmd=s.next()['command']
        ref=cmd['movements'][0]
        assert [e['edge_id'] for e in cmd['movements']]==[1,4]
        assert s.resolve('check',cmd['execution_id'],**ref).turn_rad==-pi/2
        rejected(lambda:s.resolve('check',True,**ref))
        assert s.observe(world,2,2)[0]==1
        assert s._weights[1][0]==k*(3*pi/2)
        assert s._allowed=={1:2,2:1,4:1}
        rejected(lambda:s.resolve('check',cmd['execution_id'],**ref))
        assert s.next()['status']=='CANCEL'
        assert s.feedback('check',2,2,2,1,cmd['execution_id'],1,1,'CANCELLED')
        # The longer directed turn makes the eastbound route cheaper.
        assert s.next()['command']['movements'][0]['edge_id']==2
        rejected(lambda:s.observe(world,3,3))
        assert s.next()['status']=='CANCEL' and not s._weights
        assert s.observe(world,4,4)==(4,1) and s._cost.revision==4
    print('PASS V5 source identity, coefficients, signed turns, direction, choice, price revision and recovery')


def resampling():
    from dataclasses import replace
    import numpy as np
    from m4_planning_core.incremental_multimodal import attach_ground
    from m4_planning_core.heading_validation import HeadingGroundState, HeadingGroundValidator
    env=next(environments(splits=('development',)))
    world=env.observed_world()
    pose=(.625,1.,0.,.25,NodeMode.WALK)
    target=(*pose[:3],0.,pose[4])
    graph=SimpleNamespace(config=env.config.walk,states={0:HeadingGroundState(*target)},outgoing={})
    states,links,_=attach_ground(world,graph,pose,True,.75)
    assert states==[pose,target] and links==[motion(pose,target,H.ROTATE,-.25)]
    blocked=replace(world,occupancy=np.full_like(world.occupancy,-1))
    assert attach_ground(blocked,graph,pose,True,.75)==((),(),0)
    states,links,_=attach_ground(world,graph,pose,False,.75)
    validator=HeadingGroundValidator(graph.config)
    assert states[0]==pose and links
    for m in links:
        assert m.movement==H.FORWARD and m.source[3]==m.target[3]==pose[3]
        assert validator.check_forward(world,HeadingGroundState(*m.source),HeadingGroundState(*m.target))
    # A wall outside the footprint leaves a valid isolated confirmed pose.
    edge=(.625,world.geometry.rows*world.geometry.resolution_m/2,0.,pi,NodeMode.WALK)
    states,links,_=attach_ground(world,graph,edge,False,.75)
    assert states[0]==edge and all(p[0]<=edge[0] for p in states)
    assert attach_ground(world,graph,states[-1],False,.75)[1]==[]
    print('PASS confirmed heading retention, validated directed turn and unknown rejection')


if __name__=='__main__':
    resampling()
    identity()
    routes()
