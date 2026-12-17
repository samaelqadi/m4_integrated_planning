"""Integration regressions using Mission 6 observations and actual native decisions."""
from dataclasses import replace
from scripts.benchmark_mission6 import replay
from integration.stack import Stack, cost_record
from integration.m4_costfunction import CostFunction, PythonKernel


def rejected(fn):
    try:
        fn()
    except ValueError:
        return
    raise AssertionError("expected rejection")


def check():
    hidden, base, changed, *_ = replay()
    world = base.observed_world()
    def allow(rev, weights):
        return set(weights)
    s = Stack('test', world.frame_id, base.config, allow, seed=43, rotation_enabled=True, legacy_places=True,rotation_cost_per_rad=0.5)
    assert s.next()['status'] == 'WAIT_GRAPH'
    s.observe(hidden.observed_world(), 0, 0)
    old = s.revision
    count, hits = s.observe(world, 1, 1)
    r = s.revision
    assert count == len(r.edges.keys()-old.edges.keys()) and hits > 0
    assert s.observe(world, 2, 2) == (0,0)
    assert s.revision.number == r.number
    rejected(lambda: s.observe(world, 2, 3))
    oracle = CostFunction(kernel=PythonKernel(), cache_capacity=0,rotation_cost_per_rad=0.5)
    raw = [dict(cost_record(i,m),source_id=a,target_id=b,validated_at_ns=1)
           for i,(a,b,m) in r.edges.items()]
    oracle.select_graph('test')
    result = oracle.process(dict(metadata=dict(graph_id='test',graph_version=r.number,
        timestamp_ns=1,coordinate_frame=world.frame_id,schema_version='1.0'),nodes=[],edges=raw))
    assert result['status']=='APPLY'
    assert {p['edge_id']:(p['weight'],p['cost_lower'],p['cost_upper']) for p in result['weights']}==s._weights
    assert not s.attest_complete(s.id,r.number)
    assert {m.movement.value for _,_,m in r.edges.values()} == {'FORWARD','ROTATE','TAKEOFF','LAND','FLY'}
    pos = next(a for a,b,m in r.edges.values() if m.movement.value=='ROTATE')
    assert s.feedback(s.id,r.number,1,3,pos)
    cmd = s.next()['command']
    ref = cmd['movements'][0]
    motion = s.resolve(s.id,cmd['execution_id'],**ref)
    assert motion.movement.value=='ROTATE' and motion.turn_rad and motion.source[:3]==motion.target[:3]
    assert s.next()['status']=='WAIT_EXECUTION'
    def report(seq, status, ticket=cmd['execution_id']):
        return s.feedback(s.id,r.number,seq,4,pos,ticket,**ref,execution_status=status)
    assert not report(2,'FAILED',99)
    assert report(2,'IN_PROGRESS') and not report(2,'FAILED')
    assert report(3,'FAILED') and not report(4,'SUCCEEDED')
    retry = s.next()['command']
    assert retry['movements'][0]!=ref
    rejected(lambda:s.observe(replace(world,airspace=None),3,5))
    assert s.next()['status']=='CANCEL'
    s.observe(world,4,6)
    assert s.next()['status']=='CANCEL'
    first=retry['movements'][0]
    rejected(lambda:s.resolve(s.id,retry['execution_id'],**first))
    assert s.feedback(s.id,r.number,4,7,pos,retry['execution_id'],**first,execution_status='CANCELLED')
    s.observe(changed.observed_world(),5,8)
    assert r.edges.keys()-s.revision.edges.keys()
    assert s._weights.keys()==s.revision.edges.keys()
    assert not (s._allowed.keys()-s.revision.edges.keys())
    assert all(s._allowed[i]==s.revision.number for i in s.revision.edges.keys()-r.edges.keys())
    print('PASS incremental, cache parity, rotation, feedback, failure, stale commands, removal, recovery')


def directed():
    from m4_planning_core.multimodal_heading import Revision, motion
    from m4_planning_core.graph import NodeMode, MovementType
    from types import SimpleNamespace
    env = replay()[0]
    world = env.observed_world()
    s = Stack("pad",world.frame_id,env.config,lambda r,w:{10} & w.keys(), legacy_places=True,rotation_cost_per_rad=0.5)
    ground = (0.,0.,0.,0.,NodeMode.WALK)
    air = (0.,0.,1.,0.,NodeMode.FLY)
    up = (1,2,motion(ground,air,MovementType.TAKEOFF))
    down = (2,1,motion(air,ground,MovementType.LAND))
    states = {1:ground,2:air}
    revisions = [Revision(1,1,states,{10:up,11:down}),Revision(2,2,states,{11:down}),
                 Revision(3,3,states,{10:up,11:down})]
    s.generator.update_heading = lambda world,map_revision,anchor=None: SimpleNamespace(revision=revisions[map_revision-1])
    s.observe(world,1,1)
    assert s._allowed == {10:1}
    assert s.feedback("pad",1,1,1,1)
    first = s.next()["command"]
    s.observe(world,2,2)
    assert s.next()["cancellation"]["execution_id"]==first["execution_id"]
    assert s.feedback("pad",2,2,2,1,first["execution_id"],10,1,"CANCELLED")
    assert s.next()["status"]=="NO_REACHABLE_TARGET"
    s.observe(world,3,3)
    cmd = s.next()["command"]
    assert cmd["movements"]==[dict(edge_id=10,edge_revision=3)]
    assert not s.feedback("pad",3,3,3,2,cmd["execution_id"],10,1,"SUCCEEDED")
    assert s.feedback("pad",3,3,3,2,cmd["execution_id"],10,3,"SUCCEEDED")
    assert s.next()["status"]=="UNRESOLVED"
    assert not s.attest_complete("pad",2)
    assert s.attest_complete("pad",3) and s.next()["status"]=="COMPLETE"
    print("PASS directed transition authorization, removal, cancellation, restoration, completion")


def temporary_exclusions():
    from integration._native import Bridge
    bridge = Bridge("test", "map")
    states = {1: (0., 0., 0., 0., "WALK"), 2: (1., 0., 0., 0., "WALK")}
    arcs = [(10, 1, 2, 1., 0, 1), (11, 1, 2, 2., 0, 1)]
    bridge.load(1, 1, states, arcs)
    assert bridge.feedback(1, 1, 1, 1, None, None, None, None)
    bridge.targets({2})
    for sequence, edge, outcome in ((2, 10, 5), (3, 11, 2)):
        command = bridge.next()["command"]
        assert command["movements"][0]["edge_id"] == edge
        assert bridge.feedback(1, sequence, sequence, 1, command["execution_id"], edge, 1, outcome)
    assert bridge.total() == 0.
    assert bridge.has_deferred() and bridge.next()["status"] == "NO_REACHABLE_TARGET"
    bridge.clear_deferred()
    assert not bridge.has_deferred()
    command = bridge.next()["command"]
    assert command["movements"][0]["edge_id"] == 10
    bridge.load(2, 4, states, [(10, 1, 2, 1., 0, 2)])
    assert bridge.feedback(1, 4, 4, 1, command["execution_id"], 10, 1, 5)
    assert not bridge.has_deferred()
    bridge.targets({2})
    assert bridge.next()["command"]["movements"][0] == {"edge_id": 10, "edge_revision": 2}
    print("PASS temporary exclusions, alternative route, durable failure, late deferral, changed edge")



if __name__=='__main__':
    directed()
    check()
    temporary_exclusions()
