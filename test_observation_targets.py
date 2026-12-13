from types import SimpleNamespace
from integration.stack import Stack
from m4_planning_core.mission1_environments import environments
from m4_planning_core.multimodal_heading import motion,Revision
from m4_planning_core.heading_lattice import HeadingMotion as H
from m4_planning_core.graph import NodeMode,MovementType as M
from check_stack import rejected

env=next(environments(splits=('development',)))
world=env.observed_world()
a=(1.,1.,0.,0.,NodeMode.WALK)
states={1:a,2:(2.,*a[1:]),3:(3.,*a[1:]),4:(*a[:3],1.,a[4]),5:(1.,1.,1.,0.,NodeMode.FLY)}
edges={}
for i,u,v,k,t in [(10,1,2,H.FORWARD,0.),(11,2,1,H.FORWARD,0.),(12,1,3,H.FORWARD,0.),
                  (13,1,4,H.ROTATE,1.),(14,4,1,H.ROTATE,-1.),(15,1,5,M.TAKEOFF,0.)]:
    edges[i]=(u,v,motion(states[u],states[v],k,t))
s=Stack('g','map',env.config,lambda r,w:{15},rotation_enabled=True,rotation_cost_per_rad=.5)
s.generator.update_heading=lambda w,map_revision,anchor:SimpleNamespace(revision=Revision(1,map_revision,states,edges))
s.observe(world,1,1)
assert s.feedback('g',1,1,1,1)
def targets(n,ids):return s.update_targets('g',1,s.revision.map_revision,s._seq,n,ids)
def dispatch(edge):
    c=s.next()['command']
    assert c['movements'][0]['edge_id']==edge
    return c
def ack(c,node,status='SUCCEEDED'):
    assert s.feedback('g',1,s._seq+1,2,node,c['execution_id'],**c['movements'][0],execution_status=status)
assert s.next()['status']=='UNRESOLVED'
assert targets(1,[3])
c=dispatch(12)
assert not targets(1,[2])
assert targets(2,[])
rejected(lambda:s.resolve('g',c['execution_id'],**c['movements'][0]))
assert s.next()['status']=='CANCEL'
ack(c,1,'CANCELLED')
assert targets(3,[4])
ack(dispatch(13),4)
assert s.next()['status']=='UNRESOLVED'
assert targets(4,[1])
ack(dispatch(14),1)
assert targets(5,[])
assert s.next()['status']=='UNRESOLVED'
assert targets(6,[3])
s.observe(world,2,2)
assert not s.update_targets('g',1,1,s._seq,7,[3])
assert s.next()['status']=='UNRESOLVED'
assert targets(7,[1])
assert s.next()['status']=='UNRESOLVED'
assert targets(8,[2,3])
ack(dispatch(10),2)
assert targets(9,[3])
assert [e['edge_id'] for e in s.next()['command']['movements']]==[11,12]
print('PASS filtered endpoints, flight transit eligibility, heading, revisit, cancellation, stale input, trap and transit')

# Real generator and V5 smoke test. A controlled provider withdraws all
# remaining viewpoints after one motion. It does not assert room coverage.
from hidden import run
def one_goal(rev,node,grid,air):
    if not one_goal.sent:
        one_goal.sent=True
        return [next(b for a,b,m in rev.edges.values() if a==node and m.movement==H.FORWARD)]
    return []
for profile in 'FIA':
    one_goal.sent=False
    result=run('development','open_room',profile,.5,rotation_enabled=False,viewpoints=one_goal)
    assert result['moves']==1 and result['status']=='UNRESOLVED'
print('PASS F/I/A integrated withdrawal after one confirmed movement')
