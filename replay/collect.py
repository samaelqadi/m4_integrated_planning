import sys,json,pickle
from pathlib import Path
import hidden
from hidden import Stack,Sensor
family=sys.argv[1]
mode='disabled' if family=='flight_assisted' else 'enabled'
frames=[]; actions=[]; scans=[]
scan=Sensor.scan
def capture(self,p):
    scan(self,p)
    if self.grid.ndim==2: scans.append(self.observed().copy())
Sensor.scan=capture
observe=Stack.observe
def publish(self,w,*a,**kw):
    n,h=observe(self,w,*a,**kw)
    r=self.revision
    frames.append(dict(step=len(actions),rev=r.number,grid=w.occupancy.copy(),pitch=w.geometry.resolution_m,states=dict(r.states),edges=dict(r.edges),weights=dict(self._weights),allowed=dict(self._allowed),priced=n,hits=h))
    return n,h
Stack.observe=publish
choose=Stack.next
def plan(self,*a,**kw):
    d=choose(self,*a,**kw)
    if d['status']=='MOVE':
        ids=[x['edge_id'] for x in d['command']['movements']]
        r=self.revision
        actions.append((len(frames)-1,ids,r.edges[ids[0]][2],self._weights[ids[0]][0]))
    return d
Stack.next=plan
r=hidden.run('held_out',family,'I',.5,legacy_replay=True,diagnostics=True,attest_full=True,rotation_enabled=mode=='enabled')
base=json.loads(Path(f'planner_correction/results/paired/{family}.I.{mode}.json').read_text())
assert len(actions)==r['moves']==len(scans)-1
for k in ('status','moves','cost','turns','coverage','seen_free','free','flights','hits','priced','path_refs','transitions','air_free_seen','air_free_total','first_full'):
    assert json.loads(json.dumps(r[k]))==base[k],k
print(family,r['status'],r['moves'],r['cost'],[(x['step'],x['rev'],len(x['edges'])) for x in frames],flush=True)
with open('replay/data/'+family+'.pkl','wb') as f:pickle.dump((r,frames,actions,scans),f)
