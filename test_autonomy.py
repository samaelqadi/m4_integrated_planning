import numpy as np
from integration.exploration import candidates
from hidden import run
states={1:(1.5,1.5,0.,0.,'WALK'),2:(1.5,1.5,0.,3.14159265,'WALK')}
g=np.zeros((3,5),int)
g[:,4]=-1
layers=[(g,(0.,0.),1.)]
assert candidates(states,set(),layers,4,0)=={1}
assert not candidates(states,{states[1]},layers,4,0)
g[:,3]=1
assert not candidates(states,set(),layers,4,0)
g[:]=0
assert not candidates(states,set(),layers,4,0)
for proof in (False,True):
    r=run('development','open_room','I',.5,diagnostics=True,attest_full=proof)
    assert r['coverage']==100 and r['moves']<85 and r['status']==('COMPLETE' if proof else 'UNRESOLVED')
    print('PASS autonomous room',proof,r['status'],r['moves'],r['turns'],r['cost'])
