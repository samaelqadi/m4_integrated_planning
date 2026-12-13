from types import SimpleNamespace
from integration.stack import Stack
import numpy as np
class Bridge:
    def clear_complete(self): pass
s=SimpleNamespace(_ready=True,_range=1.,_pending=None,revision=SimpleNamespace(number=1,map_revision=1),_seq=1,_floor=np.zeros((1,1)),_sky=None,_bridge=Bridge())
for bad in (True,1.,False):
    assert not Stack.scan(s,bad,1,1,s._floor)
    assert not Stack.scan(s,1,bad,1,s._floor)
    assert not Stack.scan(s,1,1,bad,s._floor)
assert Stack.scan(s,1,1,1,s._floor)
print('PASS exact scan identity types')
