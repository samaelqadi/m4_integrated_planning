"""Paired scenario replay; no clock measurements, no change to generator algorithms."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import json
import hidden


if __name__=='__main__':
    split,family,profile,rotation,completion=sys.argv[1:]
    assert rotation in ('enabled','disabled') and completion in ('natural','certificate')
    result=hidden.run(split,family,profile,hidden.SPEC['primary'],legacy_replay=True,diagnostics=True,rotation_enabled=rotation=='enabled',
                      attest_full=completion=='certificate')
    if rotation=='disabled':
        assert result['turns']==0
        if split=='held_out':
            assert result['moves']>0 and result['status']!='WAIT_GRAPH'
            if family=='flight_assisted' and profile=='I':
                assert result['flights']>0 and result['transitions']>=2
                if completion=='certificate': assert result['status']=='COMPLETE'
    if completion=='certificate':
        assert (result['status']=='COMPLETE') == (result['first_full'] is not None)
    result.update(rotation=rotation,completion=completion)
    print(json.dumps(result))
