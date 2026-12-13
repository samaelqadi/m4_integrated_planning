"""Recheck the paired ledgers without running a second simulation campaign."""
from itertools import product
from pathlib import Path
import json
from collections import Counter

root=Path(__file__).resolve().parents[1]
spec=json.loads((root/'manifest.json').read_text())
for campaign,split,modes in [('paired','held_out',['enabled','disabled']),('certificate','development',['enabled'])]:
    trials=[json.loads(p.read_text()) for p in (root/'planner_correction'/'results'/campaign).glob('*.json')]
    assert Counter((r['family'],r['profile'],r['rotation']) for r in trials)==Counter(product(spec[split],spec['profiles'],modes))
    for r in trials:
        assert r['split']==split and r['k']==spec['primary'] and r['completion_test']
        assert 0<r['moves']<=spec['actions'] and r['status']!='WAIT_GRAPH'
        assert r['path_refs']>=r['moves']
        full=r['seen_free']==r['free'] and r['air_free_seen']==r['air_free_total']
        assert (r['status']=='COMPLETE')==full
        if full:
            assert r['moves']==r['first_full'][0]
        if r['rotation']=='disabled':
            assert r['turns']==0
            if r['profile']=='I' and r['family']=='flight_assisted':
                assert full and r['flights']>0 and r['transitions']>=2
    print(campaign,len(trials),'trials',sum(r['moves'] for r in trials),'actions',dict(Counter(r['status'] for r in trials)))
