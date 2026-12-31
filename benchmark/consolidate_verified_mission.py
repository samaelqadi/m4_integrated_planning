"""Consolidate two independently checked static mission traces for replay."""
import json,math,sys
from pathlib import Path

prior=json.loads(Path(sys.argv[1]).read_text()); suffix=json.loads(Path(sys.argv[2]).read_text())
assert suffix['combined_dispatches'][:len(prior['dispatches'])]==prior['dispatches']
for row in (prior,suffix):
    assert not any(row[k] for k in ('unsafe_approvals','execution_collisions','execution_unverified','unauthorized_dispatches','duplicate_dispatches','execution_pricing_failures'))
full=dict(suffix)
full['dispatches']=suffix['combined_dispatches']
full['steps']=prior['steps']+suffix['steps']
full['moves']=len(full['dispatches'])
full['mission_v5_cost']=math.fsum(d['executed_v5_cost'] for d in full['dispatches'])
full['reused_verified_prefix_moves']=0;full['reused_verified_prefix_v5_cost']=0.
full['global_replans']=prior['global_replans']+suffix['global_replans']
full.pop('combined_dispatches',None);full.pop('combined_moves',None);full.pop('combined_v5_cost',None)
Path(sys.argv[3]).write_text(json.dumps(full,separators=(',',':')))
print('verified dispatches',full['moves'],'observed',full['mission_completion_seen_free_cells'],'final pose',full['final_confirmed_pose'])
