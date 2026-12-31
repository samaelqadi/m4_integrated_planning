"""Retain actual verified dispatches from a safely stopped recovery trial."""
import json,math,sys
from pathlib import Path
prior=json.loads(Path(sys.argv[1]).read_text()); checkpoints=[json.loads(line) for line in Path(sys.argv[2]).read_text().splitlines()]
assert checkpoints and all(not x[k] for x in checkpoints for k in ('unsafe_approvals','execution_collisions','execution_unverified'))
full=dict(prior);full['dispatches']=prior['dispatches']+[x['dispatch'] for x in checkpoints]
full['steps']=prior['steps']+[x['step'] for x in checkpoints];full['moves']=len(full['dispatches'])
full['observation_publications']=prior['observation_publications']+[x['publication'] for x in checkpoints]
full['mission_v5_cost']=math.fsum(d['executed_v5_cost'] for d in full['dispatches']);full['final_confirmed_pose']=checkpoints[-1]['confirmed_pose']
full['reused_verified_prefix_moves']=0;full['reused_verified_prefix_v5_cost']=0.
full['outcome']='VERIFIED_PREFIX';full['mission_completion_verified']=False
Path(sys.argv[3]).write_text(json.dumps(full,separators=(',',':')))
print(full['moves'],full['final_confirmed_pose'],full['observation_publications'][-1]['observed_ground_cells'])
