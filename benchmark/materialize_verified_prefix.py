"""Materialize a continuous audited prefix before the last new observation."""
import json,math,sys
from pathlib import Path

base=json.loads(Path(sys.argv[1]).read_text()); continuation=json.loads(Path(sys.argv[2]).read_text())
assert continuation['combined_dispatches'][:len(base['dispatches'])]==base['dispatches']
assert continuation['dispatches'][-1]['provider_outcome']=='SUCCEEDED'
assert continuation['steps'][-1]['local_kind']=='UPSTREAM_ROADMAP_RECOVERY' or continuation['outcome']=='NO_REACHABLE_TARGET'
assert all(not row[k] for row in (base,continuation) for k in ('unsafe_approvals','execution_collisions','execution_unverified','unauthorized_dispatches','duplicate_dispatches'))
# The last movement of the continuation was the explicitly requested
# observation waypoint. Retain every prior audited movement and publication,
# stopping before that known corner entry so a guarded departure can be tested.
last_move=max(i for i,s in enumerate(continuation['steps']) if s['local_kind']=='EXECUTE' or s.get('trajectory_source')=='requested_observation_waypoint')
assert continuation['steps'][last_move]['trajectory_source']=='requested_observation_waypoint'
kept=continuation['dispatches'][:-1]
assert kept and all(d['provider_outcome']=='SUCCEEDED' and not d['swept_oracle_failures'] for d in kept)
last=kept[-1]['executed_poses'][-1]
entry_revision=continuation['dispatches'][-1]['map_revision']
publication=next(p for p in reversed(continuation['observation_publications']) if p['map_revision']==entry_revision)
result=dict(continuation)
result.update(dispatches=base['dispatches']+kept,steps=base['steps']+continuation['steps'][:last_move],
              final_confirmed_pose=last,moves=base['moves']+len(kept),
              mission_v5_cost=math.fsum(d['executed_v5_cost'] for d in base['dispatches']+kept),
              observation_publications=base['observation_publications']+[p for p in continuation['observation_publications'] if p['map_revision']<=entry_revision],
              reused_verified_prefix_moves=0,reused_verified_prefix_v5_cost=0.,outcome='VERIFIED_PREFIX',
              mission_completion_seen_free_cells=base['mission_completion_seen_free_cells'],mission_completion_verified=False)
result.pop('combined_dispatches',None);result.pop('combined_moves',None);result.pop('combined_v5_cost',None)
assert result['observation_publications'][-1]==publication
assert result['moves']==len(result['dispatches'])
Path(sys.argv[3]).write_text(json.dumps(result,separators=(',',':')))
print('audited prefix moves',result['moves'],'confirmed pose',last,'observed cells',publication['observed_ground_cells'])
