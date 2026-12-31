"""Independently replay a previously audited static mission and resume discovery."""
import json
from pathlib import Path
import sys
from unittest.mock import patch

study=Path(sys.argv[1]).resolve()
sys.path.append(str(study))
import local_planner
local_planner.__path__.append(str(study/'local_planner'))
import run_complex
from scripts import integrated_mission_smoke as smoke

prefix=json.loads(Path(sys.argv[2]).read_text())
checkpoint_path=Path(sys.argv[3]).with_suffix('.checkpoint.jsonl')
checkpoint_path.touch(exist_ok=False)
def checkpoint(record):
    with checkpoint_path.open('a',encoding='utf-8') as stream:
        stream.write(json.dumps(record,separators=(',',':'))+'\n')
run_complex.BUDGET=None
original=smoke.run_full_mission
original_next=smoke.Stack.next
original_observe=smoke.Stack.observe
next_calls=0
last_count=-1

def counted_observe(self,world,*args,**kwargs):
    global last_count
    result=original_observe(self,world,*args,**kwargs)
    known=int((world.occupancy>=0).sum())
    if known>last_count:
        print('observed cells',known,'map revision',self.revision.map_revision,flush=True)
        last_count=known
    return result

def counted_next(self,*args,**kwargs):
    global next_calls
    result=original_next(self,*args,**kwargs)
    next_calls+=1
    status=result.get('status','')
    if next_calls%25==0 or status in ('NO_REACHABLE_TARGET','UNRESOLVED','COMPLETE'):
        print('planner decisions',next_calls,'map revision',self.revision.map_revision,
              'graph',self.id,'status',status,flush=True)
    return result

def continuation(*args,**kwargs):
    kwargs.update(scan_traversed_path=True,edge_observation_targets=True,roadmap_recovery=True,
                  roadmap_recovery_limit=10,resume_record=prefix,resume_audited_dispatches=True,
                  local_observation_recovery=True,checkpoint_callback=checkpoint)
    return original(*args,**kwargs)

with patch.object(smoke,'run_full_mission',continuation),patch.object(smoke.Stack,'next',counted_next),patch.object(smoke.Stack,'observe',counted_observe):
    result=run_complex.execute(prefix['family'],prefix['scenario_index'],True,'motion_primitive_search')
result['previous_record']=str(Path(sys.argv[2]))
result['combined_dispatches']=prefix['dispatches']+result['dispatches']
result['combined_moves']=prefix['moves']+result['moves']
result['combined_v5_cost']=prefix['mission_v5_cost']+result['mission_v5_cost']
with Path(sys.argv[3]).open('x',encoding='utf-8') as stream:
    json.dump(result,stream,separators=(',',':'))
print(result['outcome'],result['combined_moves'],result['mission_completion_seen_free_cells'],result['mission_completion_required_free_cells'],flush=True)
