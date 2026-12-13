"""Compare same V5 API on identical frozen revisions, separate from robot execution."""
import csv
import sys
import tracemalloc
from scripts.benchmark_mission6 import replay
from integration.stack import Stack, PROFILE
from integration.m4_costfunction import CostFunction
from hidden import reference, SPEC
from math import isclose


def measure():
    frames = replay()
    frame = frames[0].observed_world().frame_id
    def make():
        return Stack('delta',frame,frames[0].config,None,seed=SPEC['seed'],rotation_enabled=True,
                     rotation_cost_per_rad=SPEC['primary'])
    full, delta = make(),make()
    output=csv.writer(sys.stdout,lineterminator='\n')
    output.writerow(['profile','frame','mode','current_edges','submitted','hits','canonical_bytes',
                     'transient_python_peak_bytes','active_cost_rows','removed'])
    for index, env in enumerate(frames):
        rev=delta.generator.update_heading(env.observed_world(),map_revision=index).revision
        for name,s in [('full',full),('incremental',delta)]:
            old=s.revision
            removed=len(old.edges.keys()-rev.edges.keys()) if old else 0
            if name=='full':
                s._cost=CostFunction(**s._pricing)
                s._cost.select_graph(s.id)
                s._weights.clear()
                s._ready=False
            tracemalloc.start()
            skip=s._ready and old.number==rev.number
            n,hits=(0,0) if skip else s._price(rev,index)
            peak=tracemalloc.get_traced_memory()[1]
            tracemalloc.stop()
            output.writerow([PROFILE,index,name,len(rev.edges),n,hits,0 if skip else len(s._cost.last_batch),
                             peak,len(s._weights),removed])
            s._ready=True
            s.revision=rev
        assert full._weights==delta._weights and rev.edges.keys()==delta._weights.keys()
        for i,(a,b,m) in rev.edges.items():
            assert m.source==rev.states[a] and m.target==rev.states[b]
            assert isclose(reference(m,SPEC['primary']),delta._weights[i][0],rel_tol=1e-12)


if __name__=='__main__':
    measure()
