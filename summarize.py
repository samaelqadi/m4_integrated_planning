"""Paired family bootstrap and Pareto sets for the frozen selection experiment."""
import csv
import itertools
import json
from pathlib import Path
import numpy as np

spec=json.loads(Path('manifest.json').read_text())
profiles=spec['profiles']
rng=np.random.default_rng(spec['seed'])
summary=[]
intervals=[]
for split in ('development','optimization','held_out'):
    rows=list(csv.DictReader(open(split+'.csv')))
    for k in sorted({float(r['k']) for r in rows}):
        group=[r for r in rows if float(r['k'])==k]
        assert len(group)==len(spec[split])*3
        data={}
        n=len(spec[split])
        indices=rng.integers(0,n,(spec['bootstrap_draws'],n))
        for p in profiles:
            cases=[r for r in group if r['profile']==p]
            assert [r['family'] for r in cases]==spec[split]
            x={key:np.array([float(r[key]) for r in cases]) for key in
               ('coverage','free','initial_cells','observed_all','checkpoint_seen','moves','turns','cost',
                'checks','priced','hits','arcs','path_refs','peak_KiB')}
            x['wait']=np.array([int(r['status']=='WAIT_GRAPH') for r in cases])
            x['misses']=x['priced']-x['hits']
            x['early_pct']=100*x['checkpoint_seen']/x['free']
            data[p]=x
        for key in ('initial_cells','free'):
            assert all(np.array_equal(x[key],data['F'][key]) for x in data.values())
        for a,b in itertools.combinations(profiles,2):
            for metric in ('coverage','early_pct','cost','checks','misses','peak_KiB'):
                diff=data[a][metric]-data[b][metric]
                lo,hi=np.quantile(diff[indices].mean(axis=1),[.025,.975])
                intervals.append(dict(split=split,k=k,pair=a+'-'+b,metric=metric,n=n,
                                      difference=diff.mean(),lower=lo,upper=hi))
        def vector(x):
            return np.array([-x['coverage'].mean(),-x['observed_all'].sum(),x['wait'].sum(),
                             x['cost'].mean(),x['checks'].sum(),x['misses'].sum(),x['arcs'].sum(),
                             x['path_refs'].sum(),x['peak_KiB'].max()])
        for p,x in data.items():
            v=vector(x)
            dominated=any((vector(y)<=v).all() and (vector(y)<v).any() for y in data.values())
            summary.append(dict(split=split,k=k,profile=p,n=n,mean_pct=-v[0],early_pct=x['early_pct'].mean(),
                          all_free=int(-v[1]),wait=int(v[2]),cost_mean=v[3],moves=int(x['moves'].sum()),
                          turns=int(x['turns'].sum()),checks=int(v[4]),misses=int(v[5]),arcs=int(v[6]),
                          path_refs=int(v[7]),max_KiB=int(v[8]),pareto=int(not dominated)))
for name,records in [('summary',summary),('intervals',intervals)]:
    with open(name+'.csv','w') as out:
        w=csv.DictWriter(out,fieldnames=records[0],lineterminator='\n')
        w.writeheader()
        w.writerows(records)
