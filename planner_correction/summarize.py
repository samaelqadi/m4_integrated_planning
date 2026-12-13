"""Summarize recorded results without rerunning or pooling unlike operation counts."""
import csv,json,math,random,statistics as st
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
R=ROOT/'planner_correction'/'results'
rows=[json.loads(p.read_text()) for p in sorted((R/'paired').glob('*.json'))]
assert len(rows)==48
original=list(csv.DictReader((ROOT/'held_out.csv').open()))
profiles=('F','I','A')
base={(r['family'],r['profile']):r for r in original}
enabled={(r['family'],r['profile']):r for r in rows if r['rotation']=='enabled'}
def write(name,records):
    if not records:return
    with (R/name).open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(records[0]),lineterminator='\n');writer.writeheader();writer.writerows(records)
def flatten(r):
    out={k:v for k,v in r.items() if k not in ('planner_counts','planner_per_decision','planner_peak_live','first_floor_full','first_full')}
    for name in ('first_floor_full','first_full'):
        for i,k in enumerate(('moves','cost','turns')):out[name+'_'+k]=r[name][i] if r[name] else ''
    out.update({f'planner_{k}':v for k,v in r['planner_counts'].items()})
    return out
write('paired_runs.csv',[flatten(r) for r in rows])
write('certificate_runs.csv',[flatten(json.loads(p.read_text())) for p in sorted((R/'certificate').glob('*.json'))])
summary=[]
for rotation in ('enabled','disabled'):
    for p in profiles:
        x=[r for r in rows if r['profile']==p and r['rotation']==rotation]
        mean=lambda k:st.mean(r[k] for r in x)
        summary.append(dict(profile=p,rotation=rotation,scenarios=len(x),mean_coverage=mean('coverage'),
            full_floors=sum(r['observed_all'] for r in x),full_floor_and_air=sum(r['first_full'] is not None for r in x),
            complete=sum(r['status']=='COMPLETE' for r in x),budget=sum(r['status']=='BUDGET' for r in x),wait_graph=sum(r['status']=='WAIT_GRAPH' for r in x),
            unreachable=sum(r['status']=='NO_REACHABLE_TARGET' for r in x),
            unresolved=sum(r['status']=='UNRESOLVED' for r in x),
            attachment_checks=sum(r['attachment_checks'] for r in x),
            moves=sum(r['moves'] for r in x),turns=sum(r['turns'] for r in x),turn_gain=sum(r['turns_with_new_observations'] for r in x),
            mean_cost=mean('cost'),mean_graph_checks=mean('checks'),mean_priced=mean('priced'),mean_cache_hits=mean('hits'),
            mean_arcs=mean('arcs'),mean_search_edge_inspections=st.mean(r['planner_counts']['search_edge_inspections'] for r in x),
            mean_scc_edge_inspections=st.mean(r['planner_counts']['scc_edges'] for r in x),mean_peak_RSS_MiB=mean('peak_KiB')/1024))
write('summary.csv',summary)
quantiles=lambda x:[sorted(x)[max(0,math.ceil(q*len(x))-1)] for q in (.5,.95,.99,1.)]
mission=[]
for rotation in ('enabled','disabled'):
    for p in profiles:
        x=[r for r in rows if r['profile']==p and r['rotation']==rotation]
        for k in x[0]['planner_counts']:
            mission.append(dict(profile=p,rotation=rotation,metric=k,**dict(zip(('median','p95','p99','max'),quantiles([r['planner_counts'][k] for r in x])))))
        for k in ('checks','priced','hits','arcs','path_refs','peak_KiB'):
            mission.append(dict(profile=p,rotation=rotation,metric=k,**dict(zip(('median','p95','p99','max'),quantiles([r[k] for r in x])))))
write('mission_quantiles.csv',mission)
# Paired empirical bootstrap intervals, descriptive for these eight fixed cases only.
rng=random.Random(433455 ^ 0x43a6e)
intervals=[]
for a,b in (('I','F'),('I','A'),('F','A')):
    common=sorted(k[0] for k in enabled if k[1]==a)
    for metric in ('coverage','checks','cost','turns','peak_KiB','search_edge_inspections'):
        def value(r):return r['planner_counts'][metric] if metric=='search_edge_inspections' else r[metric]
        dif=[value(enabled[f,a])-value(enabled[f,b]) for f in common]
        draws=sorted(st.mean(rng.choices(dif,k=len(dif))) for _ in range(10000))
        intervals.append(dict(pair=f'{a}-{b}',metric=metric,n=len(dif),mean_delta=st.mean(dif),lo=draws[249],hi=draws[9749]))
write('paired_intervals.csv',intervals)
first=[]
for f in sorted({k[0] for k in enabled}):
    for p in profiles:
        r=enabled[f,p];v=r['first_full'];first.append(dict(family=f,profile=p,old_coverage=base[f,p]['coverage'],new_coverage=r['coverage'],moves_to_full=v[0] if v else '',cost_to_full=v[1] if v else '',rotations_to_full=v[2] if v else ''))
write('first_full_comparison.csv',first)
print('Summarized 48 paired runs.')
