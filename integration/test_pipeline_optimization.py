"""Regression checks for counted pipeline optimizations."""
from collections import Counter
import math
import random
from types import SimpleNamespace

import pytest

from integration._native import Bridge
from local_planner.contracts import Box
from local_planner.geometry import _box_segment_hits, _remove_known_box, _swept_box_covered
from local_planner.map_evidence import MapEvidenceAdapter
from local_planner import algorithms


def reference_covered(a,b,body,regions,counters):
    sweep = Box(tuple(min(p,q)+lo for p,q,lo in zip(a,b,body.low)),
                tuple(max(p,q)+hi for p,q,hi in zip(a,b,body.high)))
    uncovered=[sweep]
    for region in regions:
        region=Box(tuple(math.nextafter(v,-math.inf) for v in region.low),
                   tuple(math.nextafter(v,math.inf) for v in region.high))
        if any(lo>=end or hi<=start for lo,hi,start,end in zip(region.low,region.high,sweep.low,sweep.high)):
            continue
        pieces=[remainder for piece in uncovered for remainder in _remove_known_box(piece,region)
                if _box_segment_hits(a,b,body,remainder,(0.,0.,0.))]
        if not pieces:
            return True
        if len(pieces)>256:
            return False
        uncovered=pieces
    return False


def test_swept_region_prefilter_keeps_exact_boundary_verdict():
    rng=random.Random(433455)
    body=Box((-.234,-.195,0),(.234,.195,.334))
    for trial in range(500):
        a=tuple(rng.uniform(-1.,1.) for _ in range(3))
        b=tuple(rng.uniform(-1.,1.) for _ in range(3))
        regions=[]
        for _ in range(rng.randrange(1,20)):
            lo=tuple(rng.uniform(-2.,2.) for _ in range(3))
            hi=tuple(v+rng.uniform(.01,2.5) for v in lo)
            regions.append(Box(lo,hi))
        if trial % 4 == 0:
            low=tuple(min(p,q)+v for p,q,v in zip(a,b,body.low))
            high=tuple(max(p,q)+v for p,q,v in zip(a,b,body.high))
            middle=(low[0]+high[0])/2
            regions.extend((Box(low,(math.nextafter(middle,-math.inf),*high[1:])),
                            Box((math.nextafter(middle,math.inf),*low[1:]),high)))
        assert _swept_box_covered(a,b,body,regions,{}) == reference_covered(a,b,body,regions,{})


def reference_rle(row,detection_rng,false_positive_rng,p,q,counters):
    states=[]
    for raw in row:
        value=int(raw)
        counters["evidence_cells_processed"]+=1
        if value>0 and detection_rng.random()>p:
            value=-1
            counters["evidence_missed_obstacles"]+=1
        elif value==0 and false_positive_rng.random()<q:
            value=1
            counters["evidence_false_positives"]+=1
        states.append(-1 if value<0 else 1 if value>0 else 0)
    runs={-1:[],1:[]}
    start=0
    while start<len(states):
        state=states[start]
        if state==0:
            start+=1
            continue
        end=start+1
        while end<len(states) and states[end]==state:
            end+=1
        runs[state].append((start,end))
        start=end
    return runs[-1],runs[1]


@pytest.mark.parametrize("p,q", [(1.,0.),(.72,.1),(0.,1.)])
def test_single_pass_rle_preserves_exact_rng_streams(p,q):
    rng=random.Random(433455)
    for trial in range(100):
        row=[rng.choice((-1,0,1)) for _ in range(rng.randrange(0,128))]
        da,fa=random.Random(trial),random.Random(trial+1)
        db,fb=random.Random(trial),random.Random(trial+1)
        c1,c2=Counter(),Counter()
        assert MapEvidenceAdapter._rle_row(row,detection_rng=da,false_positive_rng=fa,
            detection_probability=p,false_positive_probability=q,counters=c1)==reference_rle(row,db,fb,p,q,c2)
        assert c1==c2 and da.getstate()==db.getstate() and fa.getstate()==fb.getstate()


def test_directed_scc_reads_each_reachable_edge_once():
    states={i:(float(i),0.,0.,0.,"WALK") for i in range(5)}
    arcs=[(1,0,1,1.,0,1),(2,1,2,1.,0,1),(3,2,1,1.,0,1),
          (4,2,3,1.,0,1),(5,3,4,1.,0,1)]
    bridge=Bridge("one-scan","map")
    bridge.load(1,1,states,arcs)
    assert bridge.feedback(1,1,1,0,None,None,None,None)
    bridge.targets({1,4})
    assert bridge.next()["command"]["movements"][0]["edge_id"]==1
    if not hasattr(bridge,"metrics"):
        pytest.skip("requires counted native build")
    assert bridge.metrics()["scc_edges"]==len(arcs)


@pytest.mark.parametrize("dynamic", [False, True])
def test_primitive_sweep_reuse_keeps_time_sensitive_keys(dynamic, monkeypatch):
    from local_planner.contracts import GlobalEdgeTicket, Movement
    from scripts.compare_controlled_packages import make_case

    case=make_case("mixed_walk" if dynamic else "static_walk", 92, "package_development_v1")
    evidence=case.observe(case.start,0,map_revision=1,obstacle_revision=1,localization_revision=1)
    capability=case.capabilities(True)
    ticket=GlobalEdgeTicket(case.case_id,"map",1,1,1,10,1,1,2,
                            Movement.FORWARD,case.start,case.targets[0])
    request=SimpleNamespace(ticket=ticket,evidence=evidence,confirmed_pose=case.start)
    calls=[]
    original=algorithms.segment_evidence_safe

    def checked(a,b,duration,observation,caps,counters,*,start_s=0.,sweep_reuse=None):
        calls.append((a,b,duration,start_s))
        return original(a,b,duration,observation,caps,counters,start_s=start_s,sweep_reuse=sweep_reuse)

    monkeypatch.setattr(algorithms,"segment_evidence_safe",checked)
    counters={}
    algorithms.motion_primitive_paths(request,capability,counters)
    assert calls
    if dynamic:
        assert len(calls)==len(set(calls))
    else:
        assert len(calls)==len({(a,b) for a,b,_,_ in calls})
        assert counters["primitive_sweep_cache_hits"]>0
