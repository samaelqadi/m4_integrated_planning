"""Isolated profile comparison on the existing flight-required replay."""
import csv
import math
import resource
import sys
from collections import defaultdict, Counter
from scripts.benchmark_mission6 import replay, fixtures
from integration import stack


def run(profile, seed, case=None):
    stack.PROFILE = profile  # separate validation process, no live switching
    frames = (fixtures()[case],)*2 if case else replay()
    start = frames[1].queries[0 if case else 1].waypoints[0]
    # Test-only feasibility oracle: exercise all supplied graph transitions.
    s = stack.Stack('fixture', frames[0].observed_world().frame_id or "fixture", frames[0].config,
                    lambda rev, w: set(w), seed=seed)
    priced = hits = checks = removed = 0
    for n, frame in enumerate(frames):
        old = s.revision
        count, h = s.observe(frame.observed_world(), n, n)
        priced += count
        hits += h
        work = s.generator._engine._last.work
        checks += work.get('ground_checks', 0) + work.get('new_safety', 0)
        if old:
            removed += len(old.edges.keys() - s.revision.edges.keys())
        assert s._weights.keys() == s.revision.edges.keys()
        if n == len(frames)-1:
            assert count == 0 and s.revision.edges is old.edges
    r = s.revision
    adj = defaultdict(list)
    for a,b,m in r.edges.values():
        adj[a].append(b)
    pos = min((i for i,p in r.states.items() if p[4]=='WALK'),
              key=lambda i:(math.dist(start,r.states[i][:3]),abs(r.states[i][3]),i))
    reached = {pos}
    queue = [pos]
    for i in queue:
        for j in adj[i]:
            if j not in reached:
                reached.add(j)
                queue.append(j)
    seen = {pos}
    assert s.feedback(s.id,r.number,1,0,pos)
    counts = Counter()
    cost = 0.
    moves = 0
    while True:
        d = s.next()
        if d['status'] != 'MOVE':
            break
        c = d['command']
        path = c['movements']
        node = pos
        for ref in path:
            a,b,m = r.edges[ref['edge_id']]
            assert a == node and s._allowed[ref['edge_id']] == ref['edge_revision']
            node = b
        assert node not in seen
        ref = path[0]
        m = s.resolve(s.id,c['execution_id'],**ref)
        assert m.source == r.states[pos]
        counts[m.movement.value] += 1
        moves += 1
        cost += s._weights[ref['edge_id']][0]
        pos = r.edges[ref['edge_id']][1]
        assert s.feedback(s.id,r.number,moves+1,moves,pos,c['execution_id'],**ref,execution_status='SUCCEEDED')
        seen.add(pos)
        assert moves <= len(reached)**2
    assert d['status'] in ('UNRESOLVED','NO_REACHABLE_TARGET')
    assert seen <= reached and s._bridge.total() == cost
    xyz = {r.states[i][:3] for i in seen}
    csv.writer(sys.stdout).writerow([profile,seed,len(r.states),len(r.edges),len(reached),len(seen),
        len(xyz),moves,round(cost,6),counts['ROTATE'],counts['TAKEOFF'],counts['LAND'],checks,
        priced,hits,removed,resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,d['status']])

if __name__=='__main__':
    run(sys.argv[1],int(sys.argv[2]), *sys.argv[3:])
