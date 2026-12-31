# Final Local Planner optimization pass

The retained primary is Motion Primitives A* with Global Planner fallback.
This pass changes only three Local Planner modules and adds a regression test.
The actual upstream Graph Generation `final-graph` revision is
`b3bbca0a60b63ae4ad99be7549bc63ef89587c34`. Tuned Profile I, V5, Weighted Graph,
Global Planner, and movement tickets are unchanged. The upstream-only ZIP
shared with the graph team is unchanged.

The change avoids redundant direct-static-blockage probes on already accepted
paths, reduces temporary coordinate objects during exact bounds calculations,
validates Box coordinates with the same finite-value and ordering conditions,
and updates obstacle counters after the same sequence of checks. The original
collision predicates, uncertainty margins and search limits are retained.
Worst-case time and space Big-O are unchanged.

## Performance and regression evidence

| Measured laptop cycles | Previous optimization | Final optimization | Reduction |
|---|---:|---:|---:|
| Median planning decision | 647,931,663 | 555,000,565 | 14.3% |
| P95 planning decision | 2,484,485,542 | 2,204,113,507 | 11.3% |
| Highest sampled decision | 2,890,870,221 | 2,510,032,109 | 13.2% |
| Median completed local-ticket simulation | 583,213,072 | 228,090,565 | 60.9% |

The 64 paired decisions used ABBA order and actual Windows process-cycle
measurements. The separate 48 paired local-ticket missions were run sequentially;
their process cycles include the oracle, V5 and simulated execution, so the
larger reduction is workload and measurement-order specific. The decision
configuration-level median cycle reduction was 13.8%, with a clustered
bootstrap 95% interval of 11.0–17.5%. No computational timers were used.
The comparison found identical planning decisions, trajectories, V5 quotes,
operation counters and completed mission outcomes. Both versions completed
32/48, recovered four faults, and had zero unsafe approvals, simulated
collisions or unverified executions. Eight isolated allocation probes had a
slightly lower median and maximum Python memory peak. Integrated process and
traced-memory peaks varied slightly between runs and are retained separately
in the summary rather than treated as an exact allocation invariant.

184 Local Planner tests and three targeted integrated sweep tests passed.
An independent comparison matched 2,400 complete swept-volume checks and
20,000 exact distance values. Locked sets were untouched.

## Integrated incremental mission results

Eight paired development missions exercised actual tuned Profile I graph
updates and V5-priced native routing. All dispatches, trajectories, movement
costs, operation counts, coverage, and outcomes matched between versions.
The open-bank control completed both takeoff and landing on an incremental
map with 6,480/6,480 observed free cells. The separate randomized `gap_on-152`
mission and the partial-feedback straight mission also completed. All eight
had zero unsafe approvals, simulated collisions or unverified executions.
The other five retained their previous unresolved outcomes: three complex
maps reached the 224-decision diagnostic limit, and fixed-heading clutter
and gap-off had no reachable target. These tests preserve the mission stop
condition. The original index-4 clutter and obstructed flight blockers
remain open as documented in the previous Profile I report. No Graph
Generation source or capability model was edited to make these tests pass.

## Sampling package decision

Five packages ran 24 matched local missions each, across controlled mixed
scenes and incremental observations. A* and its deterministic-first and
primitive-first deterministic sampling alternatives completed the same 12
cases. Deterministic-first used less computation, but added 35.60 total V5
units over shared completions and increased cost on five cases. Adding
sampling after A* added geometry work without improving completion; both
continuous-sampling portfolios completed one fewer case. The existing A*
primary and global fallback therefore remain selected. The earlier fresh
six-algorithm comparison remains available in `profile_i_local_summary.json`.

## Reproduce and audit

The raw pairs and summary are in `benchmark/exact_hotpath_*`. Run
`python benchmark/exact_hotpath_summary.py` to reproduce the assertions and
statistics from recorded results. The scripts distinguish standalone local
mission cycle measurements from integrated Profile I full-stack functional
validation and independent oracle checks. CPU cycles are laptop
`QueryProcessCycleTime` readings; no Jetson or physical safety claim is made.
