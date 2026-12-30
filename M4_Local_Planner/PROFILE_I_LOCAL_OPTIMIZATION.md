# Local Planner performance follow-up

## Selected change

The Local Planner now constructs swept-volume interval and relative-motion
coordinates directly. This removes temporary tuples and generators while using
the same floating-point operation order, motion evidence, search limits and
V5 pricing. Motion Primitives A* and its Global Planner fallback are retained.
Worst-case time and space Big-O are unchanged. The runtime patch is `5090562`.

The integrated base is `436ab32`. Its 154 Graph Generation implementation,
configuration, test, and reference paths match upstream `final-graph`
`b3bbca0a60b63ae4ad99be7549bc63ef89587c34`, including tracked file modes.
The optimization modifies only `local_planner/geometry.py`. Profile I, the
anchored graph update, ticket format, execution authorization, and V5 are
unchanged. The Graph team's original ZIP retains its published checksum.

## Paired performance

The cycle source is Windows `QueryProcessCycleTime` on the laptop. The
64 paired obstructed planning measurements used ABBA order and matched
trajectories, quotes, decisions, and all operation counters. Mission process
cycles also include the fixture, oracle, simulated controller, and V5 work.

| Metric | Before | Selected optimization | Reduction |
|---|---:|---:|---:|
| Median planning decision cycles | 829,277,221 | 667,704,634 | 19.5% |
| P95 planning decision cycles | 3,471,217,718 | 2,769,389,511 | 20.2% |
| Highest sampled decision cycles | 3,753,584,302 | 3,656,585,649 | 2.6% |
| Median completed local mission cycles | 1,115,991,139 | 982,443,710 | 12.0% |

The median and maximum Python allocation peaks were slightly lower across
eight matched probes. The maximum changed from 4,632,844 to 4,631,924 bytes.
This measure covers allocations during Local Planner decisions. It excludes
whole-process RSS and native allocations.

The separate A* loop candidate `7e31966` saved some memory. In the fresh
same-process check it raised p95 from 3,064,404,841 to 3,077,759,877 cycles
and total cycles by 1.0%. It was excluded from the selected version.
Benchmarked cycle aggregates describe the tested workloads and laptop runs.

## Paired outcomes and algorithm comparison

Across 48 fresh paired local-ticket missions, both versions completed 32 and
returned identical outcomes in all 48. Both recorded zero simulated collisions,
unsafe approvals or unverified executions. V5 costs, observation coverage,
controller fault recovery, per-decision outputs and all recorded operation
counts matched. The 16 incomplete cases had limited observation evidence.
The selected integrated checkout passed 183 Local Planner tests and three targeted sweep integration tests. A separate differential check matched 2,400 swept-volume verdicts and 20,000
exact segment-distance values. No locked scenarios were accessed.

The following six algorithms each ran 24 matched local missions. The cohort
used static, moving and mixed obstacles, crawl and flight, directed
transitions, and optional rotation. Run order rotated across matched cells.
All candidates recorded zero simulated collisions or unsafe approvals.

| Local method | Completed | Median V5 difference vs A* on shared completions | Median peak Python bytes |
|---|---:|---:|---:|
| Motion Primitives A* | 24 | 0.00 | 993,319 |
| Continuous trajectory sampling | 21 | +3.00 | 164,310 |
| Timed Elastic Band | 20 | -1.19 | 194,665 |
| MPPI | 20 | +0.33 | 270,226 |
| Dynamic Window | 12 | +0.09 | 118,044 |
| Global replan only | 4 | 0.00 | 13,577 |

A* completed every tested ticket, including all four mixed-crawl and all four
mixed-flight cases. TEB used less memory and had lower movement cost on the
20 missions both methods completed. A* remained the selected primary under
the completion-first priority. The paired bootstrap intervals are in the JSON
summary. These are local-ticket results. Complex full-system exploration is a
separate qualification gate.

## Existing integrated blockers

- **Rotation-off clutter:** at `(2.99375, 0.6875, 0, yaw=0)` the final Profile I
  graph exposes no outgoing authorized movement from the confirmed node. There
  are no Local Planner exclusions. This fixture supplies no flight and the
  graph admits only straight forward travel with rotation disabled. An
  off-heading detour needs a motion capability and corresponding directed
  movement supplied upstream. A* and the candidate algorithms cannot create
  a new Global Planner ticket.
- **Obstructed flight crossing:** the final graph produces candidate routes,
  but the observed beam and shelf block the full landing envelope on the
  considered landing edges. The recorded replay considered 379 raw routes
  and rejected 29 landing edges. No authorized TAKEOFF or FLY ticket reached
  the Local Planner. The safe closure requires observed clearance for an
  entire takeoff-to-landing route at the supplied transition limits. Increasing
  A* search effort cannot supply that evidence.

The above blockers are taken from the existing incremental integrated traces.
The final Graph Generation source was left untouched during Local Planner
selection. The blocked cases remain open.

## Evidence and replay

The numerical summary is `benchmark/profile_i_local_summary.json`. Invoke
`python benchmark/profile_i_local_summary.py` to check the raw records. The
`profile_i_compare_local.py`, `profile_i_paired_missions.py`,
`profile_i_memory.py` and `profile_i_astar_interleaved.py` scripts describe
all new experiment inputs. The recorded fixture seed base is 433455. The
laptop-planning benchmark is `benchmark/laptop_cycles.py --selected-only`.
Use source `436ab32` for the baseline and `5090562` for the selected runtime.
The independent checks are `benchmark/primitive_v2_geometry_parity.py` and
`benchmark/primitive_v3_distance_parity.py`. The actual Global Planner and
Cost V5 provider come from the selected integrated root. None of these
measurements use Jetson cycles or compute timers.
