# Upstream randomized-testing method audit

This audit reads the randomized experiments and reports from the checked out upstream repositories. Their graph-level and graph-generation work is a method reference; it is not Local Planner trajectory evidence.

| Upstream evidence | Verified design | Local Planner adaptation |
|---|---|---|
| `upstream/m4_globalplanner/research_benchmarks/04_corrected_model/README.md` and `compare.cpp` | Synthetic directed graph fixtures; 120 seeds × 3 weight profiles × 2 connectivity regimes = 720 fixtures. Two visibility regimes × three policies = 4,320 mission records (2,160 incremental/mapless). Same fixture/start for paired policies. Primary and disjoint holdout seed ranges. It counts route scans, search scans, queue pops, relaxations, reconstruction and graph validation separately, and keeps supplied graph separate from hindsight coverage bounds. It explicitly says it does not use actual Graph Generation output or prove physical feasibility. | Keep the paired environment, complete-family holdout and separate-counter approach. Replace graph visitation with full continuous trajectory geometry, sensing evidence, confirmed partial execution, provider authorization and independent swept-volume truth checks. Use actual Stack missions as a separate integration layer. |
| `upstream/m4_globalplanner/benchmark/README.md` | Uses a complete paired holdout batch, separate synthetic directed/reciprocal and full/incremental regimes, and an independent SCC/reachability oracle. It warns that full-map and incremental results are different workloads and that operation totals are incomplete proxies. | Keep the exact local evidence/revision pairings and expose offline truth only to the oracle. Do not call an unresolved GP terminal result mission completion. Do not collapse unlike operation counters. |
| `upstream/M4-Graph-Generation/STAGE_6_BENCHMARK.md` | Eleven analytic environments; three PRM attempt budgets (40/56, 80/96, 128/152 WALK/FLY); stochastic methods paired on seeds 0–29 for three main rooms and 0–2 for other rooms; checkpointed raw JSONL; independent graph support audit; paired bootstrap intervals and separate timing/allocation measurements. Main matrix 621 structural trials, plus 61 corridor sensitivity and 9 pilot. | Reuse paired seeded cases, checkpointing, independent oracles and exact feasibility classifications. Do not reuse timer-based measures because this Local Planner requirement prohibits computational timers. Add sensed trajectories, obstacle motion, partial/recovery and authorization cases. |
| `upstream/m4_integrated_planning/STAGE_6_BENCHMARK.md` | Carries the Stage 6.1 benchmark into the integrated repository and documents actual scenario geometry, modes, budgets, paired analysis, independent audits and reproduction commands. Historical upstream timing remains scoped to that Graph Generation benchmark. | Use the unchanged Stack path and source-owned operation counters. The integration matrix must not replace true stack routing with a post-hoc V5-only score. |

## Current Local Planner match and remaining differences

The prescribed 120 development plus 40 validation environments create 1,600 paired candidate/configuration runs: 5 Local Planner arms × 2 rotation conditions × 160 environments × 1 simulated Motion Control provider × 1 repetition. The environment, rather than each arm, is the independent paired unit. Additional targeted defect retests are reported separately and replace only matching arms in the canonical analysis.

The current simulator adds continuous swept-volume and directed-transition cases, randomized sensor range/FOV/resolution and localization error, obstacle dropout/occlusion, dynamic track prediction uncertainty, and rejection/partial/cancel/outage/feedback/authorization faults. The full Integrated Stack matrix is separate because actual Graph Generation and GP state evolve based on each candidate's feedback.

The current generators still have limited complexity in several dimensions: one moving obstacle at most, linear movement only, fixed start/target waypoints, family-defined rather than randomized obstacle count, one simulated provider implementation, and no separate randomized external V5 cost profile. Those dimensions are listed as gaps rather than represented as covered. The tested V5 coefficient remains upstream and unchanged; rotation coefficient is an input sensitivity only.

## Additional Local Planner-specific validation

The fixed-waypoint limits above still apply to the primary 120/40 campaigns.
They were supplemented with a separate 40-floorplan workload and 120 tiny
directed graphs. The floorplans add independently randomized room partitions,
loops, branches, dead ends, clutter and multi-altitude flight geometry. The
graph suite constructs one-way route edges, validates the selected directed
path with a graph-specific oracle, and then sends only edge tickets to the
Local Planner. Forty graphs include WALK→FLY and FLY→WALK transitions; 32 are
authorized and 8 are not. Their results are reported separately from the
primary campaign and actual Stack matrix, so the local ticket oracle is not
misrepresented as upstream Global Planner validation.
