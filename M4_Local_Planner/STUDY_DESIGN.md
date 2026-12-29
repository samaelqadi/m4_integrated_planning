# Simulation study design

## Paired arms and run counts

The tables below record the original seven-arm study and its historical planned
counts. Those rows do not include the four Local Planner arms added later.
Candidate runs for the same environment share start state, geometry,
capabilities, observation schedule and fault schedule. Named random streams
keep environment generation, sensing, faults and candidate order reproducible
under master seed `433455`.

The current registry contains twelve methods: the original seven plus bounded
motion-primitive search, continuous trajectory sampling, both fallback orders,
and receding-horizon kinematic MPC. The five added methods have focused
regressions, but no full paired campaign results yet. A future full
current-registry comparison would contain:

| Split/workload | Environments | Methods × rotation settings | Planned arms | Status |
|---|---:|---:|---:|---|
| Development | 120 | 12 × 2 | 2,880 | Fresh versioned campaign pending |
| Validation | 40 | 12 × 2 | 960 | Fresh versioned campaign pending |
| Independent floorplans | 40 | 12 × 2 | 960 | Historical 560-arm seven-method file retained |
| Tiny directed graphs | 120 | 12 × 2 | 2,880 | Historical 1,680-arm seven-method file retained |
| Static-only scenarios | 12 | 12 × 2 | 288 | Historical 168-arm seven-method file retained |
| Actual v2 Stack matrix | 5 | 12 × 2 | 120 | Historical 70-arm matrix retained; new methods not integrated yet |

| Split | Environments | Candidate arms | Planned run count | Family role |
|---|---:|---:|---:|---|
| Development | 120 | 7 methods × 2 rotation settings | 1,680 | Seven WALK, FLY and directed-transition families |
| Validation | 40 | 7 methods × 2 rotation settings | 560 | Held-out uneven-terrain and occluded-room WALK families |
| Historical standard holdout | 80 | 7 methods × 2 rotation settings | 1,120 | Completed before current candidate qualification; historical only |
| Historical OOD holdout | 40 | 7 methods × 2 rotation settings | 560 | Completed before current candidate qualification; historical only |

Supplemental workloads remain separate from the primary comparison and the
actual Stack matrix:

| Workload | Environments | Candidate arms | Planned run count | Local Planner purpose |
|---|---:|---:|---:|---|
| Independent floorplans | 40 | 7 methods × 2 rotation settings | 560 | Randomized rooms, loops, branches, dead ends, clutter and multilevel flight |
| Tiny directed graphs | 120 | 7 methods × 2 rotation settings | 1,680 | Directed tickets, one-way edges and authorized or unauthorized WALK/FLY transitions; a graph-specific oracle checks route direction |
| Static-only scenarios | 12 | 7 methods × 2 rotation settings | 168 | Separate static-obstacle comparison with observation and execution faults retained |
| Actual v2 Stack matrix | 5 environments | 7 methods × 2 rotation settings | 70 | Actual Graph Generation, Cost Function V5, Weighted Graph and Global Planner through Local Planner to simulated Motion Control |

The coefficient sensitivity study compares rotation quote inputs `0.25`, `0.5`
and `1.0` on the same 40 validation environments. It uses two additional
coefficients, or 1,120 arms. The upstream V5 coefficients remain unchanged.
That 1,120-arm count is from the historical seven-method study. Rerunning the
two additional coefficients across the current twelve methods would require
1,920 arms and fresh source-matched outputs.

The environment is the statistical unit. Methods and rotation settings are
paired measurements, not independent environments. Bootstrap intervals resample
environment-level paired differences. Each candidate receives the same route
tickets, five local retries per ticket, evidence, capability snapshot and fault
schedule. Candidate generation keeps its documented finite, method-specific
search bounds; these are reported as separate work counters rather than
normalized with a synthetic score. The paired bootstrap intervals are
descriptive and have no multiple-comparison correction.

The earlier no-winner freeze is recorded in `freeze_manifest.json` with source
hash `c0b24dcc8c1ea8a6da66b2e58104a2b28a9bf4be42ef7336733b7c914131a139`. The
standard and OOD results passed their historical paired-key and family audits,
but those datasets do not satisfy final locked validation because they preceded
qualification and selection of a complete algorithm package. Preserve them as
historical evidence and do not rerun or relabel their seeds.

## Current qualification sequence

First compare Local Planner ticket outcomes independently of Global Planner
mission completion. Use progressively harder indoor tickets, including
independently verified feasible and infeasible cases, the actual contracts,
matched evidence/capability/fault conditions, and a hidden-truth swept-volume
oracle. Diagnose shared failure modes before increasing campaign size. Compare
complete packages (primary, obstacle avoidance, recovery, switching, and
event-driven global fallback), optimize only qualified finalists, then select
using the stated priority and paired/Pareto evidence.

Only after selection should the implementation be frozen for new locked
standard and OOD validation. Their environment families must be disjoint from
all earlier development, validation, and historical holdouts. The new sample
sizes will be justified from the local-ticket pilot and qualified package
uncertainty; they are not assigned yet. The existing 80/40 locked sample
allocation is not automatically reused. The tiny-graph oracle remains a
supplementary directed-ticket check and does not replace real integrated
missions through Weighted Graph and the Global Planner.

## Progressive local-ticket screen

The standalone screen evaluates movement tickets directly and does not require
the Global Planner to finish an exploration mission. Use the real Local
Planner, Motion Control fixture, evidence contract, and independent complete
swept-volume oracle. Keep feasible and infeasible ticket cases separate and
report complete outcomes at every level before increasing complexity.

| Level | Ticket conditions |
|---|---|
| 1 | Clear ground movement and reachable destination |
| 2 | One static obstacle with a feasible local detour |
| 3 | Multiple obstacles, narrow passages, curved paths and irregular distances |
| 4 | Corners, clutter, occlusion and limited observation |
| 5 | Moving obstacles and new blockages |
| 6 | Multiple movers, prediction uncertainty and missed observations |
| 7 | Controller rejection, partial execution, unavailable capabilities and interruption |
| 8 | Uneven ground and the two explicitly permitted flight cases with directed takeoff/landing |
| 9 | Combined difficult indoor tickets with uncertainty and execution failures |
| 10 | Negative controls: sealed WALK barrier and physically clear but unauthorized takeoff |

The two flight-positive cases are (1) crawling is independently infeasible and
an authorized flight route exists, even if its V5 total is higher; and (2)
crawling is feasible but an authorized flight route has lower total V5 cost,
including takeoff and landing. A ground-preferred case and an unauthorized
flight case are negative controls. The Local Planner never grants flight
authorization. See `FLIGHT_POLICY.md`.

Levels 1–9 are the progressive difficulty sequence. Level 10 contains two
negative controls and is not an additional flight-positive case. The pilot has
13 ticket cases total: seven WALK cases at levels 1–7, three linked flight and
transition tickets at level 8, one combined ticket at level 9, and two controls
at level 10.

## Progressive integrated screen

Every integrated level uses actual Graph Generation, V5, Weighted Graph, the
actual Global Planner, Local Planner and simulated Motion Control. Generate
nonuniform indoor layouts, spacing, movement distances, terrain and costs;
never substitute a fabricated weighted graph. Progress from irregular open
rooms, to connected rooms/corridors, branches/loops, clutter and occlusion,
dynamic detours, multiple elevations, restricted directed transitions and
combined failures. Use paired algorithm conditions and fresh development
families. Test both permitted flight cases through actual V5 route costs and
actual Global Planner output. Keep sensing, motion and authorization fixtures
replaceable, and keep hidden truth exclusive to independent oracles.

## Why these sample sizes

The existing 120-environment development allocation gives a paired screening
interval; at a 50% event rate its simple binomial 95% half-width is about 8.9
percentage points. The 40-environment validation allocation is an independent
family holdout with an approximate 15.5-point half-width at 50%. The earlier
80/40 holdouts have approximate half-widths of 11.0/15.5 points, respectively;
these are historical only. None is a rare-event safety certification. The 12
static cases are descriptive and too small for a precise collision-rate
estimate. Final fresh locked sample sizes remain to be justified after local
ticket qualification and package selection.

With zero mission-level failures, the one-sided exact 95% upper bound is about
2.47% at 120 distinct environments, 7.22% at 40 and 3.68% at 80. Use the number
of distinct environments per rotation condition for these bounds; paired
rotation arms are not independent. Segment checks are also correlated within a
mission and must not be counted as independent trials. All findings concern the
synthetic models only.

## Selection order

1. Reject any candidate arm with an independent-oracle collision or unsafe
   approval in the simulation safety gate.
2. Compare local destination-reaching, safe detours, full mission completion,
   and true observation coverage with paired intervals.
3. Compare recovery, robustness and unresolved outcomes.
4. Compare mission-wide V5 movement cost, showing completed and unresolved
   missions separately.
5. Compare each owner-specific operation counter and peak memory separately.
   Do not sum unlike work into a score or report CPU cycles without valid Jetson
   PMU measurements.
6. Use Pareto fronts and implementation simplicity to describe tradeoffs.
   Rotation cost remains uncalibrated and is swept without changing V5
   coefficients.

No final algorithm is selected from the initial evidence because the validation
gate has no completed missions. The earlier locked results confirm historical
uncertainty only; they do not qualify a candidate or count as final holdouts.
Create fresh standard/OOD families only after a package passes qualification
and a final implementation is selected. No simulation result licenses a
physical safety or robot-readiness claim.
