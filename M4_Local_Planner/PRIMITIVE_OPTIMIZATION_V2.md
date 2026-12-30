# Motion-primitive A* second optimization

## Decision

Retain the exact-sweep optimization. Motion-primitive A* with the existing
Global Planner fallback, authorization, collision rules, V5 pricing, search
budget, and component interfaces is preserved. No upstream source changed.
The optimization is confined to reuse of immutable geometry and search
calculations. Static verdict reuse is disabled for time-dependent unknown
regions. Tracked obstacle prediction is evaluated at the original trajectory times.

## Measured laptop cycles

Windows Intel Core i7-1255U, Python 3.11.9, Microsoft QueryProcessCycleTime.
The counter measures process CPU cycles including user and kernel execution.
It is neither a computational timer nor a Jetson PMU measurement. No wall-time
conversion is made. ABBA order, 16 unlocked scenario/rotation configurations,
four measurements per configuration per version, 64 paired decisions.

| Scope | Predecessor median | Optimized median | Reduction |
|---|---:|---:|---:|
| Matched obstructed local planning decisions | 440,108,202 | 325,208,795 | 26.11% |
| Matched full local-ticket attempts (46) | 226,881,675 | 185,866,776 | 18.08% |
| Completed local-ticket missions (32) | 512,234,209 | 394,222,100 | 23.04% |
| Planning decisions within completed local-ticket missions (53) | 218,533,124 | 155,079,306 | 29.04% |

The decision p95 fell from 1,970,990,647 to 1,595,039,556 cycles; the
observed maximum increased from 2,293,839,973 to 2,471,112,528 cycles.
Total decision cycles fell 26.04%. The paired configuration-level median
reduction was 33.67%, with a 95% cluster-bootstrap interval [27.17%, 38.18%]
(10,000 resamples, 16 configurations, RNG seed 433455). The interval describes
this fixture cohort and laptop conditions. All 64 decisions had identical
output trajectory digests, quotes, search state expansions, edge checks and
goal-candidate counts. Dynamic prediction checks were identical (265,824).
Known-free queries fell from 504,352 to 424,728 and coverage-piece checks from
628,048 to 527,276. The raw JSON and summary contain median, p95, p99,
maximum and separate counters.

## Safety and completion evidence

- 2,400 independent comparisons with the exact preceding geometry implementation
  across crawl/flight, static/known/unknown geometry, tracked moving obstacles,
  and sensor occlusion. 1,716 accepted and 684 rejected identically.
- 48 paired fresh local-ticket attempts including static, dynamic and mixed
  walking/flight, both rotation configurations, directed transitions and
  observation-limited randomized indoor cases. Both versions completed 32
  and left 16 unresolved. The fully observed diagnostic cohort completed 32/32.
  The incremental sensor-only cohort exhausted bounded local alternatives in
  16/16. No unsafe approval, execution collision or unverified execution.
  All actual decision outputs, mission costs and coverage matched.
- A pre-existing randomized fixture enumerates an unordered mode set when
  assigning synthetic acceleration. Two hypothetical transition diagnostic
  durations differed across processes. Their locked-independent replay used
  PYTHONHASHSEED=433455 and matched all functional fields. Original rows remain
  archived; the two affected pairs are excluded from the reported mission cycle
  distributions. This fixture issue does not change actual execution evidence.
- Three fresh incremental Profile I closed-loop integrated missions matched
  all dispatches, observation publications, coverage, costs and stopping
  outcomes: room loop (96 moves; unresolved), mixed clutter (18 moves;
  no reachable target), obstructed flight crossing (96 moves; unresolved).
  Coverage was 1,153/2,188, 595/2,227 and 6,045/10,565 respectively in both
  versions. The oracle audited executed segments (96, 20, 96), with no unsafe
  approvals, collisions or unverified execution. These are regression-parity
  results, and full integrated mission completion remains unresolved on them.
- Whole-process RSS in these three integrated runs changed from 123180 to
  123228 KiB, 103492 to 103464 KiB, and 111252 to 111356 KiB respectively.
  These are process high-water marks, not isolated cache allocations.
- 181 integrated-tree Local Planner tests, 52 targeted integrated tests, and 187 standalone-tree Local Planner tests (with the actual V5 provider available) passed under Linux.
  The exact geometry regression adds four tests including time-dependent
  tracking and unknown growth. No locked datasets used.

Worst-case Big-O remains unchanged; the exact bounded auxiliary caches are
specified in Local Planner BIG_O.md. This is software simulation evidence;
physical clearance, hardware execution and Jetson cycles remain unverified.

## Reproduction

Use the preceding integrated revision e67d97f0ac0e8448544c261457567c1080acd8f2
and this optimized source in separate worktrees. The Windows cycle script
`benchmark/laptop_cycles.py` is the unchanged predecessor benchmark. Run it
with `--root <worktree> --comparison-source <m4_head_to_head> --runtime
baseline|optimized --selected-only --output <new-json>` in ABBA order. Run
`benchmark/primitive_v2_missions.py <worktree> <new-jsonl> <m4_head_to_head>`
with the Windows Python environment. For subsequent reproductions set
PYTHONHASHSEED=433455 before both processes. Use the optional final argument
`authorized_transition` to isolate the two repaired cases. The original
first-cycle mission run did not set that environment variable.

Linux: set `M4_PROVIDER_ROOT` and `PYTHONPATH` to the selected integrated
root and its M4_Local_Planner subdirectory. Run
`python benchmark/primitive_v2_geometry_parity.py <predecessor> <new-json>`;
`python benchmark/primitive_v2_integrated.py <m4_head_to_head> <new-jsonl>`
from each integrated revision. The comparison source provides the existing
unlocked randomized fixture and campaign/oracle machinery. The integrated
planner, pricing and Graph Generation are imported from the selected root.
Use `python benchmark/primitive_v2_summary.py` to verify and summarize the
archived paired records. The validation used actual prior/current source,
not re-created baseline algorithms.
