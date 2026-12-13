# Actual V5 correction results

## Gates

- Original heading-target regression: failed as expected; corrected: passed.
- Original completion-certificate regression: failed as expected; corrected: passed.
- Final C++ strict and ASan/UBSan suites: 17 groups each passed, including 2500 original random graphs (500 exact state-space comparisons, 18,708 independent fresh route decisions), 400 new mixed-heading graphs (1750 choices, 2278 confirmed steps), and 100,000-node sparse stress.
- V5 Cost: 41/41 passed; 200,000-edge recovery with zero incorrect weights. Four existing Graph Generation regression tests and existing stack/V5 integration regressions passed. All 49 listed original graph/cost/manifest/evidence files are byte-identical. Full graph-generation test campaign not repeated; Dafny skipped.
- Rotation-free anchored integration fixtures: F/I/A passed forward crawl, takeoff, fly, land, acknowledgement and trusted completion without any rotation. These use independently supplied graphs at the generator boundary, not actual rotation-free generated roadmaps.

## Full paired held-out replay, existing 1536-action limit, rotation enabled

| Metric | F | I | A |
|---|---:|---:|---:|
| Original mean floor coverage (%) | 59.36 | 63.94 | 74.10 |
| Corrected mean floor coverage (%) | 79.20 | 82.25 | 80.40 |
| Fully observed floors / 8 | 4 | 5 | 5 |
| Full floor and air / 8 | 4 | 5 | 5 |
| Natural COMPLETE / 8 | 0 | 0 | 0 |
| Total executed movements | 10900 | 12288 | 12288 |
| Total rotations | 9334 | 10149 | 1192 |
| Mean cost | 277.44 | 353.12 | 360.18 |
| Mean graph checks | 2197.63 | 1812.88 | 5135.38 |
| Mean planner search edge inspections | 112664.75 | 82124.50 | 35653.13 |
| Mean SCC edge inspections | 40684.00 | 35659.00 | 67562.50 |
| Mean whole-process peak RSS (MiB) | 174.01 | 169.48 | 177.52 |

All 24 cases replayed with the existing independent execution/geometry and cost audits. I reached 100% coverage in flight_assisted (original 50%), used 184 flight movements over the full budget, and first reached full ground+air observation at movement 455 (205 turns). I achieved first full observation at moves 308/273/230/260 in open_room/clutter/multiroom/doorway_above; A needed 445/532/678/745. I first-full cost was lower than A in clutter, multiroom, doorway_above and flight_assisted; A cost slightly less in open_room. The total budget cost comparison is confounded by unequal coverage and by F stopping early in clutter (`WAIT_GRAPH`).

All 24 rotation-disabled full-pipeline cases stopped at initial graph attachment: zero movements, `WAIT_GRAPH`, mean initial floor observation 19.7957% for every profile. This is a release blocker, not a planner failure on an available route. The generator and attachment logic supply no confirmed reachable launch node. No forward capability can be invented by the planner.

## Separate completion-contract campaign

All six F/I/A development replays with an independent full-free-space observation certificate stopped at `COMPLETE`, rather than exhausting heading IDs. Open room movements F/I/A: 221/85/132; flight-assisted: 251/235/534. These are evaluation-only certificate tests, not evidence of a deployed autonomous completion provider. The normal held-out runs have no certificate and therefore correctly do not claim COMPLETE. Some regions may be physically disconnected or unobservable; 100% total floor coverage is not always attainable. No exact reachable-observation oracle for the continuous robot is supplied.

## Profile decision

**I is the preferred candidate for the next integration correction; no profile passes the rotation-independent release gate.** I uses adaptive Halton Backfill in both modes, has the highest observed mean floor coverage and ties A on full-floor count, uses fewer graph checks and lower process peak RSS, and reaches full observation in fewer movements than A in the five shared successful environments. I does not dominate A: A uses much fewer rotations and planner search inspections. I also costs more than F over the full budget, but F covers less and has an early anchor loss. Paired bootstrap empirical intervals (10,000 draws, eight fixed matched scenarios) for I-F and I-A mean floor coverage differences: [0, 7.12] and [0, 5.54] percentage points respectively. These are descriptive, not proof of statistically superior generalization. No arbitrary weighted score or forced selection. The preference for I remains conditional on fixing initial attachment and heading connectivity without rotation, providing trusted observation completion, and repeating the same paired checks.

**DO NOT CLAIM FINAL AUTONOMOUS OR HARDWARE VALIDATION.** Existing graph primitives are straight FORWARD and ROTATE; curved/backward generation is not supplied in this integrated archive, and was not changed. Hardware capability, flight authorization and physically calibrated rotation coefficient remain external. No ROS or Local Planner implementation added. The production core safely selects only supplied feasible directed edges and replans after failed execution; it cannot create a missing graph movement or certify unseen physical space. Exact necessity of all remaining rotations is not established. The normal budget runs still include many deferred heading visits in the absence of observation evidence. An independent completion provider can stop that waste, as the certificate tests demonstrate.
