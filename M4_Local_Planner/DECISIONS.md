# Decisions and selection record

## Selection status

**Selected software package** uses bounded motion-primitive A\* for crawling and authorized flight. It first tries the original directed movement, then makes bounded local attempts toward the same target. It may wait for evidence when Motion Control authorizes a stationary interval. Exhausted recovery returns the directed ticket to the Global Planner. The package enables exact segment reuse, longest-prefix-first and authorized dynamic waits. Use `LocalPlanner.for_m4` with the supplied providers.

The [paired complex continuation](results/m4_geometry_integrated_aligned_v2/finalist_resume_summary.json) gave identical executed edges, completion, V5 cost and operation counts across three packages and two maps. The [mixed-WALK retest](results/m4_geometry_controlled/incremental_checkpoint_mixed_walk_retest.summary.json) gave motion primitives 4/4 completions, with 3/4 for each deterministic-sampling combination. The difference was one rotation-unavailable recovery. The simpler package uses one generator and no switching between generators. Sampling, VO/ORCA and the elastic-band candidates remain available in the comparison registry.

The [mission plan](MISSION_PLAN.md) records the exact simulated localization, sensing and graph profiles, the incremental cheaper-flight evidence, and the open live and locked validation. The earlier `NO_WINNER_AT_FREEZE` study and its 171/1,680 development and 0/560 validation completions remain historical evidence.

## Candidate set retained

| Candidate | Implementation decision |
|---|---|
| TEB-style elastic band | Retained as an iterative geometric elastic-band implementation. It is not genuine ROS TEB. |
| Deterministic trajectory sampling | Retained; its cost differences alone do not justify elimination. |
| VO/ORCA | Retained for walking and bounded 3D flight candidate generation. |
| Dynamic Window | Retained as a sampled, bounded-control alternative. |
| Hybrid portfolio | Retained as a combined local-generator arm. |
| Adaptive switching | Retained as a feedback-driven choice among local generators. |
| Global replan only | Retained as the event-driven fallback baseline. |
| Motion-primitive search | Selected as bounded A* over explicit WALK/FLY local movement primitives. |
| Continuous trajectory sampling | Added with a master-seeded per-ticket stream; its two fallback-order comparisons are also retained. |
| Primitive then continuous sampling | Added to test primitive-first recovery when that stage finds no safe candidate or is rejected. |
| Continuous sampling then primitive | Added as the reverse fallback order. |
| Receding-horizon kinematic MPC | Added with an injected synthetic motion-model fixture, first-step ticket-bound execution, and six named model variants. This is a discrete control-sequence MPC candidate. |

No method is removed from the final comparison because it loses a single case or a small cost margin. The original hybrid portfolio and adaptive-switching arms lack enough validated mission completions to justify a selection; the two new fallback-order arms have no full-campaign evidence yet. This remains an open comparison, not a simplicity-based elimination.

The original development/validation summaries cover only the first seven rows
above. The five added arms have focused interface and reproducibility
regressions, but no paired full-campaign results yet. They are not eligible
for final selection until matched development and validation, flight and
transition coverage, and optimization evidence are available. The MPC arm
also needs matched runs across its named synthetic model variants.

## Component boundaries

- **Local Planner:** proposes and checks local maneuver trajectories, obstacle avoidance, bounded alternatives, and a handoff request when those alternatives are exhausted.
- **Motion Control:** simulated provider owns executable kinematic and capability constraints, authorization, acceptance, partial execution, cancellation, and feedback.
- **Cost Function V5:** unchanged source owns pricing. Local candidates are ranked with quotes from the exact upstream implementation.
- **Global Planner:** unchanged Weighted Graph and Hybrid Weighted DFS–Nearest Neighbor 1.0 own exploration and event-driven global route selection.
- **Graph Generation:** unchanged upstream provider owns graph creation and updates.
- **Independent oracle:** hidden truth is used to judge swept-volume collisions and completion only; it is not exposed to candidate planners.
- **Flight policy:** an upstream authorization/route fixture permits flight only when crawling is infeasible or when an authorized flight route has lower total V5 cost than feasible crawling, including takeoff and landing. The Local Planner consumes the authorized ticket and never grants flight.

V5 weights participate in actual Weighted Graph routing through the actual Stack. They are not merely applied to movement after route selection. No upstream V5 coefficient was changed.

## Freeze and holdouts

The historical source hash in `freeze_manifest.json` is `c0b24dcc8c1ea8a6da66b2e58104a2b28a9bf4be42ef7336733b7c914131a139`. It identifies the earlier seven-candidate runs with rotation enabled and disabled, runtime rotation quote coefficient 0.5, and five Local Planner retries per route ticket. The V5 source remains unchanged. Preserve that manifest for reproducibility; do not treat its freeze as the final candidate freeze.

The earlier standard dataset (80 environments, 1,120 arms) and OOD dataset (40 environments, 560 arms) completed and passed their source/key audit. Both had zero complete missions and zero unsafe approvals or oracle collisions. Keep these results separate from current development/validation and label them historical. After local ticket testing qualifies a complete package and selection is made, create new disjoint standard and OOD environment families, freeze the final source and parameters, and run final locked validation there. Do not reuse or relabel the old holdout seeds as final evidence.

## Evidence hierarchy

1. Independent safety oracle and capability/authorization correctness.
2. Local destination-reaching and safe-detour success, plus independently verified full-mission completion and true observation coverage.
3. Fault recovery and unresolved outcomes.
4. Movement efficiency under the unchanged V5 equations.
5. Owner-specific operation counts and memory.
6. Simplicity and Pareto tradeoffs.

Intervals are paired by environment. Operation types stay separate. No arbitrary aggregate score, timer result, or fabricated CPU-cycle count is used. Pareto analysis describes tradeoffs after the safety gate; it does not override completion and robustness. The new local-ticket study and the actual-v2 integrated correction remain separate workstreams; neither alone is sufficient for final selection.

## Limits

All providers used for unfinished sensing, localization, execution, and authorization interfaces are documented simulation fixtures. They do not establish a physical model or robot readiness. Motion uncertainty beyond the declared synthetic bounds, calibrated rotation pricing, and real hardware behavior remain unvalidated. The exact actual-v2 Stack matrix must reach all 70 arms before its full comparison is accepted.
