# M4 Local Planner mission plan

This is the working checklist for completing the current Local Planner. Update each row with the source revision, commands, results, and outstanding work as evidence arrives. Use the same 11 rows for the final implementation report.

The [Graph Generation refresh](../GRAPH_GENERATION_UPDATE.md#results) preserves
the Local Planner source and ticket interface. The integrated regression suite
and built-in-settings development missions passed their outcome checks.
Full mixed-mode qualification with the tuned profile and incremental observations remains open.

The [counted optimization validation](../PIPELINE_OPTIMIZATION.md) measures
actual laptop process cycles, verifies the selected planner's identical
outputs across paired fresh tickets and Profile I missions, and documents
the current completion certificate and unresolved outcomes.

## Implementation checklist

| Step | Status | Evidence and decisions | Remaining work |
| --- | --- | --- | --- |
| 1. Input/output interfaces | Simulation contract verified | The v2 Stack issues `MOVE` with ordered edge references. The adapter resolves only the first authorized reference and preserves the graph namespace in feedback. A regression verifies that changes to the graph producer and advisory route suffix preserve local output for identical normalized inputs. See [INTERFACES.md](INTERFACES.md) and [stack_adapter.py](local_planner/stack_adapter.py). | Confirm the live controller schema, pose reference and execution feedback contract. |
| 2. Constraints and safety | Integrated simulation gate passed | Drawing-based asymmetric body bounds and separate simulated transformations. The 22-arm autonomous qualification reports zero unsafe approvals, collisions, unverified sweeps, unauthorized dispatches or duplicate dispatches. | Confirm live pose reference, pitch/roll and intermediate transformation geometry. |
| 3. Obstacle representation | Incremental map boundary verified | Static boxes, known-free and unknown regions, and time-stamped dynamic tracks are separate. Simulation publications mask occupancy and elevation at unobserved cells. Graph Generation and the Local Planner consume the current publication. The independent oracle uses the separate truth world. | Exercise prediction error, missed observations, and mixed obstacles on fresh environments. |
| 4. Primary algorithm | Selected for the software configuration | Bounded motion-primitive A* serves WALK and FLY through `LocalPlanner.for_m4`. It completed 16/16 fresh controlled routes and 4/4 affected mixed-WALK retests. The two sampling combinations completed 15/16 and 3/4 each. All three completed the resumed multiroom and maze fixtures. See [paired route comparison](results/m4_geometry_controlled/fresh_combined.summary.json) and [matched complex runs](results/m4_geometry_integrated_aligned_v2/finalist_resume_summary.json). | Requalify after capabilities or evidence models change. No final locked mission evaluation has been executed. |
| 5. Fallback | Selected | Use bounded local recovery with controller-authorized observation waits, then hand exhausted directed tickets back to the Global Planner for event-driven replanning. The two sampling combinations gave identical complex-route decisions, V5 costs and operation counts. Primitives completed one more mixed-WALK detour with rotation unavailable. | Verify stationary wait, cancellation and fallback with the live Motion Controller contract when available. |
| 6. Fallback activation | Integrated controls passed | Same-ticket authorized waits, moving-obstacle recovery, blocked directed transitions and flight denial exercised. Alternate observed-map alignment is an upstream simulation recovery after a missing authorized crossing. | Confirm live authorization and cancellation semantics. |
| 7. Recovery and global replanning | Integrated controls passed | Rotation-off moving-obstacle wait and rotation-on controller rejection recovered. Rotation-off rejection without an alternative and an interrupted takeoff without a regenerated anchor reached their expected classified outcomes. | A controller that supports recovery from a partial transformation must supply that directed capability and confirmed state. |
| 8. Execution feedback | Integrated controls passed | Partial WALK, cancellation, stale and duplicate feedback recovered. Executor outage with unconfirmed localization stopped. Interrupted takeoff prefixes were independently audited and V5-priced. | Confirm live attempt lifecycle, feedback and reconciliation contract. |
| 9. Parameter optimization | Controlled retest complete | Exact segment reuse and longest-prefix-first preserved the continuous sampling trace and reduced geometry checks from 3,083 to 1,130 and peak traced bytes from 2,033,145 to 1,764,923. Compared wider budgets and explicit stationary waits on WALK and FLY. See [equivalence replay](results/m4_geometry_controlled/efficient_prefix_equivalence.json). | Tune only against reproduced failures on the partially observed development cases. Compare qualification finalists with the same budgets and provider conditions. |
| 10. Benchmark and validation | Targeted integrated acceptance passed | 22 matched-source arms, 17 complete and five correctly classified noncompletions. Four fresh paired layouts completed in both rotation settings. Independent forward-only observation bounds classify the original rotation-off clutter, multiroom and maze. 134 qualification regressions passed. The release blind audit added 43 independent tests and the full clean-copy suite passed 177 tests. See [qualification summary](results/m4_geometry_integrated_autonomous/qualification_summary.json). | Broader randomized campaign acceptance and final locked validation are separate outstanding work. Keep locked sets unopened as instructed. |
| 11. Integration | Autonomous simulation controls passed | Actual Graph Generation, V5, Weighted Graph and native Hybrid Weighted DFS–Nearest Neighbor execute both permitted flight cases. Autonomous gap missions began with bounded launch scans, discovered graph pieces, crossed and landed, then covered every required free cell and voxel. [Cheaper-flight route](results/m4_geometry_integrated_v3/incremental_cheaper_flight_selected.json) retains its staged observation evidence. | Live Motion Control and transformation contracts remain provisional. |

## Architecture

Graph Generation, V5 and the Weighted Graph feed the Global Planner. A Stack adapter resolves its first authorized directed movement and translates it into a Local Planner ticket. The Local Planner also receives a confirmed localization pose, time-stamped obstacle evidence and controller capabilities through typed inputs. V5 supplies quotes through its provider interface. Motion Control authorizes and executes a proposed trajectory and reports progress, cancellation or failure. The adapter translates the confirmed outcome into the existing Stack feedback format.

Graph Generation data structures stay on the upstream side of the adapter. For identical normalized tickets, evidence, capabilities and event history, changing the graph producer must leave the local decision and trajectory unchanged. A change that produces a different authorized movement can legitimately change the result. Keep Nav2 and PX4 out of the required dependencies.

The local interface specification lists `/m4/local_planner/cmd_vel` as `geometry_msgs/msg/TwistStamped` and calls for confirmation of the controller interface. It lists `local_path` and `status` for monitoring and planning visibility. Keep the typed simulation trajectory and attempt feedback behind an adapter until the receiving controller confirms its command, timing, cancellation and feedback semantics.

## Geometry evidence and assumptions

| Configuration | Drawing dimensions | Axis interpretation for simulation | Still needed |
| --- | --- | --- | --- |
| Rolling | 468 × 390 × 334 mm | Length, width and height from the side and plan views | Transform from the localization pose to the body and support plane |
| Flying | 468 × 537 × 282 mm | Length, width and height from the front and plan views | Transform from the localization pose to the body and supported attitude envelope |
| Transformation, takeoff and landing | Endpoint drawings only | Separate simulation fixtures may supply an explicit swept profile | Intermediate mechanism geometry and approved controller motion for each direction |

Sources are the supplied rolling and flying configuration screenshots from `Presentation1_unified2.pdf`. The views show the outer dimensions. They do not establish a localization origin, an attitude limit, or the full volume swept as the mechanism moves. A simulation geometry must name its reference, offsets and permitted orientation. Keep floor support separate from collision clearance. The rolling and flying boxes cannot substitute for transformation clearance.

Flight requires upstream approval and one of two conditions. Crawling is infeasible, or the complete feasible flight route has strictly lower V5 cost than the feasible crawl route, including takeoff and landing. Test both positive cases and denied, equal-cost and unnecessary-flight controls. Global route choice and exploration completion remain upstream.

## Acceptance and selection

Use the order below for complete packages. Set thresholds and budgets before inspecting held-out results. If a gate fails, preserve the result, reproduce and diagnose it, add a regression where a code change is warranted, and use fresh held-out evidence for a changed package.

| Priority | Measure | Acceptance or selection rule |
| --- | --- | --- |
| 1. Safety and contract | Independent swept oracle, unsafe approvals, collisions, unauthorized movement, stale or duplicate dispatch, and false completion | Zero such violations in every qualified run. Audit every executed segment, including partial, interrupted and recovery motion. Any executable movement without an oracle verdict leaves the run unqualified. |
| 2. Completion | Confirmed local arrivals, independently verified full mission completion, observed coverage and unresolved reasons | All independently witnessed deterministic feasible controls must reach their expected goal or completion state. All blocked controls must report the expected classified outcome. On randomized feasible missions, compare paired completion and coverage by family, mode and rotation setting. A package that cannot complete an exercised feasible mode or complexity tier cannot qualify for that scope. |
| 3. Robustness | Expected responses to faults, recovery success, false blocks, safe unresolved outcomes and fallback counts | All scripted fault controls must reach their expected bounded recovery or unresolved state. Compare paired recovery performance and classify selection uncertainty if the held-out confidence interval is inconclusive. |
| 4. Movement efficiency | Full mission V5 cost, flight and transition cost, repeated movement, and backtracking | Compare costs on jointly completed paired missions and disclose completion denominators. Report costs incurred before unresolved outcomes separately. Apply the V5 ranking after safety, completion and robustness. |
| 5. Computation and memory | Separate Local Planner, Global Planner, Graph Generation, pricing and provider operations, peak memory and Big-O | Enforce each declared decision and mission budget. Report per-decision and mission median, p95, p99 and maximum, with memory scope and actual time/space complexity. CPU cycles require valid Jetson PMU measurements, otherwise N/A. Use no computational timers. |
| 6. Simplicity | Number of strategies, parameters, provider requirements and switching paths | Prefer a shared simpler package when higher-priority outcomes are comparable. A combined package must show what it improves. Report Pareto tradeoffs and uncertainty without a weighted score. |

Use fixed matched inputs and rotating run order with master seed `433455` and independent streams. Start with deterministic geometry and protocol controls, then use progressively harder randomized indoor cases. Cover simple rooms and corridors, normal clutter and intersections, then complex layouts with occlusion, uneven terrain, stairs, gaps, multiple elevations, 3D flight and directed transitions. Include static-only, dynamic-only and mixed scenes, with moving obstacles crossing, approaching, occluding, stopping, reopening paths and departing from predictions.

Reuse historical evidence only where source, algorithms, conditions and metrics still apply. Recheck geometry-dependent safety, clearance, completion, cost and switching behavior. Use the versioned 120 development and 40 validation environments, with 80 fresh locked standard and 40 fresh locked OOD environments if provenance confirms they remain unused. Keep paired variants clustered by environment for 95% confidence intervals. Report scenarios × arms, achieved precision and unresolved outcomes. With zero observed failures in 80 or 40 independent environments, one-sided 95% binomial upper bounds are about 3.7% and 7.2% respectively for the sampled distributions. These cohorts cannot establish rare-event performance.

## Baseline evidence

- The historical seven-arm development file has 171 completions across 1,680 arms, all in open-room WALK. Each method completed 24 or 25 of 240 arms. The seven-arm validation file has 0 completions across 560 arms. Neither file includes motion primitives or the two primitive/sampling fallback orders. The validation manifest lists three source hashes. Treat its comparisons as historical diagnostics. See [raw development rows](results/development_all_seven_compacted.jsonl) and [validation manifest](results/validation_all_seven_compacted.jsonl.manifest.json).
- [Historical matrix](results/integrated_stack_v2_current/MATRIX_STATUS.md) records one complete mission among 61 emitted arms. The ticket pilots are useful regression cases. For example, all 14 arms in the level-6 missed-obstacle pilot failed to complete the ticket and returned safe handoffs. Those results used the old footprints. See the [level-6 summary](results/local_ticket_pilot_progressive/development_L06_oracle_diagnostic_fix.jsonl.summary.json).
- [Seed manifest](seed_manifest.json) identifies historical exposed splits and the planned fresh versioned cohorts.
- Baseline retest passed all 83 existing tests with SciPy 1.18.1 and the v2 Stack. The system SciPy 1.11.4 lacked the upstream `Halton(rng=...)` API. Use the compatible dependency without patching upstream.
- Reproduced two defects before changing code. Late feedback from a previous graph could settle an active command with the same numeric IDs. The oracle also accepted mismatched or invalid segment durations, which could skip executed segments or invalidate a dynamic collision check. The fixes preserve ticket graph identity and reject invalid timing records before any audit is counted.
- Updated suite passed 90 tests, including real-Stack graph rollover, a mixed static/dynamic collision check, and five invalid timing cases. Source hash `8cd941b4d7514b8a7baf76b7b6333ccdc94d135a8229f704e1d179965bd7f736`. No final held-out dataset was opened.
- Checked the Stack, native Global Planner header, V5 and Graph Generation entry point against their files in the supplied v2 ZIP. All four SHA-256 hashes match.
- The drawing geometry uses a synthetic WALK support-plane and FLY center reference. TAKEOFF and LAND have explicit separately supplied synthetic bounds; missing bounds refuse transitions. The screenshots establish endpoint dimensions only. See the [geometry fixture](local_planner/scenarios.py).
- Earlier full suite after the envelope, sensor and feedback timing changes passed 108 tests. Additional regressions reproduce and fix provider outages and the observed-free partition seam. Targeted geometry suite then passed 19 tests.
- The corrected sensor diagnostic [56 arms](results/m4_geometry_randomized_diagnostic/sector_corrected.jsonl) had no completed route missions. The sole open-room environment encountered an unknown execution outcome without a confirmed stop. The other unresolved outcomes require further evidence and algorithm work. This source predates the partition seam repair, so it is diagnostic evidence.
- Actual dimension-aware Stack integration [six-case summary](results/m4_geometry_integrated_v2/summary.json) qualified two unobstructed panoramic fixture runs and one moving-obstacle run with scheduled refresh and rotation unavailable. Rotation enabled with a mover remained unresolved. All six reported zero unsafe approvals, execution collisions and unverified sweeps.
- The initial complete-observation package study reproduced a numerical partition defect: a directly oracle-clear static detour was refused by every tested candidate. The targeted regression reproduced the defect and passed after repairing single-representable-step seams. The earlier incomplete matrix is retained for diagnosis. A fresh comparison uses [compare_controlled_packages.py](scripts/compare_controlled_packages.py). Final primary, fallback and switching selection remain open.

## Release audit

The independent release audit used a clean Local Planner copy, without upstream code for 43 public-interface tests, and the separately imported exact v2 Stack for four fresh mixed-mode tests (validation indices 11 and 12, both rotation settings). All four completed with independent full coverage and zero safety or dispatch violations. The full clean-copy suite passed 177 tests. The release archive excludes upstream components. Its BLIND_AUDIT.md and results/release_audit contain the test evidence.

## Current development checkpoints

### Autonomous rotation and mixed-mode qualification

- The selected package runs on the actual v2 Stack using bounded simulated observations at the launch and at confirmed executed poses. The mixed-mode fixture represents an indoor unsupported-floor gap with unobstructed air above it. The mapper can nominate observed viewpoints, and the upstream permission provider grants a crossing only after a fully observed unsupported band proves crawling cannot cross. It checks the complete directed takeoff, flight and landing route against current observed evidence and V5 weights. No external survey, hidden destination or oracle geometry enters the planner. Synthetic sensor height, clearance, motion and transformation inputs remain fixture assumptions.
- The first targeted gap campaign completed the forward-only corridor and two rotation-off gaps. Rotation-enabled flight originally stopped after a graph revision withdrew the remainder of the authorized route. Revalidated the directed remaining airborne route against the updated observed graph, preserving the previously authorized crossing and landing requirement. Its regression verifies a continuation cannot infer a missing LAND edge or a second TAKEOFF. The corrected nominal gap reached full coverage and landed.
- [First randomized validation pair failures](results/m4_geometry_integrated_autonomous/paired_validation_1_on.json) and [rotation-off pair failure](results/m4_geometry_integrated_autonomous/paired_validation_2_off.json) exposed a stale satisfied landing target and a missing directed landing publication. The [same-layout target fix](results/m4_geometry_integrated_autonomous/diagnosis_validation_1_on.json) and [same-observation map origin alignment retest](results/m4_geometry_integrated_autonomous/diagnosis_validation_2_off_pad1.json) both completed. The map-origin test adds an explicitly unknown padding column, changes no physical coordinates and reveals no additional cells. A fixed alternate grid origin also omitted landings on other cases. The bounded retry uses an alternate origin only at a ground terminal state after an observed sealed gap lacks an authorized crossing. It creates a distinct graph namespace and reanchors the current confirmed pose without teleporting or supplying hidden truth. Rotation and motion constraints remain unchanged.
- Independent continuous forward-axis visibility bounds under the supplied simulated support-radius and no-reverse, no-rotation model certify that zero further cells are observable in the original [clutter and multiroom rotation-off controls](results/m4_geometry_integrated_autonomous/rotation_off_residual_support.json). The 0.0625 m maze check found a remaining potentially visible cell. Retested at 0.03125 m resolution from the original launch, with no additional environmental knowledge. The [fine maze trace](results/m4_geometry_integrated_autonomous/fine_maze_rotation_off.jsonl) reached x=1.78125 m in 37 forward moves. [Its independent bound](results/m4_geometry_integrated_autonomous/fine_maze_rotation_off_residual.json) certified zero remaining potentially visible free cells up to the optimistic supported x=1.78409 m. These are classified capability-limited exploration outcomes and do not prove the cells would be unreachable under an alternative controller capability.
- The harness records actual dispatch identity, movement, executed prefix, durations, V5 costs, and independent sweep verdicts. An executor outage invalidates the confirmed pose and results in an unresolved stop. Earlier and unsuccessful development rows are preserved for diagnosis. No final locked mission evaluation was executed. The release audit identified and repaired an earlier regression that instantiated these reserved environments in memory to check their sizes; no locked result was used in candidate selection.
- The [final matched-source qualification](results/m4_geometry_integrated_autonomous/qualification_summary.json) passed every predeclared check on 14 deterministic controls and four fresh validation layouts paired across both rotation settings (22 actual runs). Seventeen missions completed and five attained their expected classified stops. All four fresh layouts had full coverage and landed in both rotation settings. Safety, dispatch and pricing failure totals were all zero. The mean paired V5 difference (rotation on minus off) was 7.5893 with a paired bootstrap interval [6.9880, 8.3088], n=4. The small layout count limits generalization. Python peak allocation median was 3,408,392 bytes, p95 4,934,021 bytes, p99 and maximum 5,272,260 bytes. The JSON report includes separate named operation distributions, coverage, executed costs, repeats and backtracking. No computational timers or estimated cycles were used. The complete regression suite passed [134 tests](results/m4_geometry_integrated_autonomous/final2_pytest.log). The 111 upstream source/support files again matched the v2 ZIP.

- Corrected an incremental input leak in the simulation harness. Previously it masked occupancy while publishing full floor elevations. The regression checks that an unobserved elevation is NaN, and the hidden truth grid is preserved for the oracle. Each integrated run now records map/graph revisions, unknown-cell counts and node/edge counts.
- On the frozen clutter floorplan, lowering the supplied simulated localization bound from 120 mm to 25 mm per axis reduced the conservative graph radius from about 0.499 m to 0.365 m. With rotation available the actual Stack completed 69 moves and observed every free cell. With rotation unavailable it ended `NO_REACHABLE_TARGET` with 181 free cells unobserved. This is a sensor and clearance sensitivity result on the same layout. See [raw clutter runs](results/m4_geometry_integrated_aligned_v2/precision_clutter.jsonl).
- On the same 25 mm profile, the original integrated viewpoint logic left 190 multiroom and 405 maze free cells unobserved with rotation available. A separate oracle found a reachable observation witness in the maze. An observed-only mapping fixture now proposes viewpoints through the existing Stack target interface. The native Global Planner still chooses destinations and routes. Its 0.125 m lattice variant reached 43 movements in the maze and reduced the unseen count to 345. See [multiroom](results/m4_geometry_integrated_aligned_v2/precision_multiroom.jsonl), [maze](results/m4_geometry_integrated_aligned_v2/precision_maze_bottleneck_dead_end.jsonl), and [lattice maze](results/m4_geometry_integrated_aligned_v2/mapping_lattice_maze_bottleneck_dead_end.jsonl).
- The alternate multiroom lattice diagnostic reproduced an envelope refusal on two rotations at the same confirmed pose. The independent reachability audit found a rotation-containing route from that pose. Refined the observed-envelope collision check to discard corner overlaps outside the circle enclosing all yawed body corners. The regression pairs a bounding-box false block with an intermediate-angle collision control. Both static obstacles and unknown regions still block sweeps that intersect the tightened bound.
- Two [independent passage witnesses](results/m4_geometry_integrated_aligned_v2/independent_passage_witnesses.json) verified explicitly directed crawl/rotate crossings in the original multiroom and maze geometry against floor support and the drawing-based swept bodies. The witnesses use hidden truth, serve as diagnostics, and are withheld from the Global and Local Planners. They establish feasible simulated crossings with rotation, even when the incrementally published graph and observation process fail to supply a usable route.
- The [cheaper-flight execution](results/m4_geometry_integrated_v3/incremental_cheaper_flight_executed.json) began with one bounded launch scan and then received four further survey packets of bounded, occluded observations. The independent evaluator retained hidden truth. At the qualifying fifth map and fifth graph revision, 22 ground cells and 6,172 air voxels were unknown. The lowest verified route quotes on the observed graph were 32.9401 V5 for crawling and 22.6777 V5 for flight including takeoff and landing. The unchanged native Global Planner selected the flight route. Fifteen movements reached the target, including one directed takeoff, three flight segments and one directed landing. Their executed quote total was 23.4566 V5. Every movement passed the independent swept check. The mission received eleven map and graph revisions and ended with 21 ground cells and 5,157 air voxels still unknown. This is a route-policy qualification with an external simulation survey; autonomous exploration coverage is a separate gate.
- The [incremental permission-denied control](results/m4_geometry_integrated_v3/incremental_cheaper_flight_denied.json) received the identical five survey packets and route prices. The first native command used a rotation and no flight references. This control stops after one command. The earlier developmental [staging attempt](results/m4_geometry_integrated_v3/incremental_cheaper_flight.json) withheld flight because its 0.65 m minimum staging clearance excluded the upstream 0.625 m staging height. The qualifying 0.55 m minimum is a documented simulation capability with the same separately supplied swept transformation bounds.
- After the tighter swept-evidence check, the [clutter retest](results/m4_geometry_integrated_aligned_v2/precision_clutter_radius_retest.jsonl) reproduced complete coverage and 69 movements in the 25 mm rotation-enabled fixture. Rotation-unavailable behavior remained 23 moves, 181 unseen cells and `NO_REACHABLE_TARGET`. The suite passed 127 tests at this checkpoint.
- The [controlled geometry retest](results/m4_geometry_controlled/incremental_checkpoint_geometry_retest.summary.json) ran three development environments across the three leading packages and two rotation settings. All 18 arms completed with zero unsafe approvals, execution collisions or unverified sweeps. The fixtures isolate local route behavior from incremental map discovery.
- With a denser graph profile, an in-body simulated observation offset of 0.175 m and launch at y = 0.4375 m, the rotation-enabled [multiroom](results/m4_geometry_integrated_aligned_v2/mapping_mounts_multiroom.jsonl) reached 63 movements with 136 unseen cells and the [maze](results/m4_geometry_integrated_aligned_v2/mapping_mounts_maze_bottleneck_dead_end.jsonl) reached 37 movements with 333 unseen cells. The native Global Planner stopped both with zero local handoffs and zero oracle failures. These fixture changes preserve the original obstacles. Grid extents and virtual sensor mounting are simulation inputs. Cell observations still arrive in occlusion-limited patches.
- At 0.0625 m map resolution and the 8 mm simulated localization bound, the resource-efficient graph still exhausted all reachable observation targets. The exact [maze replay](results/m4_geometry_integrated_aligned_v2/terminal_observed_replay_maze_bottleneck_dead_end.json) rebuilt 32 publications. Its graph reached x = 1.0801 m even though the published map certified floor support along a straight movement into the first passage. The resource-efficient graph had no new targets. The existing dense profile, supplied the same terminal observed map and confirmed pose, exposed 277 reachable viewpoints and reached x = 1.78125 m. The [multiroom replay](results/m4_geometry_integrated_aligned_v2/terminal_observed_replay_multiroom.json) rebuilt 46 publications. It had 12 nominated viewpoints, zero reachable, before the dense profile exposed 981 reachable viewpoints. No hidden truth was supplied to either graph provider for the comparison.
- The staged continuation reuses the executed movement and bounded sensor history of each verified prefix, then starts a new graph namespace from the same confirmed pose and reconstructed observed map. The simulation caller changes only the Graph Generation profile. The Local Planner retains the same ticket and Motion Control contracts. A vectorized mapping-fixture visibility check uses the same rays as the slower sensor reference, verified by regression. The suite passed 128 tests after that change.
- Full free-cell coverage completed in both staged rotation-enabled cases. [Multiroom](results/m4_geometry_integrated_aligned_v2/mapping_resume_functional_multiroom.jsonl) covered 2,880 of 2,880 free cells over its 45-move prefix and 53-move continuation. [Maze](results/m4_geometry_integrated_aligned_v2/mapping_resume_functional_maze_bottleneck_dead_end.jsonl) covered 2,736 of 2,736 over its 31-move prefix and 104-move continuation. The actual Stack received further censored publications as the robot moved. Neither continuation recorded unsafe approvals, collisions, unverified execution, or local replan requests. The retained rotation-unavailable controls still ended with no reachable target under their supplied motion restrictions.
- The dense functional continuations keep operation counts and process RSS. Python allocation tracing is disabled for that diagnostic, so Python peak fields are null. Earlier incomplete tracing attempts retain their manifests and are excluded from completion comparisons. The 129-test suite passed with the graph-resume regression.
- In the [paired finalist continuations](results/m4_geometry_integrated_aligned_v2/finalist_resume_summary.json), all six arms completed with identical per-layout native tickets, map and graph publications, Local and Global Planner operation counts and V5 costs. Multiroom used 17.6153 V5 over 98 movements including its shared prefix. Maze used 18.7812 V5 over 135 movements including its prefix. The [12-arm mixed-WALK retest](results/m4_geometry_controlled/incremental_checkpoint_mixed_walk_retest.summary.json) reproduced the rotation-unavailable recovery advantage. The single primitive generator completed 4/4, while each two-generator order completed 3/4. There were zero recorded unsafe approvals, collisions or unverified sweeps. Select the simpler package on this evidence. Two deterministic integrated environments cannot establish statistical superiority across unseen floorplans.
- The final source audit compared 111 executing upstream source and supporting files against their counterparts in the supplied v2 ZIP. All 111 matched byte for byte. The [selected entry-point flight rerun](results/m4_geometry_integrated_v3/incremental_cheaper_flight_selected.json) executed the same 15 native commands, with the same V5 quotes and 11 incremental publications as the qualified route.
- The [selected-package permission denial](results/m4_geometry_integrated_v3/incremental_cheaper_flight_selected_denied.json) reproduced the five preflight map and graph publications and both V5 route prices. It withheld flight and executed the first ground command before its one-command budget ended. The [final regression suite](results/final_verification_logs/selected_package_pytest.log) passed all 130 tests.

- The full regression suite passed 114 tests before the optional stationary-hold and two new fallback-order additions. Later focused body, fallback and versioned-split tests passed 36 cases with the v2 V5 source on the import path.
- Fixed missing classification of Motion Controller capability and authorization outages. Fixed executed-motion V5 accounting for a successful prefix followed by stale feedback. The actual executed segment weights now come from an independent V5 evaluation adapter, with a cost breakdown by movement type and separate evaluation operations. See [counter definitions](COUNTER_DEFINITIONS.md).
- A new unit-level Stack adapter test verifies the first authorized edge is the only resolved reference and identical normalized inputs give identical local decisions despite different advisory route suffixes.
- [Aligned ground configuration controls](results/m4_geometry_integrated_aligned_v2/summary.json) supplied the original Stack with the drawing-based horizontal circumscribed radius plus the explicitly simulated pose and obstacle margins. Five of six integrated runs completed, including the moving-obstacle control with rotation enabled and unavailable. The forward-only sensor control generated no valid initial anchor. This changes caller configuration in simulation only; the upstream source remains unchanged. The original smaller upstream footprint admitted a pose near the wall that did not have sufficient clearance for the subsequent turn.
- [Clutter, multiroom and maze runs](results/m4_geometry_integrated_aligned_v2/indoor_matrix_explicit_launch.jsonl) used the aligned configuration and a common explicit fixture launch at (0.625, 0.625) m. Six runs, both rotations for each map, ended unresolved or no reachable target. They emitted zero unsafe approvals, execution collisions, unverified sweeps and local global-replan requests. The Global Planner provided the terminal state before the conservative full free-cell coverage certificate was met. Local algorithm suitability alone cannot resolve these upstream route/coverage outcomes.
- [Wait strategy comparison](results/m4_geometry_controlled/wait_strategy_walk.jsonl) contains 16 paired arms on one fully observed mixed WALK route, including both rotation settings. The no-wait profiles completed 4/8 and the optional hold profiles completed 6/8. Deterministic sampling and motion primitive search gained the rotation-unavailable completion; the two primitive/continuous orders did not. No unsafe approvals, collisions or unverified executed sweeps were observed in these arms. This is one environment, not a statistical selection.
- The first seven partially observed randomized environments and the repeated partition-corrected 56-arm local route matrix did not complete a mission. This motivates a fresh development scan, rather than opening final locked sets. Keep the 80 standard and 40 OOD locked environments unopened until the selected configuration qualifies.

- The [12-method controlled comparison](results/m4_geometry_controlled/partition_fixed_all_methods.jsonl) completed 141 of 192 local route arms. The [WALK tuning](results/m4_geometry_controlled/recovery_tuning_walk.jsonl) and [FLY tuning](results/m4_geometry_controlled/recovery_tuning_flight.jsonl) completed 23/32 and 24/32 respectively. All three recorded zero unsafe approvals, execution collisions and unverified sweeps. These are fully observed simulation fixtures.
- The fresh paired `package_validation_v1` comparison executed 8 environments × 6 packages × 2 rotation settings. It completed 73/96 local routes. Motion primitives with exact cached checks, longest-prefix-first and controller-authorized dynamic observation waits reached 16/16. Both deterministic-sampling orders reached 15/16, continuous sampling followed by primitives reached 14/16, the hybrid portfolio reached 9/16, and global replan-only reached 4/16. With rotation unavailable, the primitive completion advantage over each deterministic combination was 12.5 percentage points, with a paired bootstrap 95% interval of 0–37.5 points across eight environments. With rotation enabled, all three reached 8/8. Primitives and primitive-first/deterministic-second had identical V5 costs on all 15 paired successes. The small comparison keeps all three in contention. See [fresh summary](results/m4_geometry_controlled/fresh_combined.summary.json) and the [raw static WALK and transition](results/m4_geometry_controlled/fresh_static_transition.jsonl), [mixed WALK](results/m4_geometry_controlled/fresh_mixed_walk.jsonl) and [mixed FLY](results/m4_geometry_controlled/fresh_mixed_flight.jsonl) rows.
- Rotation-price fixtures at 0.25 and 0.75 produced the same completion ordering as the nominal condition on the two tested WALK packages: primitives 4/4 and deterministic-first 3/4 at each price. V5 source and defaults were preserved. Archived graph replay confirmed that changing the simulated rotation price can change the authorized native route choice. One cheaper-flight fixture switched to crawling at 0.25 and to flight at 0.50 and 0.75. See [low-price routes](results/m4_geometry_controlled/sensitivity_low.jsonl), [high-price routes](results/m4_geometry_controlled/sensitivity_high.jsonl), and [archive sensitivity](results/m4_geometry_integrated_v3/saved_flight_filtered_sensitivity.json).
- The [archived flight replay](results/m4_geometry_integrated_v3/saved_flight_filtered_replay.json) used unchanged native pricing and route selection on two saved v2 graph instances, using an independent body oracle to remove invalid edges for evaluation. Both flight-policy cases and both negative controls chose the expected movement. With an additional conservative evidence-envelope filter, both crawl-infeasible instances reached the target through a directed takeoff, flight and landing, both crawl-cheaper controls reached the target by crawling, and both authorization-denied instances refused flight. At nominal price the two cheaper-flight instances had no complete crawl or flight path after the conservative filter. See [target execution replay](results/m4_geometry_integrated_v3/saved_flight_execution_envelope_replay.json). Archived route execution does not verify autonomous coverage or live flight.
- An independent residual observation search checked supported graph edges and body sweeps in the [clutter development trace](results/m4_geometry_integrated_aligned_v2/remaining_observation_clutter.jsonl). With rotation enabled, it found no safe graph vantage exposing the last 11 free cells within 256 examined states. With rotation disabled, the final permitted graph had one reachable state and no remaining-cell witness for the 181 missed cells. These are bounded findings on the current graph.
- Verified the executing Stack, native Global Planner header, V5 implementation and Graph Generation entry point against the v2 ZIP again. All four SHA-256 hashes match. The live Motion Controller contract and the complete mechanical transformation profile remain open.
- Ran twelve paired actual-Stack WALK diagnostics across clutter, multiroom and maze. An optional sensor fixture added interior observations along independently audited, same-mode executed segments. The additional 7–112 scans in moving runs left the move count, terminal status and missing free-cell count unchanged under each paired condition. With rotation enabled the missed counts were 11, 275 and 405 respectively. With rotation unavailable they were 181, 354 and 451. The latter maze runs had no executed movement. Zero unsafe approvals, execution collisions and unverified sweeps were recorded. See [clutter and multiroom](results/m4_geometry_integrated_aligned_v2/traversed_sensor_clutter_multiroom.jsonl) and [maze](results/m4_geometry_integrated_aligned_v2/traversed_sensor_maze.jsonl).
- The same leading package completed all four [open-room controls](results/m4_geometry_integrated_aligned_v2/traversed_sensor_open_room_memory_verified.jsonl), crossing the two rotation settings with endpoint and traversed-path sensing. Both sensor fixtures took 33 movements with rotation and 19 without rotation. All four verified full observed coverage and recorded zero unsafe approvals, collisions and unverified sweeps. The runs use the corrected integrated memory counter.
- The 0.75 m [centerline corridor fixture](results/m4_geometry_integrated_aligned_v2/centerline_corridor_memory_verified.jsonl) produced no graph anchor in either rotation configuration. The conservative circular footprint used by this fixture is approximately 0.499 m in radius. The configured diameter exceeds the corridor width even on its centerline. This establishes a simulation clearance limitation. The physical robot's ability to crawl through that corridor remains unverified.
- Reproduced an integrated memory measurement defect with a temporary 24 MiB setup allocation. The old value reported only 5.68 MB after a per-decision peak reset. The harness now retains maximum traced allocation across intervals, including graph setup. Preserve earlier route and oracle evidence, and exclude earlier smoke-run memory values from current memory comparisons. The integrated regression verifies the corrected scope. See [counter definitions](COUNTER_DEFINITIONS.md).
- Reproduced a local wait integration defect. The simulation harness sent `DEFERRED` when the Local Planner returned an authorized stationary evidence wait, dropping the active Global Planner ticket. The harness now audits the stationary interval, advances the synthetic observation clock and retries the same still-authorized ticket up to four times before the existing global handoff. The adapter revalidates graph and active command identity against the unchanged Stack before retrying.
- [Paired integration recovery](results/m4_geometry_integrated_wait_recovery/summary.json) completed all four WALK missions with a moving obstacle and zero unsafe approvals, execution collisions or unverified sweeps. With rotation unavailable, the enabled profile held twice for four simulated ticks on the same execution ID and made zero global replan requests. The disabled profile made eight global replan requests and both completed 19 movements. With rotation enabled, both completed 33 movements without a hold or a replan. This compares one simulated environment across two configurations.
- A separate [near-launch crossing](results/m4_geometry_integrated_aligned_v2/near_launch_crossing_recovery.jsonl) with rotation unavailable reproduced the result on the first native command. The no-wait arm completed with four global replans. The wait arm completed with two four-tick holds on the first execution ID and zero global replans. Both completed 19 movements and reported zero unsafe approvals, collisions and unverified execution.
- The final source at this checkpoint passed 124 tests, including regressions for interior scans using only audited prefixes, shortest-arc rotation, skipping intermediate scans during mode transformation, retained setup memory peaks and preserving an active native ticket across a local observation wait.

### Reproduction

Autonomous mixed-mode qualification (from the Local Planner root with Python 3.12, SciPy 1.18.1, NumPy 2.6.0 and the adjacent v2 source on `PYTHONPATH`):

```bash
out=results/autonomous_reproduction
mkdir -p "$out"
for case in straight_off gap_off gap_on gap_denied_off long_gap_off \
  gap_invalid_land_off gap_partial_takeoff_off straight_partial_off \
  straight_cancel_off straight_rejection_off straight_rejection_on \
  straight_feedback_off straight_outage_off gap_mixed_off; do
  python scripts/qualify_autonomous_integrated.py --case "$case" \
    --origin-padding-cells 1 --output "$out/final2_$case.json" || exit 1
done
for i in 7 8 9 10; do
  if (( i % 2 )); then rotations='on off'; else rotations='off on'; fi
  for rotation in $rotations; do
    python scripts/qualify_autonomous_integrated.py --case "gap_$rotation" \
      --cohort validation --random-index "$i" --origin-padding-cells 0 \
      --output "$out/fresh2_validation_${i}_${rotation}.json" || exit 1
  done
done
python scripts/summarize_autonomous_qualification.py "$out" --output "$out/qualification_summary.json"
python -m pytest -q -rs tests
```

From the Local Planner root in WSL, using the extracted v2 Stack as the adjacent directory:

```bash
python3 -m venv --system-site-packages /tmp/m4lp-mission-venv
/tmp/m4lp-mission-venv/bin/python -m pip install "scipy==1.18.1" "numpy==2.6.0"
export PYTHONPATH="$PWD:$PWD/../M4_Integrated_Upstream_V2_exec"
/tmp/m4lp-mission-venv/bin/python -m pytest -q -rs tests
python3 scripts/summarize_controlled_packages.py \
  results/m4_geometry_controlled/fresh_static_transition.jsonl \
  results/m4_geometry_controlled/fresh_mixed_walk.jsonl \
  results/m4_geometry_controlled/fresh_mixed_flight.jsonl \
  --output results/m4_geometry_controlled/fresh_combined.summary.json
/tmp/m4lp-mission-venv/bin/python scripts/qualify_m4_geometry_integration.py \
  --aligned-ground-graph --compare-local-wait --method motion_primitive_search \
  --output results/m4_geometry_integrated_wait_recovery_reproduction
/tmp/m4lp-mission-venv/bin/python scripts/qualify_incremental_cheaper_flight.py \
  --output results/m4_geometry_integrated_v3/incremental_flight_reproduction.json
/tmp/m4lp-mission-venv/bin/python scripts/qualify_incremental_cheaper_flight.py \
  --deny-flight --decisions 1 \
  --output results/m4_geometry_integrated_v3/incremental_flight_denied_reproduction.json
/tmp/m4lp-mission-venv/bin/python scripts/replay_observed_passage.py \
  results/m4_geometry_integrated_aligned_v2/mapping_fine_sparse_maze_bottleneck_dead_end.jsonl \
  --output results/m4_geometry_integrated_aligned_v2/terminal_maze_replay_reproduction.json
for family in multiroom maze_bottleneck_dead_end; do
  /tmp/m4lp-mission-venv/bin/python scripts/run_geometry_indoor_matrix.py \
    --families "$family" --rotation enabled --profile efficient_dynamic_wait \
    --methods motion_primitive_search primitive_then_deterministic_sampling \
      deterministic_sampling_then_primitive \
    --localization-limit-m .008 --mapping-viewpoints --graph-profile A \
    --ground-resolution-m .0625 --sensor-offset-m .175 --launch-xy .625 .4375 \
    --max-decisions 320 --skip-python-allocation-tracing \
    --resume-from "results/m4_geometry_integrated_aligned_v2/mapping_fine_sparse_$family.jsonl" \
    --output "results/m4_geometry_integrated_aligned_v2/finalist_reproduction_$family.jsonl"
done
```

For the near-launch crossing, use the same WSL environment and run the two
profiles below. The synthetic mover starts at `(1.04, 1.50, 0.12)` m and moves
along positive y at `0.07 m/s` through tick 52. Its radius is `0.05 m`.

```bash
/tmp/m4lp-mission-venv/bin/python - <<'PY'
from dataclasses import replace
from local_planner.contracts import DynamicTrack
from local_planner.scenarios import M4_DRAWING_GEOMETRY
from scripts.integrated_mission_smoke import run_full_mission

truth = DynamicTrack("launch_crossing", (1.04, 1.5, .12), (0., .07, 0.), .05, 0., 0, 52)

def observe(pose, tick):
    if tick >= 52:
        return ()
    position = tuple(x + velocity * tick for x, velocity in zip(truth.position, truth.velocity_mps))
    return (replace(truth, position=position, observed_at_tick=tick,
                    valid_through_tick=min(52, tick + 12)),)

for wait in (False, True):
    row = run_full_mission("open_room", "motion_primitive_search", rotation_enabled=False,
        can_stop=True, max_decisions=96, robot_geometry=M4_DRAWING_GEOMETRY,
        panoramic_observation=True, dynamic_truth=(truth,), dynamic_observer=observe,
        dynamic_observation_ticks=tuple(range(1, 65)), aligned_ground_graph=True,
        planner_params={"reuse_segment_checks": True, "longest_prefix_first": True,
                        "dynamic_wait_enabled": wait})
    print(wait, row["outcome"], row["moves"], row["global_replans"])
PY
```

## Further exact-sweep efficiency qualification

Steps 9–11: the second bounded-cache optimization produced identical decisions
in 64 paired laptop measurements and reduced median cycles by 26.11%. The
2,400 old/new geometry comparisons matched. Both versions completed 32/48
local-ticket attempts with zero unsafe approvals, collisions or unverified
execution. The 16 partial-observation cases were unresolved in both versions.
Three fresh integrated Profile I missions matched dispatches, coverage and
stop states, but none verified complete exploration. Existing acceptance
status for those cases remains open. Local Planner and upstream interfaces,
search limits and safety policy are preserved. Locked sets were untouched.
See PRIMITIVE_OPTIMIZATION_V2.md and the raw paired benchmark evidence in the
integrated optimization worktree for measurements and reproduction.


## Final Graph Generation integration

Steps 9–11: exact dynamic sweep optimization preserved all 64 paired decisions and the 32/48 local-ticket completion count. Verified Profile I room-loop completion and mixed-clutter completion with rotation enabled. The original rotation-disabled clutter and obstructed flight crossing remain unresolved. The final graph source, cycle evidence and open acceptance gaps are documented in [the integration report](../FINAL_GRAPH_INTEGRATION.md). Locked sets were untouched.


## Local Planner performance follow-up

Steps 9–11: retained the exact sweep-allocation optimization after 64 paired decisions and 48 paired local missions. The fresh 144-mission method comparison retained Motion Primitives A* and the Global Planner fallback. The separate A* loop trial was excluded after its p95 and total cycles increased in an interleaved repeat. Upstream final-graph source and locked datasets were untouched. See [performance and acceptance evidence](PROFILE_I_LOCAL_OPTIMIZATION.md).


## Final Local Planner optimization pass

Steps 9–11: reduced median laptop decision cycles by 14.3% and observed maximum by 13.2%. All 48 matched local missions and eight matched incremental Profile I integrated missions preserved functional results. Five additional packages were compared and the original A* plus Global Planner fallback retained. Upstream graph, V5 and native routing source and locked sets untouched. Two original integrated blockers remain open. See [final optimization evidence](FINAL_LOCAL_OPTIMIZATION.md).


## Rescue mission termination follow-up

Full mission qualification has no default decision-count limit. The uncapped room loop and rotation-enabled mixed clutter completed. Maze stopped with no reachable target; the independent graph witness found no remaining safely reachable observation on the reconstructed graph. Human-size exclusion uses an explicit conservative simulation proxy and independently certified solid geometry, with separate raw and rescue-relevant coverage. Graph Generation, V5, native Global Planner, Local Planner safety and locked sets are preserved. See [mission stop and rescue-relevance policy](RESCUE_MISSION_TERMINATION.md).

## Fixed-heading capability and terminal recovery follow-up

| Step | Status and evidence |
| --- | --- |
| 1. Interfaces | Verified existing directed Global Planner tickets and Motion Control authorization. |
| 2. Constraints and safety | Corrected rotation-disabled WALK to straight forward motion, with independent simulated provider validation. |
| 3. Obstacle representation | Incremental observed grids, static/dynamic obstacles and full body swept checks retained. |
| 4. Primary | Motion Primitives A* retained from previous matched comparison. |
| 5. Fallback | Global Planner replanning retained; invalid detour search skipped when steering unavailable. |
| 6. Activation | Safe straight prefixes, wait and fallback still use current explicit capabilities. |
| 7. Recovery | Added development edge-interior observation targets and independently certified flight-return authorization. |
| 8. Execution feedback | Confirmed pose reanchor and existing stale/duplicate/partial/cancellation handling retained. |
| 9. Optimization | 64 actual laptop cycle measurements per version, 48 parity matches for other movement cases. |
| 10. Validation | 194 integrated tests passed (including three new fixture tests); obstructed-flight coverage passed (10559/10559), maze coverage remains open. |
| 11. Integration | Current final-graph source and Profile I intact; physical transition/controller acceptance remains open. |

See [Profile I recovery and fixed-heading qualification](../PROFILE_I_RECOVERY.md).

## Final maze recovery evidence

| Step | Current status |
| --- | --- |
| 1. Interfaces | Confirmed native directed movement tickets, optional observation request, confirmed source feedback and existing Motion Control authorization. |
| 2. Constraints and safety | Dimension-aware swept geometry, uncertainty-expanded rotation certificates and fixed-heading WALK rules retained. |
| 3. Obstacles | Incremental observed static and dynamic obstacle evidence retained. |
| 4. Primary | Motion Primitives A* retained. |
| 5. Fallback | Global Planner replan retained. |
| 6. Activation | Capability-gated blocked-rotation recovery and safe partial movement. |
| 7. Recovery | Weighted directed observation approaches, reanchoring and source-confirmed deferral. |
| 8. Feedback | Partial, stale, duplicate, rejection and cancellation regressions retained. |
| 9. Optimization | Actual Windows process cycles recorded, including cost of newly successful recovery. |
| 10. Validation | 198 standalone tests, 256 integrated tests and 36 subtests. Maze reachable coverage 1784/1784 and authorized flight 10559/10559 with zero unsafe approvals, collisions or unverified dispatches. |
| 11. Integration | Final-graph Profile I and V5 unchanged. Physical provider qualification remains open. |

Maze raw coverage 1784/2075; 291 unobservable cells independently certified. Native terminal NO_REACHABLE_TARGET. The straight-only clutter remains limited by its supplied physical movement options. Locked sets remain untouched.
