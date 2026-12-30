# Counter definitions

All operation counters count calls or discrete loop work. No duration is inferred from a counter. Counters from different owners remain separate.

The optimized primitive search reports `primitive_sweep_cache_hits` for
geometry verdicts reused within one immutable decision. Dynamic-track or
untracked-motion evidence keeps the exact duration and start time in its key.
`envelope_coverage_regions_intersecting` counts evidence regions that pass the
expanded-face broad-phase check and require a temporary expanded box.
Native `scc_edges` counts one traversal of each reachable edge per coverage
analysis; previous versions counted two traversals. Neither counter denotes a
hardware clock cycle.

## Local Planner

| Counter | Definition |
|---|---|
| `decisions` | Local Planner `plan()` calls. |
| `sampled_paths` | Deterministic side/vertical paths constructed. |
| `continuous_rng_streams`, `continuous_seeded_samples`, `continuous_sampled_obstacles`, `continuous_duplicate_paths`, `continuous_output_paths` | Per-decision deterministic stream derivations, continuous draws attempted, observed blockers used by those draws, duplicate paths, and unique sampled paths. The stream seed is derived from master seed, the stable continuous-sampling arm key, ticket identity/poses/revisions, and evidence revisions/tick. |
| `primitive_search_calls`, `primitive_state_expansions`, `primitive_heap_pushes`, `primitive_edges_checked`, `primitive_edges_rejected`, `primitive_goal_candidates`, `primitive_output_paths`, `primitive_expansion_limit_hits`, `primitive_capability_rejects` | Bounded A* searches, expanded lattice states, frontier insertions, simulated translation/goal-connector checks, evidence/capability rejections, complete target connections, returned paths, expansion-budget hits, and missing mode/capability rejects. |
| `fallback_stage_calls`, `fallback_stage_empty`, `fallback_stage_provider_rejected`, `fallback_selected_*` | Stage attempts for the two ordered primitive/sampling arms, stages with no safe candidates, stages whose safe candidates were all rejected by Motion Control, and the stage that supplied an accepted trajectory. |
| `mpc_search_calls`, `mpc_control_alphabet_size`, `mpc_control_sequences`, `mpc_model_rollouts`, `mpc_model_steps`, `mpc_rollout_swept_checks`, `mpc_rollout_swept_rejects`, `mpc_terminal_evaluations`, `mpc_beam_states_retained`, `mpc_first_action_candidates`, `mpc_duplicate_first_actions`, and `mpc_*_rejects` | Bounded kinematic MPC searches, available control symbols, evaluated sequences and model steps, model rollouts, predicted segments checked against evidence, terminal evaluations and retained beam states, submitted first-step candidates, duplicates, and model, capability, ticket, or stop failures. The selected `mpc_model_variant` is stored in the run manifest and result row. |
| `teb_bands`, `teb_iterations`, `teb_obstacle_terms` | Elastic bands seeded, optimizer iterations executed, and obstacle/segment objective terms evaluated. |
| `orca_constraints`, `orca_velocity_checks`, `orca_tangent_candidates` | WALK velocity half planes and candidate velocities checked; shared geometric tangent paths retained after VO candidate generation. |
| `vo_flight_velocity_checks`, `vo_flight_track_constraints` | FLY velocity candidates checked and candidate-to-track relative-motion constraints evaluated over the VO horizon. |
| `dwa_controls`, `dwa_simulated_steps`, `dwa_turn_then_translate` | Discrete velocity/yaw controls, rollout steps, and turn/translate paths. |
| `candidate_trajectories` | Complete candidate paths converted to timed trajectories. Prefixes and rotation-to-reobserve candidates have separate counters. `reobserve_unknown_triggers` counts decisions where unknown evidence seeds three fixed alternate headings; `reobserve_heading_candidates` counts those heading seeds. |
| `candidate_kinematic_rejects`, `candidate_evidence_rejects` | Candidate rejection during timing/capability conversion or evidence validation. |
| `strategy_generator_calls`, `adaptive_strategy_*_calls`, `adaptive_selected_*`, `hybrid_generator_calls`, `hybrid_unique_paths`, `hybrid_duplicate_paths` | Strategy stages entered, adaptive strategy stages and successful strategy, portfolio generators called, and portfolio paths retained or deduplicated. |
| `geometry_segments` | Swept segment evidence checks. |
| `known_free_queries`, `unknown_region_checks`, `observed_obstacle_checks`, `dynamic_prediction_checks`, `sensor_geometry_checks` | Individual tests by evidence type. |
| `dynamic_unknown_dilations` | Missed-dynamic unknown regions expanded by the supplied speed and acceleration bounds for the checked open-loop interval. Planner and Motion Control counts stay under their respective owners. |
| `v5_quote_requests`, `v5_priced_segments`, `candidate_quote_comparisons` | Requests sent through the V5 provider, returned V5 edge weights, and priced candidate alternatives compared. |
| `capability_queries`, `authorization_queries`, `authorization_rejections`, `authorized_attempts` | Motion Control contract calls, safe candidate authorization rejections, and accepted submissions. |

## Motion Control provider

`capability_queries`, `authorization_queries`, `execution_calls`, `provider_rejections`, `partials`, `unknown_outcomes`, `cancellations`, `outages`, `reconciliation_calls`, `stale_feedback`, `duplicate_feedback`, and `dynamic_unknown_dilations` count their named provider interactions or evidence checks. A changed capability revision fences previously issued tokens.

## Simulated motion-model provider

`limit_queries`, `rollout_calls`, `requested_control_steps`,
`simulated_control_steps`, `emitted_pose_samples`, and the provider's
`*_rejects` counters belong to the injected kinematic model fixture. Campaign
rows store these as `motion_model_provider_operations`, separately from Local
Planner search counters and Motion Control operations. The model variant is
recorded in both the campaign manifest and MPC result rows.

## Integrated upstream components

- **Observed-map adapter:** `evidence_builds`, `evidence_cells_processed`, `evidence_obstacle_runs`, `evidence_unknown_runs`, `evidence_false_positives` and `evidence_missed_obstacles` count conversion of upstream observed occupancy into typed Local Planner evidence. These are separate from Graph Generation's scan and graph-build work.

- **Graph Generation:** sum the upstream `ground_checks`, `new_safety`, `reused_safety`, `attachment_checks`, `ground_changed`, `air_changed`, reuse and `noop` counters after each actual `Stack.observe` call. These counters do not represent local geometry checks.
- **V5:** `Stack.observe` returns newly priced edge count and cache hit count. Local candidate quotes use separate `IntegratedV5QuoteAdapter` counters.
- **Weighted Graph and Global Planner:** the native Stack `metrics()` values are reported individually, including route choices, route references/extraction, search calls, edge inspections, relaxations, strongly connected component inspections, target checks and edge validations. The actual active graph sizes are returned by `live_sizes()`.

## Independent oracle

`segments_checked`, `static_volume_checks`, `dynamic_volume_checks` and `collisions` belong only to the hidden-truth evaluator. They are never made available to Local Planner candidate generation.

`oracle_diagnostics.hypothetical_direct_route_audit_calls` and
`hypothetical_direct_route_collision_events` identify hidden-truth checks of
the original direct ticket after a local safety handoff. These diagnostic
probes use a separate oracle instance and their collisions are excluded from
mission `oracle_operations.collisions`. `unsafe_approvals` counts collision on an approved
full trajectory; `execution_collisions` counts collision on an executed prefix.
The `hypothetical_direct_route_audits` records retain each probe's poses,
durations, and obstacle IDs for replay.

## Statistics

One standalone decision includes a `LocalPlanner.plan()` call and the resulting
provider execution, feedback/reconciliation and oracle audit. Per-decision local,
provider, V5 and oracle deltas are finalized after that path; partial movement
pricing is assigned to the same decision. Per-decision peak traced bytes covers
the same interval. Mission counters include all decisions and are reported
separately.

The integrated smoke harness samples `decision_peak_traced_bytes` after the
Global Planner and local decision return, before simulated execution and
observation publication. `mission_peak_traced_bytes` retains the maximum
Python-traced allocation over initial graph publication, all decision and
execution intervals, and native metric collection. It excludes the optional
post-mission residual search and does not measure native allocations. Older
integrated smoke rows written before the peak-reset regression fix retain a
last-interval measurement. Use those rows for route and safety evidence.
Functional diagnostics with Python allocation tracing disabled record a null
Python peak. Their operation counters and process RSS remain available.

`LOCAL_OBSERVATION_WAIT` records a verified stationary simulated interval on a
pending native movement. Its executed sweep is counted once. A retry uses the
same ticket and an incremented obstacle observation revision. Global replans
are counted when the ticket is actually deferred, including after the bounded
observation retry budget is exhausted.

`envelope_intervals`, `envelope_coverage_piece_checks`, `envelope_coverage_budget_exhausted`
and `envelope_*_rejects` count bounded yaw sweeps, uncovered-region subdivision,
coverage cap events and rejection causes. `segment_cache_hits` and
`segment_cache_inserts` count within-decision exact reuse. `segment_cache_peak_entries`
is the mission maximum cache cardinality (capacity 4096), a size measure.

`execution_unverified` reports executed trajectory intervals with invalid
timing or no independent clearance certificate. It is a safety gate failure.
`executed_v5_operations` separately counts evaluator calls that price actual
executed segments through upstream V5. `mission_v5_cost_by_movement` retains the
executed WALK, FLY, TAKEOFF, LAND and ROTATE totals. Missing prices produce
`execution_pricing_failures` and an unavailable mission V5 total.

The integrated autonomous harness records one dispatch per native graph
namespace and execution ID. It checks the first authorized edge against the
live graph and observation revision before calling the executor. The
dispatch record preserves executed poses, movements, durations, independent
sweep verdict and actual V5 cost, including interrupted prefixes.
`upstream_alignment_retries` counts alternate map-origin graph publications
after an observed unsupported-floor crossing has no authorized route. The
simulator preserves the confirmed pose and observations, starts a distinct
native namespace, and retains the earlier native operation counters.

For each named counter, report median, p95, p99 and maximum over decisions or
missions, with the sample count. Do not sum unlike operations into a synthetic
workload score. Report traced Python peak bytes separately from process peak RSS
and upstream live structures.

### Second exact-sweep optimization counters

- `envelope_band_cache_hits`: reuse of relative body-envelope interval bounds for the same yaw sweep.
- `envelope_static_interval_cache_hits`: reuse of static evidence verdicts within a single immutable evidence/body search when tracked obstacles are evaluated separately. Dynamic prediction still executes for accepted intervals.
- `envelope_coverage_containment_hits`: successful full containment of a positive-volume swept interval in one known-free box. Existing per-region and piece checks remain counted for the containment proof.
- `known_free_queries`: actual known-free verification calls, excluding cached static interval verdicts.

The three new counters count avoided or shortened computations and must be interpreted alongside the original search-state, edge, and dynamic-prediction counters.

### Exact dynamic separation

`dynamic_axis_clearance_certificates` counts timed swept-interval predictions
where a coordinate separation proves clearance. These are a subset of
`dynamic_prediction_checks`. Indeterminate and tangent cases use the exact
segment-to-box distance. This counter does not measure CPU cycles.
