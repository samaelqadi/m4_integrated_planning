# Implemented Local Planner algorithms and budgets

This inventory describes the current comparison arms. The source remains the
authority for behavior; values below are default parameters in
`local_planner/algorithms.py` and `campaign.py`.

| Arm | Implemented method | Default search / model parameters | Boundary and current optimization state |
|---|---|---|---|
| `teb_style_elastic_band` | Deterministic blocker-side seed paths followed by iterative geometric elastic-band smoothing and observed-clearance shaping | Seed offsets `0.10, 0.25, 0.45 m`; first 3 blockers; at most 16 seeds; up to 18 iterations per seed; six axis perturbations per interior knot; initial step `0.20 m`, halved when unchanged, stop below `0.0125 m` | Geometric candidate method only. It has no time-difference graph and is not the ROS TEB implementation. No performance tuning yet. |
| `deterministic_trajectory_sampling` | Side samples around observed static blockers and dynamic-track boxes; adds vertical samples only when provider says hover is available; validates complete trajectory | 3 first blockers and 3 offsets. WALK: 2 side choices, at most `3 × 2³ = 24` paths. FLY: 2 lateral choices, or 4 directions with authorized hover, at most 24 or 192 paths | Shared candidate source and fallback for other arms. No performance tuning yet. |
| `orca_vo` | WALK: ORCA-style reciprocal half-plane constraints for dynamic tracks and full responsibility for static obstacles. FLY: deterministic 3D velocity-obstacle horizon checks | WALK horizon `2.0 s`, timestep `0.25 s`, 32 circular velocity samples, line projections and pairwise intersections; at most 10 feasible velocity paths plus tangent samples. FLY horizon `0.20–0.75 s`; preferred velocity plus 26 nonzero `{-1,0,1}³` directions and zero velocity when hover is supplied | The FLY branch is a compact 3D VO candidate sampler, not full 3D ORCA. Every path is still checked against the full evidence and swept-volume contract. No performance tuning yet. |
| `dynamic_window` | Bounded speed/yaw controls with finite WALK rollout and full trajectory validation; adds deterministic sampling as a fallback | Up to 3 speed levels × 3 yaw levels = 9 WALK controls; horizon `0.9 s`; 9 rollout steps. FLY adds up to 8 deterministic sample paths. Rotation-capable providers add sampled turn/translate paths | Capability-limited; no reverse or stopping is inferred. No performance tuning yet. |
| `hybrid_portfolio` | Generates candidates from elastic-band smoothing, deterministic geometric sampling, VO/ORCA and dynamic-window methods, then keeps only whole-trajectory-safe paths and ranks them by the exact V5 quote | All four bounded generators; exact duplicate paths are removed; no combined score or arbitrary candidate cap | Shared WALK/FLY implementation. Highest worst-case work and memory among the tested local methods. |
| `adaptive_switching` | Tries strategies in a deterministic order selected from observed static/dynamic evidence and supplied WALK/FLY mode; switches when a strategy has no safe candidate or Motion Control rejects every candidate it generated | Up to four generators in the source-defined order; V5 ranks candidates within one strategy before authorization | Stops at the first provider-authorized strategy. The comparison uses the shared defaults below. |
| `global_replan_only` | Validate the original directed movement and hand unsafe tickets back to the actual Stack/Global Planner | No local alternative search | Baseline. A standalone one-route fixture reports an unresolved handoff because it has no alternate weighted graph. Actual fallback is tested in the Stack matrix. |
| `motion_primitive_search` | Bounded A* over local metric translation primitives; 8 ground-plane directions for WALK and 26 directions for FLY, with exact target connection and full trajectory validation | Step `0.40 m`; search tube `1.20 m`; at most 1,600 expanded states and 4 terminal paths | Simulation search ordering uses geometric path length only. The completed paths are priced and authorized by the common V5/Motion Control pipeline. It is not a physical dynamics model. |
| `continuous_trajectory_sampling` | Independently seeded continuous waypoint detours around up to 3 observed blockers; WALK side and angular draws, FLY lateral/vertical draws only when supplied hover capability permits them | 32 samples; additional random offset spread `0.65 m`; independent stream derives from master seed `433455`, stable `continuous_trajectory_sampling` stream key, exact ticket and evidence context | Candidate draws are common random numbers across this arm and the two ordered combination arms when ticket/evidence context matches. Sampling and fault/sensing streams are separate. Simulation candidate only. |
| `primitive_then_continuous_sampling` | Run bounded motion-primitive search, then continuous trajectory sampling if the first stage has no safe path or Motion Control rejects all its safe paths | Same bounds as the two source generators; at most 2 stages per decision | Ordered fallback. Each stage uses the existing complete evidence validation, V5 pricing, and Motion Control authorization. |
| `continuous_sampling_then_primitive` | Run continuous trajectory sampling, then bounded motion-primitive search if the first stage has no safe path or Motion Control rejects all its safe paths | Same bounds as the two source generators; at most 2 stages per decision | Reverse fallback order retained as a separate comparison arm. Each stage uses the existing complete evidence validation, V5 pricing, and Motion Control authorization. |
| `deterministic_sampling_then_primitive` | Deterministic geometric samples first, with bounded motion-primitive search if local samples fail the common checks or authorization | Existing generator bounds; at most 2 stages per decision | Added to test whether the inexpensive sampling stage avoids unnecessary search. |
| `primitive_then_deterministic_sampling` | Bounded motion-primitive search first, with deterministic geometric samples if the first stage fails | Existing generator bounds; at most 2 stages per decision | Compare whether the lower-cost completed primitive routes justify the additional search. |
| `receding_horizon_kinematic_mpc` | Deterministic beam search over ticket-bound rollouts from an injected synthetic or replaceable motion-model provider; returns only one first-step prefix, then replans from confirmed feedback and fresh evidence | Default `dt = 1.2 s`, horizon `6`, beam width `18`, output cap `8`; up to 6 WALK and 79 FLY controls per expansion. Fixture variants: nominal, speed `-25%`/`+25%`, acceleration `-25%`/`+25%`, and one-sample response lag | The fixture assumes zero initial velocity after a supplied stop-capability check; model is planar forward-only WALK and 3D FLY point mass with no drag. Exact predicted first-step duration is retained. The model is injectable and separate from Local Planner; the shared complete evidence gate, exact V5 ranking and Motion Control authorization remain final. No physical-dynamics calibration or campaign evidence yet. |

## Shared handling

- The exact directed transition or rotation ticket is handled as supplied; local
  alternatives do not replace its destination or edge identity.
- If alternatives fail and the provider says stopping is available, the planner
  may choose a safe prefix sampled every `0.25 m` and request fresh evidence.
  If rotation is supplied, unknown evidence can add three fixed reobservation
  headings. Each resulting trajectory is checked in full.
- At most 5 local retries are made per selected route ticket. Development has
  103 three-ticket and 17 four-ticket environments; validation has 40
  three-ticket environments.
- Safe alternatives are priced through the unchanged upstream V5 `CostFunction`
  and ranked by returned quote. The reference rotation coefficient is `0.5`;
  coefficient sensitivity and finalist tuning remain open.
- Rotation is tested enabled and unavailable. The non-rotating path builder
  checks yaw change against the supplied yaw-rate bound using actual segment
  duration. WALK bends use seven interior samples per quadratic fillet.

The portfolio and adaptive-switching arms retain their original four-generator
set; they do not silently absorb the newly added primitive and continuous
families. The two new combination arms compare their explicit fallback orders.
The new motion-primitive, continuous-sampling, fallback-order and MPC arms
still require paired randomized development/validation and flight/transition
coverage. They have no completed campaign evidence yet. The MPC fixture also
requires later sensitivity runs for all six model profiles; its synthetic
assumptions are not calibrated robot dynamics.
Validation of the historical seven-arm set produced no completed missions, so
the final choice remains open.
