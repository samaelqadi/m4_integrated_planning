# Complexity and memory analysis

Let `B` be observed static boxes, `D` dynamic tracks, `U` unknown regions, `R` sensor checks along one segment, `S` trajectory segments, `K` blocking obstacles retained by a sampler (`K <= 3`), `G` deterministic offsets, `N` candidate paths, `I` elastic-band iterations, `X` expanded motion-primitive states (`X <= 1600`), `A_p` primitive directions (`A_p = 8` WALK or `A_p = 26` FLY), `N_c` continuous samples (`N_c = 32`), `A_m` MPC controls per expansion (`A_m <= 79`), `H_m` MPC horizon steps (`H_m = 6`), and `W_m` retained MPC beam states (`W_m = 18`). A segment-to-AABB distance check examines a constant number of coordinate face breakpoints in 3D.

## Local Planner methods

| Method | Worst case time per decision | Auxiliary space |
|---|---|---|
| Deterministic sampling | `O(N S (B + D + U + R))`, where walking enumeration has `N = G * 2^K`; flight has two horizontal directions and may add two vertical directions when hover is supported. | `O(N S + B + D + U)` for candidates and evidence references. |
| Continuous trajectory sampling | Draw construction is `O(N_c K)` with constant-time box-corner extent checks; shared full-trajectory validation is `O(N_c S (B + D + U + R))`. | `O(N_c S + B + D + U)` for the bounded sample pool and evidence. |
| Motion-primitive search | A* checks at most `A_p X` primitive/goal-connector edges: `O(A_p X (B + D + U + R) + A_p X log(A_p X))`, including evidence checks and heap operations, with the declared bounded geometry-piece work. Identical sweeps reuse an exact result within a search. At most four complete candidates use the shared final validation/pricing pipeline. | `O(A_p X + X + 4 S + B + D + U + min(4096,A_p X))` for frontier entries, predecessor records, candidate paths, evidence and the bounded sweep cache. |
| Primitive then continuous / continuous then primitive | Worst case reaches both stages: sum of the preceding two generator bounds plus candidate validation, quote and authorization work for both stages. | Sum of both bounded candidate pools and the primitive frontier. |
| Receding-horizon kinematic MPC | Each horizon layer expands at most `W_m A_m` control sequences. The provider resimulates each sequence up to `H_m`, and every predicted terminal segment receives an evidence sweep: `O(H_m W_m A_m (H_m + B + D + U + R))`. At most eight first-step actions use the shared final evidence, V5 and Motion Control pipeline. | `O(W_m H_m + 8 S + B + D + U)` for retained sequences, model rollout state, first-step candidates and evidence. |
| TEB style elastic band | Seed generation as above; each band performs at most `I` iterations, tries six axis offsets per interior knot, and evaluates every obstacle against every segment: `O(N I S B + N S (D + U + R))`. | `O(N S + B + D + U)`. The implementation retains bounded seed count (at most 16 bands). |
| VO/ORCA | WALK: for `C = B + D` constraints, pair intersections create `O(C²)` velocity candidates; checking candidates against constraints is `O(C³)`, plus swept validation `O(N S (B + D + U + R))`. FLY: at most 28 fixed velocity candidates check `D` observed tracks, `O(28 D)`, plus the deterministic static-blocker sampler and swept validation. | WALK: `O(C² + N S + B + D + U)`. FLY: `O(28 + N S + B + D + U)`. |
| Dynamic window | With `A` sampled control pairs and `H` rollout steps, generation is `O(A H)`; full evidence checking is `O(N S (B + D + U + R))`. | `O(A H + N S + B + D + U)`. |
| Hybrid portfolio | Sum of the four generator costs plus exact-path deduplication and swept evidence checks: `O(sum_j T_j + sum_j N_j S_j (B + D + U + R))`, where `T_j` is generator `j` work. V5 pricing adds one upstream quote operation per safe candidate segment. | `O(sum_j N_j S_j + B + D + U)` for the retained candidate pool and evidence. |
| Adaptive switching | Same as the sum of strategies reached before the first authorized candidate; worst case reaches all four generators, so its bound is the hybrid portfolio bound. | At most the current generator's paths plus rejected path references and evidence; worst case `O(sum_j N_j S_j + B + D + U)`. |
| Global replan only | `O(S (B + D + U + R))` for validating the original ticket. Actual global search cost is counted separately by the upstream Global Planner. | `O(S + B + D + U)`. |

Safe reobserve-prefix enumeration is the main current worst-case risk. With route total length `L` and prefix step `h`, it creates `P = O(L/h)` prefixes per route and rechecks an increasing prefix for each point, giving `O(P² (B + D + U + R))` per route. The maximum candidate route count is bounded by the algorithm parameter and the sampler's `K <= 3`. Operation counts must be inspected before tuning this path further; no timer is used.

Adaptive switching may evaluate multiple strategy groups after Motion Control
rejects a group's V5-ranked candidates. Its actual operation counts are kept
separate from the portfolio: `strategy_generator_calls` and the named
`adaptive_strategy_*_calls` counters report how many stages ran, while V5 quote,
geometry, trajectory and provider counts retain their original owners.

## Expected work under the simulated workload

The simulator has finite, named distributions for obstacle count and placement,
dropout-generated unknown regions, dynamic tracks, sensor checks and
capabilities. For a sampled decision, expected work is the expectation of the
same formulas above, for example
`E[N S (B + D + U + R)]` for deterministic trajectory validation and
`E[C^3 + N S (B + D + U + R)]` for 2D ORCA. The random variables are not
assumed independent when detection, occlusion and unknown regions share a
scene. A missed return contributes at most `ceil(sensor_range / 0.5 m)` radial
sector boxes; an occlusion behind a returned obstacle contributes one box.
Therefore `U = O(Q * ceil(sensor_range / 0.5 m) + H)` for `Q` missed returns
and `H` returned obstacles that occlude space. The report does not replace
expected work with products of marginal means. Exact measured operation distributions in the raw campaign
are the workload-specific evidence. The algorithm budgets also impose finite
hard maxima: at most 16 elastic bands × 18 iterations, at most three retained
blockers, at most nine WALK dynamic-window controls × nine rollout steps, at
most 1,600 primitive-state expansions × 26 FLY directions, 32 continuous
samples, and six MPC horizon layers × 18 beam states × 79 FLY controls with
rollouts of at most six steps. The FLY VO path has at most 28 velocity candidates.

Under fixed configuration, evidence and derived RNG seed, all candidate
generation loops are reproducible and bounded. The auxiliary evidence and candidate storage
is linear in retained evidence and generated trajectory points; the main
exception is WALK ORCA's pair-intersection candidate set, which requires
`O(C²)` candidate storage. Reobserve-prefix storage is bounded by its fixed
route and step budget but may be quadratic in prefix count. There is no
amortized runtime claim because no sequence-level potential argument applies
to the independently reset mission arms.

V5 quote cost is separate: it prices each candidate segment by calling the unchanged upstream `CostFunction`. The number of such operations is the reported `v5_priced_segments`; it is not folded into geometry checks.

## Mission and upstream components

For `M` mission decisions, Local Planner work is the sum of per-decision work; its state is constant apart from bounded candidate/evidence storage and counters. Mission memory is the maximum live storage, not a sum of per-decision peak allocations.

The integrated pipeline retains the upstream source and algorithms. For their
source-level worst-case bounds, let `C` be occupancy cells, `T_w` attempted WALK
samples (capped at 384), `W` retained WALK poses, `H_w` heading states, `F` FLY
poses, `P_f` spatial-hash candidate pairs, `E` directed graph edges, `V` global
planner vertices, `d` the selected node's out-degree, and `q` the number of
grid/voxel checks along one continuous movement validation.

| Upstream owner | Worst case per full publication or route decision | Auxiliary space |
|---|---|---|
| Graph Generation | WALK sampling and heading lattice: `O(C + T_w q + W q_w + H_w q_a)`, where `q_w` and `q_a` are swept-edge and attachment checks. FLY lattice validation and spatial-hash neighbor building: `O(F + P_f q_f)`, with `P_f = O(F²)` in a fully crowded hash bin. Directed transition validation is `O(W q_t)` for the fixed one-staging-pose-per-WALK-node policy. | `O(C + W + H_w + F + P_f + E)` for map-derived geometry, nodes, candidate motions and graph edges. Incremental updates reuse unaffected caches. |
| V5 Cost Function | For a batch of `E_b` added or updated edges, `O(E_b)` feature preparation, quote, and publication work; cache lookup and LRU updates are expected `O(1)` per edge. | `O(E_b + K_v)` temporary and cache storage, where `K_v` is the configured V5 cache bound. |
| Weighted Graph / Global Planner | Graph validation `O(V+E)`. A direct weighted edge choice inspects `O(d)` edges. Hybrid 1.0 fallback is a FIFO label-correcting search with worst-case `O(VE)` relax/inspection work and `O(V+E)` state. Coverage preservation uses Tarjan SCC in `O(V+E)` when needed. Route reconstruction is `O(V)` and route-reference serialization is `O(R_g)` for route length `R_g`. | `O(V+E)` for adjacency, labels, SCC and route state. The actual native `live_sizes()` and operation counters are retained in the integrated results. |

These are source-derived bounds, not host-time measurements. The graph
generator's spatial hash is expected to inspect local bins in sparse scenes, but
the collision-heavy `P_f = O(F²)` bound is preserved. No local graph algorithm
replaces the actual Weighted Graph or Global Planner.

## Measurement limits

### Drawing-based swept geometry

For an interval of a yaw sweep, let `B` be the number of known-free boxes,
`K` the live uncovered pieces, `O` observed static obstacles,
`U` unknown boxes and `D` active dynamic tracks. The interval check uses
`O(B K + O + U + D)` work, with the piece count bounded by 256 at the
coverage gate. Azimuth-sector clipping uses fixed-size polygons. The
translation and yaw interval counts are bounded per segment; multiply by
the actual interval and segment counts. Auxiliary space is `O(K + U)`.
The independent oracle subdivides uncertain intervals to depth 12, so
at most `O((O+D) 2^12)` interval checks per segment are possible, with
`O(12)` auxiliary interval stack space. These caps can produce a conservative
refusal or unverified oracle outcome.

Optional exact segment caching stores up to 4,096 entries per decision
(`O(4096)` additional bounded storage, expected constant-time lookups).
Longest-prefix-first evaluation retains the same maximum safe prefix per
route and can avoid shorter-prefix checks. Its worst-case number of prefix
sweep checks stays the same; sorting adds `O(P log P)` work for `P` prefixes.
The two deterministic/primitive fallback orders have at most the sum of
the two underlying generation and safety-check budgets.

No computational timers are used. Standalone campaigns report the per-mission
`tracemalloc` peak; they do not report process RSS. The actual Stack runner
reports both mission traced peak and process peak RSS in KiB. These are
host-specific memory observations, not Jetson measurements. Native C++ live
sizes are reported from the actual Stack. CPU cycles are `N/A` because no
valid Jetson PMU measurement is available; host operation counts do not imply
Jetson speed, energy or power.

### Second exact-sweep optimization

Motion-primitive A* retains the same state expansions, frontier, and worst-case
search bound. Each search can additionally retain 4,096 grid points, 4,096
search-tube verdicts, 512 relative angular envelope bands (each at most 256
intervals), and 8,192 static swept-interval verdicts. Expanded known-region
bounds require O(B) space. The existing 4,096 complete-sweep entries remain
bounded. Each grid, tube, angular-band or static-interval lookup is expected
O(1), while a cache miss invokes the original calculation. A valid single
known-region containment proof avoids uncovered-region subdivision. The
worst-case geometry work and safety guards remain the same. Dynamic-track
prediction remains time-specific; unknown regions with time-dependent growth
never use the static-interval verdict cache. These finite caches lower actual
work and may increase auxiliary storage within the existing asymptotic bound.

### Dynamic separation fast path

The coordinate-separation certificate visits at most three axes using constant
auxiliary space. Ambiguous intervals use the same piecewise-quadratic exact
query. Worst-case search time and space bounds are unchanged. See
[the measured operation and cycle results](../FINAL_GRAPH_INTEGRATION.md#local-planner-cycle-optimization).
