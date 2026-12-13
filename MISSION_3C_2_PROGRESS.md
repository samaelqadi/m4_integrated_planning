# Mission 3C.2 progress

## Ground-phase closure

The published pose key is the existing immutable heading state with **x, y, z, yaw and mode**. Poses that survive a revision keep their IDs. An elevation change retires the old pose ID and its incident edge IDs. A new or restored pose gets a fresh ID. Internal lattice and PRM sample IDs remain separate. Publication and revisions remain atomic, and the graph schema and Cost Function interface are unchanged.

Ground snapshots now have one immutable byte-backed buffer per terrain layer. Construction detaches caller-owned arrays, including strided views. NumPy cannot re-enable writes on a retained snapshot through an array, view or base. The comparison snapshot shares these immutable buffers with the input snapshot, without a second permanent map copy. The fixed-frame assumption, dependency invalidation and global topology reconciliation are unchanged.

### Targeted computational check

Three frozen profiles, one existing development sequence with block and reopen transitions, and one existing uneven-terrain transition. **Nine changed-frame pairs and 18 timed operations**, excluding warm-up, tests and selective peak tracing. Every pair had identical native graph content, published IDs and incident edges, and passed the independent audit. Feasible reachability and both route objectives matched full regeneration. Focused regression: **104 passed in 32.13s**.

| Profile | CPU ms, incremental / full | Wall ms, incremental / full | Retained MB, incremental / full | Peak traced MB, incremental / full |
|---|---:|---:|---:|---:|
| Adaptive Halton radius | 267.1 / 1,387.3 | 286.2 / 1,425.6 | 6.244 / 2.846 | 12.465 / 5.350 |
| Adaptive Halton backfill | 186.9 / 906.0 | 192.1 / 930.3 | 4.996 / 2.042 | 9.204 / 3.694 |
| Fixed H4 | 165.5 / 1,379.1 | 169.9 / 1,444.7 | 7.431 / 4.313 | 13.540 / 8.442 |

CPU and wall times are separate medians over three changed transitions. Both timed paths include calibration, validation and stable-ID publication. Retained memory counts one current map, native and published graphs, resolved settings and active ID registries on both paths, plus persistent caches on the incremental path. Shared objects and NumPy backing buffers are counted once. Peak is the absolute traced Python heap during the blocked update, with tracing started before warm-up so the old revision and caches are included. The common input maps were created outside the traced region. Per-run baseline, peak growth and end-of-update heap are available in the raw peak records. Timing excludes tracing, memory traversal and independent audits. These numbers are CPython/WSL estimates and exclude native allocations and process RSS.

| Profile | Matched feasible successes | Distance-first metres | Rotation-first radians |
|---|---:|---:|---:|
| Adaptive Halton radius | 2 | 2.793 | 1.547 |
| Adaptive Halton backfill | 2 | 2.829 | 1.726 |
| Fixed H4 | 2 | 2.756 | 0.363 |

The route medians use the 2 common feasible successes. Adaptive Halton radius, adaptive Halton backfill and fixed H4 remain the three provisional candidates. The broader comparison and replay evidence continue to support adaptive Halton radius as a provisional choice. This small panel shows faster, smaller maintenance for Halton backfill and preserves H4 as a route-quality alternative. Keep coverage and route quality central when profiling alongside Mapping, Cost and Planning on Jetson. No hardware capacity or latency requirement has been inferred.

The earlier replay evidence remains applicable to normalized graph content, safety and route metrics. Its elevation ID and affected-edge counts use the old identity semantics. Its retained figures compared different object scopes, and its scoped peak figures excluded the existing revision and caches. Use the corrected targeted records for memory and publication comparisons. Earlier timings remain historical and use the previous identity and input-buffer implementation. No static campaign, full replay campaign or parameter optimization was repeated. All frozen profiles and held-out fixtures remain untouched. Mission 3C.2 and the ground phase are closed.

[Closure runner](scripts/close_ground_mission3c_2.py) · [Reproducibility manifest](artifacts/mission_3c_2/closure/manifest.json) · [Raw timed and peak records](artifacts/mission_3c_2/closure/) · [Focused test log](artifacts/mission_3c_2/closure/pytest.txt)

## Historical replay checkpoint

Completed fixed-frame ground maintenance and paired replay for all eight algorithms and their 16 frozen profiles. **364 replay records** represented 364 profile slots. The benchmark used **306 timed maintenance operations and 184 distinct full builds**, within the 500-operation target. Every replay record matched its full reference and passed independent safety, candidate-policy and query checks. The consolidated regression reported **112 passed, 3 deselected in 53.38s**. [Static verification](MISSION_3C_1_VERIFICATION.md) · [Replay manifest](artifacts/mission_3c_2/manifest.json) · [Test log](artifacts/mission_3c_2/pytest.txt)

## Implementation and scope

- The maintainer detects occupancy and elevation changes between immutable snapshots, treating NaN-to-NaN as unchanged. A conservative swept bounding box indexes each cached state or directed motion verdict. A dirty-cell prefix sum invalidates overlapping dependencies. Revalidation uses the production WALK validators. Calibration probes reuse the same dependency checker, and area/shape work is reused when the probed valid mask is unchanged.
- A fixed deterministic PRM sample stream supplies accepted positions under the current observation and attempt target. Changed positions or effective radius/K/B trigger directed candidate reconciliation. KNN and backfill recompute which valid candidates are selected, including candidates behind an invalid arc. Compatible candidate lists can be reused. H4/H8 reinventory candidate positions when the adaptive stride changes. A changed snapshot still reconciles and materializes the native graph globally, including traversal of cached candidates. Incremental work here is affected geometry/feature validation and ID-stable publication, with topology/materialization overhead included in the times.
- Publication atomically replaces an immutable revision. The original replay used position/yaw identity without elevation. The closure correction above supersedes that policy. Retired node and edge IDs are never allocated again within a revision stream. A removed pose or arc that returns is a new published record. No-ops retain the revision. Frame resize, resolution and origin changes are rejected. Cold starts and physical constraint changes require fresh validation. Occupancy and elevation are the map features covered by the current WALK model.
- The 13-frame panel covers progressive discovery and area expansion, a moving obstacle, a blocked/reopened route, elevation change and a no-op. Two paired seeds were used for PRMs. Frozen recipes resolving identically over a lattice sequence share a timed update. Identical starting snapshots share a cold branch checkpoint, and repeated full references use a digest of the snapshot and exact resolved inputs. Audits still use the current fixture truth. Every publication was checked against native content and stable-ID invariants. Full rebuilds were checked for exact native equality when generated and normalized graph digest equality when reused. Both route objectives used the same native graphs and endpoint attachment rules. The full and maintained graphs therefore produced zero distance, rotation or action differences under the deterministic route evaluator.

## Measured replay results

224 changed-frame replay records and 28 no-op records followed initialization. 54 unique cold starts were measured. Adaptive or effective settings changed on 192 changed records. After initialization, 0 of 224 changed replay records required full-validation fallback. Reasons: none. 192 of 192 changed PRM records reindexed candidate arcs. The paired table includes affected node and edge counts, invalidated checks, cache hits, update CPU/wall time, full rebuild times and independent audit/query cost. The raw rows retain 3D travel, rotation and action counts separately under each objective. [Raw journals](artifacts/mission_3c_2/) · [Paired update table](artifacts/mission_3c_2/paired_updates.csv)

The selected profile's changed updates measured **298.0 ms median wall, 405.0 ms p95 and 427.9 ms worst**. Paired full builds took 1,372.8 ms median wall. The median of matched CPU savings was 1,088.5 ms. Median independent audit and query times were 782.0 and 1,148.8 ms, respectively. Median changed-update validations were 2963.5 stationary checks and 284 swept checks. The median no-op was 0.1 ms wall. The selected incremental memory estimate includes the validation cache, native graph, publication and calibration state. It excludes the input world and was 6,616 kB versus 1,671 kB for the retained full-build graph. The memory difference reflects the maintenance state kept between frames.

The scoped blocked-passage profiles measured 2,638–6,830 kB peak Python allocations for updates and 1,015–3,826 kB for full generation and publication. These are allocation estimates, separate from the timed campaign. The preliminary peak journal also includes reference summarization overhead and is superseded by the scoped measurements. [Scoped peak profiles](artifacts/mission_3c_2/peak_scoped.json)

## Provisional ground recommendation

**halton radius adaptive**, using the frozen profile `{"cap": 1.3, "degree": 12, "spacing": 0.35}`. The combined Pareto screen requires coverage inclusion and compares static and replay route quality, static generation CPU and retained graph size, and replay update CPU tail and retained memory. The recommendation prioritizes complete static and replay coverage, then lower replay update CPU p95 among equally reliable nondominated profiles. Replay route medians use the 24 paired cases reached by every profile. Static medians retain the original matched panel. This prioritization is separate from either route objective or the eventual Cost Function.

| Profile | Static / replay reach | Replay common m / rad | Update CPU median / p95 | Retained kB |
|---|---:|---:|---:|---:|
| halton radius adaptive | 22/22 · 24/24 | 2.793 / 1.253 | 288.6 / 405.0 ms | 6,616 |
| halton backfill adaptive | 22/22 · 24/24 | 2.862 / 1.945 | 232.5 / 522.9 ms | 5,289 |
| halton knn adaptive | 22/22 · 24/24 | 2.862 / 1.945 | 267.4 / 529.5 ms | 5,253 |
| h4 fixed | 22/22 · 24/24 | 2.756 / 0.363 | 342.8 / 567.7 ms | 7,893 |
| h4 adaptive | 22/22 · 24/24 | 2.756 / 0.403 | 367.9 / 876.2 ms | 7,109 |
| halton knn fixed | 22/22 · 24/24 | 2.817 / 1.459 | 436.8 / 883.1 ms | 7,016 |
| uniform backfill fixed | 20/22 · 24/24 | 2.876 / 1.736 | 518.5 / 758.3 ms | 6,847 |
| uniform knn fixed | 20/22 · 24/24 | 2.876 / 1.736 | 493.7 / 759.5 ms | 6,732 |
| uniform radius adaptive | 20/22 · 24/24 | 2.805 / 1.223 | 504.5 / 787.8 ms | 9,046 |
| uniform backfill adaptive | 18/22 · 24/24 | 2.960 / 3.113 | 246.6 / 429.2 ms | 4,214 |
| uniform knn adaptive | 18/22 · 24/24 | 2.960 / 3.113 | 220.3 / 439.1 ms | 4,095 |

There were 0 feasible misses across replay profile/seed/query slots, including deterministic slots expanded for pairing. Raw statuses across replay records were {'unobserved_witness': 56, 'reached': 336, 'physically_infeasible': 28, 'reached_alternate_observed_route': 56}. Failure records preserve endpoint link counts and independent negative-control outcomes remain in the raw rows. Keep the other complete-coverage front profiles and the low-memory uniform comparator for integration comparisons where static efficiency, route quality or update memory matter. These WSL timings do not establish robot latency, and the four replays do not cover all map-evolution patterns or held-out environments. Flight and later missions remain outside this checkpoint. [Combined Pareto table](artifacts/mission_3c_2/combined_pareto.csv) · [Paired update records](artifacts/mission_3c_2/paired_updates.csv) · [Machine-readable selection](artifacts/mission_3c_2/selection.json)

## Reproduction

Run `python -m scripts.benchmark_incremental_ground plan`, then `run` with the same module. JSONL journals persist each result. An interrupted stream recreates its in-memory checkpoint from completed frames without recording duplicate measurements. Run `python -m scripts.profile_incremental_ground` for the scoped allocation probe and `python -m scripts.summarize_incremental_ground` for the paired and Pareto tables.

[Maintenance implementation](m4_planning_core/incremental_ground.py) · [Replay runner](scripts/benchmark_incremental_ground.py) · [Analysis](scripts/summarize_incremental_ground.py) · [Focused tests](test/test_incremental_ground.py)
