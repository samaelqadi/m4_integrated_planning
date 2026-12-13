# Mission 3C.1 progress

Compared all eight ground algorithms under their frozen fixed and adaptive recipes. The manifest covered **18 applicable families on 21 snapshots**, with both authorized splits, at least two paired PRM seeds per snapshot, and a third seed on both maze snapshots. Deterministic builds were shared across paired slots during analysis. Alternatives were tested on the corridor and optimization multiroom snapshots only. The flight-assisted fixture contributed its WALK-only control.

**668 comparison records** included 491 new timed builds, 143 compatible historical measurements, and 34 effective duplicates. An additional 16 jobs measured peak memory separately. There were **0 audit or execution failures** and the focused suite reported **40 passed in 8.46s**. The 600-build ceiling was respected. [Manifest](artifacts/mission_3c_1/manifest.json) · [Raw and derived artifacts](artifacts/mission_3c_1/) · [Regression log](artifacts/mission_3c_1/pytest.txt)

## Provisional candidates

The Pareto screen uses reachable-case inclusion, median distance-first distance and rotation-first absolute turn on the 18 paired cases all recommendations reached, and paired generation CPU and retained memory. It found 6 nondominated algorithm-strategy combinations. Pairwise quality comparisons use each pair's own successful intersection, including separate rotation, distance, forward actions and total actions for both objectives. No weighted score sets the order.

| Provisional role | Algorithm and strategy | Paired reach | Common m / rad | Median CPU / retained |
|---|---|---:|---:|---:|
| Coverage and CPU | halton backfill adaptive | 22/22 | 3.832 / 2.169 | 1,102.1 ms / 1,198 kB |
| Shortest and least rotation on common cases | h4 fixed | 22/22 | 3.756 / 0.363 | 1,501.5 ms / 2,579 kB |
| Lowest retained memory | uniform knn adaptive | 18/22 | 4.024 / 3.209 | 793.0 ms / 791 kB |

Across their 22 matched successes, adaptive Halton backfill used 480 ms less median generation CPU and 1,381 kB less retained memory than fixed H4. Its matched routes added 0.029 m under the distance objective and 1.144 rad under the rotation objective. H4 adaptive, Halton radius adaptive and Halton fixed KNN also lie on the Pareto front. Keep H4 fixed and Halton adaptive backfill as contrasting full-coverage candidates, with uniform adaptive KNN as a lower-memory comparator whose reachability loss is explicit. The full table retains all results, including dominated configurations and those with complementary coverage. [Pareto table](artifacts/mission_3c_1/pareto.csv) · [Paired comparisons](artifacts/mission_3c_1/paired.csv)

## Reachability and resources

- Recommended runs reached **289 of 304 known-feasible queries** before deterministic seed expansion. Feasible misses by family were maze bottleneck dead end 13, corridor 2. Failure categories were no directed path between attached endpoints 15. Endpoint absence and failure to connect existing attachments are distinguished from sampling shortfalls.
- There were 224 physically infeasible query results and 56 unresolved unobserved witnesses. There were 56 safe observed alternatives to blocked or unobserved witnesses. Every raw record includes its individual outcome and audit findings. [Failures and controls](artifacts/mission_3c_1/failures.csv)
- 36 recommended records reported an accepted-sample shortfall. Exact XYZ filtering removed 352 planar candidate pairs across recommended record slots. Adaptive uniform radius kept target degree **16**, with resolved radii of 0.876–1.300 m and 6 cap or infeasible-degree fallback records. Actual effective N, R, K, B and the sampling budget are retained in the manifest and rows.
- Observed valid area spanned 0.00–15.44 m². Area versus generation CPU had a per-profile Spearman range of 0.08–0.90 across snapshots. This describes the panel and mixes area, relief and obstacle effects. Family and area-band tables show the corresponding graph sizes, counts and latencies. [Per-algorithm](artifacts/mission_3c_1/by_algorithm.csv) · [Per-family](artifacts/mission_3c_1/by_family.csv) · [Per-environment](artifacts/mission_3c_1/by_environment.csv) · [Area bands](artifacts/mission_3c_1/area_bands.csv) · [Scaling](artifacts/mission_3c_1/area_scaling.csv)
- Per-profile graph generation wall p95 ranged from 1,326.2 to 6,628.1 ms. Worst recommended observations: graph generation 7,051.8 ms (uniform radius fixed, progressive_discovery_1_optimization), graph cpu 6,942.9 ms (uniform radius fixed, progressive_discovery_1_optimization), query evaluation 7,020.2 ms (uniform radius fixed, partial_room_development), audit 65,521.8 ms (uniform radius fixed, ramp_slope_development), retained graph 7,821 kB (h8 fixed, expanding_mapped_area_2_optimization). Timings combine compatible historical and new measurements and may reflect worker contention. Table columns distinguish cold/cached calibration, graph CPU and wall time, query latency and independent audit. Peak Python allocations in the separate corridor probe ranged from 103 to 2,105 kB. These are traced allocations and retained-object estimates. [Peak memory](artifacts/mission_3c_1/peak_memory.csv)
- Coverage-matched efficient alternatives on the two-case panel: h8 adaptive saved 1,491.2 ms median CPU and 3,174 kB on paired builds, with alternative-minus-frozen matched medians of +0.023 m and +0.071 rad. h8 fixed saved 1,335.4 ms median CPU and 2,973 kB on paired builds, with alternative-minus-frozen matched medians of +0.008 m and +0.040 rad. halton radius fixed saved 959.3 ms median CPU and 1,519 kB on paired builds, with alternative-minus-frozen matched medians of +0.051 m and +0.417 rad.

## Reproduction and scope

The manifest retains source and selected-profile hashes, resolved settings, exact observed-raster digests, paired seed slots and historical file/line hashes. Build, edge and query records agreed for equivalent builds and peak rechecks. The raw journal writes each result immediately and resumes only a missing manifest job. [Record coverage](artifacts/mission_3c_1/record_coverage.csv)

All applicable families were represented. The other 41 eligible snapshots are enumerated in the manifest. Results do not establish every replay-frame outcome, held-out performance, hardware performance or a final ground choice. Mission 3C.1 did not change frozen policies.

Changed files: [manifest and comparison runner](scripts/compare_ground_mission3c.py), [table and completeness checks](scripts/summarize_ground_mission3c.py), and [focused regression tests](test/test_mission3c_1.py). Replay the checkpoint with the comparison runner's `plan`, `run` and `peak` phases, followed by `python -m scripts.summarize_ground_mission3c`.
