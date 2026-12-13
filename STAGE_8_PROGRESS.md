# Stage 8 — Radius versus distance-capped K-nearest WALK PRMs

At closely matched candidate and edge counts, K-nearest reached more test queries than the closest radius policy, with slightly higher median connection time and retained graph memory. The 1.10 m fixed radius reached the most queries overall and used more edges. The corridor at 0.35 m spacing was the strongest case for keeping K-nearest in the heading-aware comparison.

## Connection semantics

The optional `walk_max_candidate_neighbors` parameter works with both Uniform Random and scrambled Halton in the normal PRM builder and the calibrated ground builder. For K-nearest builds, `walk_neighbor_radius_m` is an inclusive Euclidean XYZ distance cap. Per source, the builder orders eligible targets by distance and then by ascending node ID. It checks at most K candidate directions. A rejected target consumes its slot, and no more distant candidate replaces it. The selected directions are independent. A reverse arc is considered only when the target selects the original source and the reverse check passes. Final graph out-degree is at most K, and in-degree can exceed K.

The default setting preserves the radius policy, which proposes both directions for every pair inside the radius and validates them separately. The radius-only snapshot settings and candidate ordering are preserved. The independent audit brute-force enumerates and ranks each source's eligible targets, compares the chosen directions against the candidate trace and valid graph arcs, and audits the emitted geometry. It shares neither the production spatial hash nor its ranking implementation. [PRM implementation](m4_planning_core/prm.py) · [Calibrated build path](m4_planning_core/prm_calibration.py) · [Independent audit](scripts/audit_stage5_prm.py)

## Experimental design

The pilot used one seed for each sampler and four fixtures. The focused run used seeds 0–4 for each sampler. The open room, solid wall and doorway used 0.50 m spacing and K of 4 and 6. The corridor used 0.35 and 0.40 m spacing with K of 2 and 4. Each seed and sampler used one calibrated sample prefix per room and spacing. The graphs shared the exact accepted states, and the route evaluator reused a single set of checked start and goal attachment edges. Sample and attachment hashes are in the CSV. The solid-wall queries cross the partition and serve as negative controls in the WALK-only fixture.

Stage 7.1's area, acceptance-probability, target-count and estimated-attempt equations select the sample budgets. The full-circle formula remains a reference column and was not built as a fourth policy family. Shape radius solves for expected candidate degree K. The fixed radii are **0.80 and 1.10 m**. The provisional K-nearest and shape maximum connection distance is **1.10 m**, and the common query-attachment limit is **0.80 m**. No fixed attempt budgets were used. Stage 6, 7 and 7.1 output files stayed in place.

| Environment and spacing | Footprint radius / raster resolution (m) | Valid / sampling area (m²) | Target and accepted N | Estimated attempts | Actual attempts Uniform / Halton |
| --- | --- | --- | ---: | ---: | --- |
| Open, 0.50 m | 0.15 / 0.25 | 13.6900 / 16 | 55 | 65 | 59–69 / 61–65 |
| Solid wall, 0.50 m | 0.10 / 0.25 | 12.7300 / 16 | 51 | 65 | 60–68 / 63–66 |
| Doorway, 0.50 m | 0.12 / 0.10 | 20.9104 / 25 | 84 | 101 | 94–100 / 97–102 |
| Corridor, 0.35 m | 0.17 / 0.25 | 1.5006 / 16 | 13 | 139 | 127–187 / 125–148 |
| Corridor, 0.40 m | 0.17 / 0.25 | 1.5006 / 16 | 10 | 107 | 83–145 / 93–105 |

The fixtures share a 0.03 m support-variation limit and a 0.08 m centreline step limit. All distances and limits are synthetic. Each of the 50 focused sample prefixes met its target within the attempt budget. The runner records sampling shortfalls, capped shape radii and unreachable routes. The selected main configurations all produced graphs. A focused test exercises a shape target that fails under the cap.

## Results by environment

The pilot built 32 audited graphs. The main run built **300** and independently checked all **69,409 accepted directed edges** from **70,646 attempted candidate directions**. It recorded zero feasibility violations and zero conservative false rejects against the analytic fixtures. Each of the 32 overlapping pilot graphs reproduced its structural and query fields. The CSV records candidate and valid mean degree, minimum and maximum incoming/outgoing degree, isolated nodes, weak and strong components, and individual route distances.

The table reports **queries reached out of 10** for Uniform / Halton. Each count uses two fixed queries and five seeds. The shape and K-nearest columns list the lower target first, then the higher target.

| Room and spacing | Fixed 0.80 m | Fixed 1.10 m | Shape at lower K | Shape at higher K | K-nearest lower K | K-nearest higher K |
| --- | --- | --- | --- | --- | --- | --- |
| Open, 0.50 m | 9 / 10 | 10 / 10 | 7 / 10 | 9 / 10 | 9 / 10 | 10 / 10 |
| Solid wall, 0.50 m | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Doorway, 0.50 m | 4 / 8 | 10 / 10 | 0 / 8 | 2 / 8 | 2 / 8 | 6 / 10 |
| Corridor, 0.35 m | 6 / 8 | 10 / 10 | 1 / 1 | 4 / 8 | 4 / 3 | 10 / 9 |
| Corridor, 0.40 m | 6 / 6 | 8 / 10 | 1 / 1 | 6 / 8 | 4 / 7 | 6 / 8 |

- **Open room.** K=4 matched the 0.80 m query totals with a median **220 versus 323 edges**. The median graph-generation time, including sampling, was **76.55 versus 122.48 ms**, and retained graph memory was **127 versus 189 KiB**. K=6 reached all queries and had a median one strong component.
- **Solid wall.** No graph crossed the partition. K=4 used a median **199 edges and 3 strong components**, compared with **259 edges and 2.5 strong components** at 0.80 m. K=6 reduced the median to two strong components. The fixture needs reachable same-side queries to compare within-region routing.
- **Doorway.** K=6 reached **16/20** queries with **486 median edges**, **604 ms** graph generation and **295 KiB** retained memory. The 1.10 m radius reached **20/20**, with **842 edges**, **1,324 ms** and **432 KiB**. The 0.80 m radius reached **12/20** with 468 median edges. K=6's median valid out-degree was **5.78**. A larger K cap would not guarantee that many valid edges at every node.
- **Corridor, 0.35 m.** K=4 reached **19/20** queries with **50 median edges**, versus **14/20 and 53 edges** at 0.80 m and **20/20 and 68 edges** at 1.10 m. The degree-4 shape radius was about **0.69 m** and reached **12/20** with 45 edges. K=4 had **30 KiB** median retained memory and **19.55 ms** graph generation. The 1.10 m baseline used **43 KiB** and **27.24 ms**.
- **Corridor, 0.40 m.** K=4 and the degree-4 shape radius both reached **14/20** and had 36 median edges. The 1.10 m fixed radius reached **18/20**, with 40 edges. K=2 had fewer edges and higher strong-component counts than K=4, with **7/20** queries reached at 0.35 m and **11/20** at 0.40 m.

Median counts and times above pool the ten builds per policy, room and spacing. The CSV distinguishes individual samplers and seeds. Across K-nearest builds the maximum observed out-degree was six and maximum in-degree was fourteen. The out-degree cap does not constrain inbound selections.

## Paired workload and route quality

Each K-nearest graph was paired with both fixed-radius graphs and the shape-radius graph with the same numerical target. Within each such comparison the nodes and query attachments are identical. The closest comparison minimizes the sum of the absolute relative differences in candidate checks and valid edges, using K-nearest counts as the denominator. The stricter count match requires each difference to be within 20%. A fixed graph can be reused against both K levels. Pair totals therefore count matched evaluations and do not represent independent maps or query sets.

| Environment | Closest pairs within 20% | K-nearest / radius queries reached | Jointly reached queries | K-nearest / radius connection time | K-nearest / radius retained bytes |
| --- | ---: | --- | ---: | ---: | ---: |
| Open | 17 | 33 / 30 | 30 | 1.150 | 1.043 |
| Solid wall | 16 | 0 / 0 | 0 | 1.186 | 1.065 |
| Doorway | 16 | 18 / 12 | 12 | 1.083 | 1.046 |
| Corridor, 0.35 m | 12 | 19 / 12 | 11 | 1.020 | 0.968 |
| Corridor, 0.40 m | 17 | 21 / 20 | 16 | 1.060 | 1.000 |
| **All** | **78** | **91 / 74** | **69** | **1.083** | **1.031** |

Time and memory columns report medians of pairwise ratios. Across the 69 jointly reached queries, the median K-nearest minus radius length was **0.000 m**. Across all 100 comparisons with the fixed 0.80 m policy, K-nearest reached **116 versus 114 queries**, had a median connection-time ratio of **0.802**, retained-memory ratio of **0.804**, and median jointly reachable length difference of **+0.020 m**. Against 1.10 m fixed radius it reached **116 versus 156**, with ratios of **0.404** and **0.609**, and median paired length difference of **+0.098 m**. The faster and smaller K-nearest graphs compared with the wider radius generally had fewer checked directions and edges. The near-count results do not establish a speed or memory advantage.

## Calibration and memory caveats

Recomputing the 1 cm area grid took **1.16–8.84 s per room** in this run, consistent with Stage 7.1's 1.20–8.93 s range. The room-level shape model added **24–97 ms**. The benchmark calculates both once per room and reuses them while the represented ground geometry and footprint remain the same. Cold totals charge area setup in every policy and shape setup where needed. Cached totals omit those terms. Both total columns include sampling, radius selection when applicable, connection, attachment validation and diagnostic evaluation. They exclude plotting, file output, and sizing instrumentation. In the doorway, median cold versus cached totals were **9.50 s versus 661 ms** for K=6 and **10.23 s versus 1,391 ms** for fixed 1.10 m.

Graph memory is the retained CPython size of the graph object, its node and edge records, numeric values, and adjacency containers. It counts shared objects once and excludes common enum values and interned strings. It excludes the candidate trace, transient selection/validation memory, calibration arrays and process overhead. These results measure retained graph storage. Peak allocator or RSS performance remains unmeasured. The area-integration cost remains a limitation for future incremental work. This stage did not change the area estimator.

## Verification and exact reproduction

The standalone suite passed **526 tests**, with the three existing Matplotlib warnings. The Stage 6 pilot reproduced all nine structural, snapshot, audit and query records. The Stage 7.1 refined pilot reproduced all 36 non-timing rows. The Stage 6.1 support gate reproduced byte-for-byte with 64 passing checks, and all six historical golden checksums passed.

Run from WSL with the existing project environment. Each new experiment uses a fresh directory. CSV results are flushed as the runner completes trials and pairs.

```bash
cd /home/amr/projects/m4_graph_generation
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
out=$(mktemp -d)
timeout 110s .venv/bin/python -m scripts.benchmark_stage8_knn --pilot --output-dir "$out/pilot"
timeout 190s .venv/bin/python -m scripts.benchmark_stage8_knn --output-dir "$out/main"
timeout 150s .venv/bin/python -m pytest -q -p no:cacheprovider
timeout 75s .venv/bin/python -m scripts.benchmark_stage6 --pilot --output-dir "$out/stage6"
timeout 100s .venv/bin/python -m scripts.benchmark_stage7_1_calibration --pilot --output-dir "$out/stage71"
timeout 30s .venv/bin/python -m scripts.audit_stage6_support --output "$out/support.json"
cmp artifacts/stage_6_1/walk_support_gate.json "$out/support.json"
(cd golden && sha256sum -c SHA256SUMS)
```

- [Runner](scripts/benchmark_stage8_knn.py) · [Tests](test/test_prm_knn.py)
- [Pilot CSV](artifacts/stage_8_knn_benchmark/pilot/runs.csv) · [Main CSV](artifacts/stage_8_knn_benchmark/main/runs.csv) · [Paired workload and paths](artifacts/stage_8_knn_benchmark/main/paired.csv) · [Settings and queries](artifacts/stage_8_knn_benchmark/main/settings.json)
- [Reachability and edges](artifacts/stage_8_knn_benchmark/main/reachability_edges.png) · [Connection time and memory](artifacts/stage_8_knn_benchmark/main/time_memory.png)

## Configurations for the heading-aware comparison

1. **Open room:** start at 0.50 m spacing with K=4 and fixed 0.80 m as the compact paired comparison. Keep K=6 for a higher-connectivity check.
2. **Doorway:** use 0.50 m spacing, K=6 as the sparse candidate policy, and fixed 1.10 m as the reachability baseline. Keep the shape radius at degree 6 as the calibrated reference.
3. **Narrow corridor:** start at 0.35 m spacing and K=4, compare with the degree-4 shape radius and the 1.10 m high-reachability baseline. Keep 0.40 m as a density sensitivity case. K=2 is a low-connectivity reference.
4. **Solid wall:** retain 0.50 m spacing and K=6 or a workload-matched radius, and add same-side positive queries to the existing cross-wall controls.

These are positional WALK comparisons over a small synthetic suite. A heading-aware comparison should use the same heading states, motion primitives and validation across connection policies, and repeat the workload matching on the resulting directed candidate and edge counts.
