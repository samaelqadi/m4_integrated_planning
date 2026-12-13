# Stage 7.1 — Mathematical PRM parameter calibration

The shape-adjusted model reduced mean absolute candidate-degree prediction error from **3.43 to 0.42** for Uniform Random and **3.91 to 0.72** for scrambled Halton. It also identified three corridor configurations whose degree targets exceed the experiment's 1.10 m distance cap. The fixed 0.80 m radius remained competitive on the tested queries. Candidate degree alone did not establish reachability.

## Implementation

- [Calibration functions](m4_planning_core/prm_calibration.py) estimate valid WALK centre area from the production stationary validator, select the accepted-node target, estimate the attempt count, and solve both radius models. With no valid area, fewer than two nodes, a degree above the degree ceiling, or insufficient reach within the cap, positive degree requests return an explicit status and no radius.
- [PRM sampling](m4_planning_core/prm.py) shares its existing deterministic node ordering with the calibrated path. Bounded calibration consumes a prefix of the same seeded sample stream and retains rejections and duplicates. Every radius comparison connects the same accepted nodes through the production WALK motion validator.
- [Study runner](scripts/benchmark_stage7_1_calibration.py) applies the existing independent analytic graph audit and validated query evaluation. It records infeasible rows, sampling shortfalls, and independent-check failures. It saves settings, per-build CSV records and two plots in a fresh output directory.
- [Focused tests](test/test_prm_calibration.py) cover the equations, an independent corridor pair-probability reference, cap and impossible-target behavior, empty maps, bounded sampling, duplicate accounting, and equivalence with the existing builder at the same radius and sample prefix.

The numerical area estimate counts valid midpoint probes, weighted by their cell area. The production state validator enforces map bounds, circular footprint clearance, known-free occupancy and stationary support variation. A binary mask autocorrelation counts ordered valid-probe pairs by displacement. Sorting the displacement lengths builds an interpolated distance CDF. Its value at radius `R` is the estimated fraction of independent uniform valid pairs within `R`, or the average valid disk area divided by valid area. The solver inverts that monotone CDF within the cap. It models expected candidate degree before motion validation. The experiment covers flat WALK fixtures and the shape analysis works in XY.

The implemented estimates are `ceil(A_valid / s²)` accepted nodes, `A_valid / A_sampling` acceptance probability, and `ceil(N_target / P_acceptance)` attempts. The full-circle radius is `sqrt(k_target × A_valid / (π × (N_accepted − 1)))`. The shape prediction uses `(N_accepted − 1) × average_valid_area_within_R / A_valid`. The predicted attempt count is an expectation, so the runner sets a bounded budget of the greater of the estimate plus ten and twice the estimate, with an absolute maximum of 1,000. A shortfall is recorded and any subsequent mathematical radius uses the actual accepted count.

## Experiment design

Comparisons use the previous fixed **0.80 m WALK radius** on the calibrated node prefix, the full-circle radius, and the shape-adjusted radius. The original fixed-attempt Stage 6 and 7 results remain in their original locations. Each group uses seeds from the existing generators. Query anchors, directional attachment rules, and the **0.80 m query attachment radius** are shared across radius policies. The **1.10 m maximum connection distance** is a provisional study setting inherited from the largest Stage 7 sweep radius. Airspace is removed for this study. The two solid-wall queries cross the partition and are negative controls under WALK-only evaluation.

| Room | Map resolution (m) | Footprint radius (m) | Sampling area (m²) | Valid area at 1 cm probes (m²) | Predicted acceptance |
| --- | ---: | ---: | ---: | ---: | ---: |
| Open | 0.25 | 0.15 | 16 | 13.6900 | 85.56% |
| Solid wall | 0.25 | 0.10 | 16 | 12.7300 | 79.56% |
| Doorway | 0.10 | 0.12 | 25 | 20.9104 | 83.64% |
| Narrow corridor | 0.25 | 0.17 | 16 | 1.5006 | 9.38% |

All fixtures use a 0.03 m within-footprint variation limit and 0.08 m maximum step. Parameters are provisional simulation settings. Both samplers use identical settings within every room.

The first one-seed pilot used a 2 cm integration grid. It estimated corridor area at 1.4640 m², crossing a rounding threshold and selecting six instead of seven nodes at 0.50 m spacing. That sensitivity led to the 1 cm grid for the refined pilot and focused run. The 1 cm corridor result agrees with the independent strip calculation, 0.41 m × 3.66 m. The refined pilot used 0.50 m / degree 6 in all rooms and added 0.40 m / degree 4 and 0.60 m / degree 8 in the corridor. The five-seed run kept the first three rooms at 0.50 m / degree 6 and expanded the corridor comparison to 0.40/4, 0.50/4, 0.60/4 and 0.40/6. No full Cartesian sweep was used.

## Sampling results

All 70 pairs of seed and sampler in the focused run reached their accepted-node targets within budget. Every accepted count equalled its target. The 0.40 m corridor prefix is reused across its two degree targets, so the table lists it once. The trial CSV includes actual attempts, rejected samples and duplicates for every prefix. Across the 35 rows per sampler with fixed radius, including the repeated 0.40 m prefix at two degree targets, Uniform made 2,857 attempts with 1,747 rejections. Halton made 2,683 attempts with 1,573 rejections. Neither generator produced duplicate valid positions in these records.

| Room and spacing | Target and accepted N | Expected attempts | Uniform actual range | Halton actual range |
| --- | ---: | ---: | ---: | ---: |
| Open, 0.50 m | 55 | 65 | 59–69 | 61–65 |
| Solid wall, 0.50 m | 51 | 65 | 60–68 | 63–66 |
| Doorway, 0.50 m | 84 | 101 | 94–100 | 97–102 |
| Corridor, 0.40 m | 10 | 107 | 83–145 | 93–105 |
| Corridor, 0.50 m | 7 | 75 | 49–119 | 62–81 |
| Corridor, 0.60 m | 5 | 54 | 28–65 | 36–57 |

## Radius calibration and graph results

The refined pilot completed 36 trial rows and built 30 graphs. Four mathematical rows for corridor degree 8 exceeded the node-count ceiling. Two shape rows for 0.50 m / degree 6 exceeded the distance cap. The focused run saved **210 rows**. Its **180 built graphs** emitted **6,440 node records and 30,752 valid directed WALK edges out of 31,068 candidate directions**. The independent checks found zero false accepts, conservative false rejects or structural failures. The remaining 30 trial rows record capped shape targets and have empty graph metrics.

| Prediction MAE against the same built graphs | Uniform | Halton |
| --- | ---: | ---: |
| Full-circle | 3.43 | 3.91 |
| Shape-adjusted | 0.42 | 0.72 |

MAE is in candidate neighbors per node, with 85 distinct sample-prefix and radius combinations per sampler after removing five repeated fixed-radius corridor rows. These values compare both predictions at the same built radii. Comparing the **selected** radii on the 20 same-seed trials per sampler where shape selection was feasible gives a different comparison. For Uniform, mean absolute error from the target was **0.50 fixed, 1.61 full-circle, 0.52 shape**. For Halton, it was **0.72 fixed, 2.07 full-circle, 0.79 shape**. The shape model improved prediction and the full-circle selection, while the fixed radius happened to match the targets about as well in these cohorts. Halton's larger residual is consistent with the independent-uniform assumption being an approximation for a low-discrepancy sequence.

Each cell below is **median observed candidate degree · queries reached out of 10** across five seeds within that sampler. In each row the selected radii are identical across samplers because the target accepted counts were reached.

| Room and target | Sampler | Fixed 0.80 m | Full-circle | Shape-adjusted |
| --- | --- | ---: | ---: | ---: |
| Open, 0.50 m / 6 | Uniform | 6.25 · 9 | 4.84 · 7 | 5.53 · 9 |
| Open, 0.50 m / 6 | Halton | 5.71 · 10 | 4.36 · 10 | 5.02 · 10 |
| Solid wall, 0.50 m / 6 | Uniform | 5.53 · 0 | 4.35 · 0 | 5.84 · 0 |
| Solid wall, 0.50 m / 6 | Halton | 5.10 · 0 | 3.92 · 0 | 5.22 · 0 |
| Doorway, 0.50 m / 6 | Uniform | 5.93 · 4 | 4.50 · 0 | 5.43 · 2 |
| Doorway, 0.50 m / 6 | Halton | 5.29 · 8 | 4.05 · 8 | 5.02 · 8 |
| Corridor, 0.40 m / 4 | Uniform | 3.40 · 6 | 1.60 · 1 | 3.60 · 6 |
| Corridor, 0.40 m / 4 | Halton | 3.00 · 6 | 1.60 · 1 | 3.60 · 8 |

The full-circle / shape-selected radii for those four rooms were **0.696 / 0.763 m**, **0.697 / 0.814 m**, **0.694 / 0.771 m**, and **0.461 / 0.947 m**, respectively. At the shape-selected doorway radius, median valid-edge degree was **5.31 Uniform** and **4.95 Halton**, below candidate degrees 5.43 and 5.02. Every candidate direction was valid in the open and corridor cases.

Path length depends on which queries are reached. On the six corridor queries per sampler reached by both fixed and shape radii at 0.40 m spacing, median paired length change was **0.000 m** for both samplers. The shape radius reached two additional Halton queries. In the doorway Uniform cohort, the two queries reached under both fixed and shape radii were a median **0.765 m longer** after shape adjustment. Both policies reached the same eight doorway Halton queries with a median paired change of **0.000 m**. The CSV records every reachable path and leaves unreachable lengths empty. Solid-wall cross-partition reachability stayed zero for all methods.

### Corridor feasibility

At the 1.10 m cap, the shape model estimated maximum candidate degrees of **4.55** with ten nodes at 0.40 m spacing, **3.03** with seven nodes at 0.50 m, and **2.02** with five nodes at 0.60 m. Only the 0.40 m / degree 4 target among these degree-4 comparisons was feasible. With 0.50 m spacing the fixed policy reached **2/10 Uniform and 3/10 Halton** queries, and with 0.60 m it reached **2/10 for each**. The 0.40 m shape run targeted degree four, attained a median 3.60 for both samplers, and still missed queries. Local gaps and endpoint attachment both matter.

### Computation time

All times are measured in WSL with single-threaded BLAS settings. Per-room cold area calculation took **1.20–8.93 s** with 1 cm probes. The extra shape autocorrelation and CDF setup took **24–104 ms**, cached per room in the experiment. The median radius inversion took about **0.03 ms** in the shared feasible comparisons. Those same comparisons measured median cached totals of **125 / 118 ms** for the fixed radius, **92 / 87 ms** for the full-circle radius and **120 / 108 ms** for the shape radius, Uniform / Halton. The full-circle runs generally validated fewer candidate edges.

The CSV includes sampling time, connection time, parameter-calculation time, query and audit evaluation time, cold total and cached total. Cold total charges area setup for all policies and shape setup where used. Cached total omits per-room setup. Graph generation includes sampled-state validation plus graph connection. Total time excludes fixture construction, plot rendering and file output. The cold setup cost matters for one-off builds. Reuse would depend on valid-ground geometry remaining applicable.

## Verification and reproduction

The full standalone suite reported **516 passed** with the three existing Matplotlib warnings. The Stage 6 pilot reproduced the sampling, edge counts, snapshot hashes, queries, coverage, and audit records for all nine saved graphs. The Stage 7 pilot reproduced all 24 structural CSV rows when excluding generation time. The Stage 6.1 gate reproduced byte-for-byte with 64 passing checks. All six historical golden checksums passed.

In the existing WSL environment, run:

```bash
cd /home/amr/projects/m4_graph_generation
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg
out=$(mktemp -d)
timeout 100s .venv/bin/python -m scripts.benchmark_stage7_1_calibration --pilot --output-dir "$out/pilot_refined"
timeout 120s .venv/bin/python -m scripts.benchmark_stage7_1_calibration --output-dir "$out/main"
timeout 100s .venv/bin/python -m scripts.benchmark_stage7_1_calibration --pilot --area-spacing-m 0.02 --output-dir "$out/pilot_coarse"
timeout 160s .venv/bin/python -m pytest -q -p no:cacheprovider
timeout 75s .venv/bin/python -m scripts.benchmark_stage6 --pilot --output-dir "$out/stage6"
timeout 75s .venv/bin/python -m scripts.benchmark_stage7_walk_radius --seeds 2 --output-dir "$out/stage7"
timeout 30s .venv/bin/python -m scripts.audit_stage6_support --output "$out/support.json"
cmp artifacts/stage_6_1/walk_support_gate.json "$out/support.json"
(cd golden && sha256sum -c SHA256SUMS)
```

The coarse reproduction command uses the current negative-control query labels. The saved coarse pilot predates that label correction and used the same anchors. Runtime is observational and changes between runs.

- [Coarse pilot CSV](artifacts/stage_7_1_calibration/pilot/runs.csv) · [Refined pilot CSV](artifacts/stage_7_1_calibration/pilot_refined/runs.csv)
- [Focused CSV](artifacts/stage_7_1_calibration/main/runs.csv) · [Settings and anchors](artifacts/stage_7_1_calibration/main/settings.json)
- [Prediction comparison](artifacts/stage_7_1_calibration/main/degree_calibration.png) · [Corridor reachability](artifacts/stage_7_1_calibration/main/corridor_queries.png)

## Recommended ranges for the next K-nearest experiment

- Open and doorway geometries are suitable for an initial **K of 4–6**, using **0.50 m spacing** as the common calibrated starting point. Compare against the measured radius baselines with a provisional distance cap in the **0.80–1.10 m** range.
- In the corridor, start at **0.35–0.40 m spacing** and **K of 2–4**, keeping the 1.10 m cap for an initial paired comparison. The tested 0.40 m density supported degree four only near the upper end of that distance range. The 0.35 m point is proposed for the next experiment and was not measured here.
- For a degree-six radius benchmark in this corridor, the shape estimate at 1.10 m implies at least **13 accepted nodes**. A spacing near **0.34 m** targets that count under the area equation. This prediction needs a reachability test.
- Compare candidates and valid directed edges separately. Hold each sampler's accepted prefix and attachments fixed, and report route success across the same seeds and queries. The solid wall can remain a negative control.

The study uses four synthetic flat fixtures, two fixed queries per fixture and five seeds. The mask is a finite-resolution estimate, the degree model assumes independent uniform points, and degree targeting leaves the placement of local gaps unresolved. Broader queries and terrains, and real M4 limits, remain open.
