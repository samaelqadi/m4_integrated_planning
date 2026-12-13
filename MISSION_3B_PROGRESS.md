# Mission 3B progress

## Final targeted refinement

Froze 16 recommendations. The original campaign and selection were preserved. The additional work produced **198 records** across the new paired panel, diagnostic controls and selective memory profiling. All 198 passed independent audits. There were 186 timed builds and 12 equivalent-result reuses. Focused regression reported **38 passed in 5.87s**.

The panel used development corridor and uneven-surface fixtures and the optimization multiroom fixture. None was used to select the initial Mission 3B profiles. PRMs used paired seeds 43 and 59. Lattices ran once per effective setting and fixture. The selection gate protects successful query coverage, including previously measured coverage when comparable. It promotes added reach or a repaired known maze miss where coverage is preserved. With unchanged reachability, promotion requires a Pareto improvement in distance-first metres, rotation-first radians, generation CPU and retained memory on paired records. **5 profiles changed.** The table shows finalist coverage and paired challenger-minus-incumbent deltas. Both route objectives, all physical metrics, action counts, wall time, and per-case gains/losses are in the paired records. For the two fixed uniform KNN families, the table compares the follow-up K=9 challenger when there was no promotion.

| Algorithm | Strategy | Final recommendation | Feasible reached | Compared challenger Δ m / rad | Δ CPU / memory |
|---|---|---|---:|---:|---:|
| h4 | fixed | stride=1 | 3/3 | +0.001 / +0.040 | -708.5 ms / -1731.9 kB |
| h4 | adaptive | stride=2, span factor=0.637 | 3/3 | +0.001 / +0.040 | -708.5 ms / -1731.9 kB |
| h8 | fixed | stride=1 | 3/3 | +0.001 / +0.040 | -1465.8 ms / -3436.6 kB |
| h8 | adaptive | stride=2, span factor=0.637 | 3/3 | +0.001 / +0.040 | -1465.8 ms / -3436.6 kB |
| uniform radius | fixed | N=104, R=1.075 | 6/6 | +0.043 / +0.479 | -1296.3 ms / -1286.7 kB |
| uniform radius | adaptive | s=0.35, degree=16, cap=1.3 | 6/6 | -0.011 / -0.218 | +592.5 ms / +435.1 kB |
| uniform knn | fixed | N=96, R=1, K=9 | 6/6 | +0.000 / +0.000 | -55.3 ms / -103.9 kB |
| uniform knn | adaptive | s=0.4, degree=12, cap=1.3, K=8 | 5/6 | -0.010 / -0.409 | +113.2 ms / +184.4 kB |
| uniform backfill | fixed | N=96, R=1, K=9, B=16 | 6/6 | +0.000 / +0.000 | -54.0 ms / -111.1 kB |
| uniform backfill | adaptive | s=0.4, degree=12, cap=1.3, K=8, B=20 | 5/6 | -0.010 / -0.409 | +120.1 ms / +185.1 kB |
| halton radius | fixed | N=104, R=1.075 | 6/6 | +0.021 / +0.428 | -1916.8 ms / -1986.9 kB |
| halton radius | adaptive | s=0.35, degree=12, cap=1.3 | 6/6 | +0.009 / +0.238 | -454.7 ms / -615.3 kB |
| halton knn | fixed | N=104, R=1.075, K=9 | 6/6 | +0.032 / +0.648 | -600.0 ms / -834.0 kB |
| halton knn | adaptive | s=0.35, degree=12, cap=1.3, K=9 | 6/6 | +0.041 / +0.743 | -323.3 ms / -444.8 kB |
| halton backfill | fixed | N=104, R=1.075, K=9, B=18 | 6/6 | +0.032 / +0.648 | -627.8 ms / -858.1 kB |
| halton backfill | adaptive | s=0.35, degree=12, cap=1.3, K=9, B=18 | 6/6 | +0.034 / +0.488 | -357.0 ms / -424.3 kB |

### Findings

- The three seed-11 adaptive uniform maze misses reached their sampling targets and had valid attachments at both ends. Their start-reachable and goal-reachable physical sets were disjoint. The shortest independently safe crossing was 1.046 m for radius and 1.494 m for KNN/backfill, beyond their effective 0.974 m and 1.126 m radii. Raising backfill budget without changing the candidate radius or sample prefix cannot expose that crossing. Exact control outcomes: uniform radius (s=0.35, degree=16, cap=1.3): reached. uniform knn (s=0.4, degree=12, cap=1.3, K=8): missed. uniform knn (N=42, R=1.5, K=7): missed. uniform knn (N=62, R=1.12601, K=7): missed. uniform backfill (s=0.4, degree=12, cap=1.3, K=8, B=20): missed. uniform backfill (N=42, R=1.5, K=7, B=14): missed. uniform backfill (N=62, R=1.12601, K=7, B=14): missed. uniform backfill (N=42, R=1.12601, K=7, B=24): missed. [Maze diagnosis](artifacts/mission_3b_ground/final_targeted/maze_diagnosis.json)
- In the corridor, fixed uniform profiles targeting 96 and 104 positions both reached the 384-attempt cap with the same realized 51 or 53 positions. At seed 59, increasing K from 8 to 9 at R=1.0 m restored both routes. Increasing R from 1.0 to 1.075 m with K=8 did not. The K=9 profiles were then paired on all three validation fixtures. Across the new PRM validation panel, 28 of 154 actual sampled builds fell short of N and exact XYZ filtering excluded 78 planar candidate pairs. [Corridor control plan](artifacts/mission_3b_ground/final_targeted/corridor_control_plan.json)
- Effective stride 2 reduced the H8 corridor's traced peak allocation from 945 to 215 kB and retained graph memory from 920 to 220 kB. The same seed's fixed Halton radius profiles realized 52 positions each and their peak estimates were 2,039 and 1,923 kB. The adaptive uniform backfill challenger increased the traced peak from 98 to 123 kB. These are six targeted Python-allocation profiles on one fixture. [Peak allocation records](artifacts/mission_3b_ground/final_targeted/profile_corridor_above_development.jsonl)
- The adaptive uniform KNN and backfill recommendations each recovered multiroom seed 43, still missed seed 59, and did not recover the seed-11 maze. Cheaper Halton radius settings kept all six feasible validation routes, with longer routes or more rotation on the paired medians. These profiles remain resource alternatives.
- The campaign reused the area, spacing, acceptance, binomial budget, circle radius, FFT shape and clearance equations. The radius-only diagnostic tested a larger degree target and the KNN crossing control tested R=1.50 m at the existing N. The latter was a diagnostic, with no direct promotion from the single-case fixed override. The finite panels support these selections among tested profiles. Held-out validation, Mission 3C and the final Cost Function remain pending.

[Final frozen recommendations](artifacts/mission_3b_ground/selected.json) · [Paired parameter coverage](artifacts/mission_3b_ground/final_targeted/parameter_coverage.json) · [Final raw records and plans](artifacts/mission_3b_ground/final_targeted/) · [Focused test log](artifacts/mission_3b_ground/final_targeted/pytest.txt)

The added runner is [finalize_ground_mission3b.py](scripts/finalize_ground_mission3b.py). Run `python -m scripts.finalize_ground_mission3b` for validation and maze controls, then repeat with `--extras` for corridor controls, tuned profiles and memory, and `--freeze` to regenerate the selection. [Focused selection guard](test/test_mission3b.py)

## Initial campaign

Optimized H4, H8 and the six heading-aware PRMs individually. The campaign produced **1,640 records** (960 coarse, 648 refinement, 16 interaction, and 16 representative profile records). It required 1,548 timed builds and 14 separately traced memory rebuilds. Equivalent effective configurations reused 92 records. The main campaign took about 13.9 minutes on this workspace. All fixtures were from the development and optimization splits.

**Independent audit and regression.** 1,640/1,640 records passed, including 16/16 memory-profile records. 80 passed, 3 deselected in 13.25s. Known-feasible misses remain in the coverage counts. [Raw records and manifest](artifacts/mission_3b_ground/) · [Focused tests](artifacts/mission_3b_ground/pytest.txt)

## Initial recommendations

Recommendations are per algorithm and strategy. Choices required every refinement record to pass the audit, then prioritized feasible reachability, median distance on distance-first routes, median absolute rotation on rotation-first routes, median generation CPU and retained memory in that order. Pareto comparisons of physical and resource metrics used identical reached-query sets. The selection file retains alternatives with other trade-offs, including different cases reached. The table lists benchmark profiles and refinement medians over reached queries. Radius, spacing and caps are in metres.

| Algorithm | Strategy | Frozen profile | Feasible reached | Median m / rad | Pareto alternatives |
|---|---|---|---:|---:|---:|
| h4 | fixed | stride=1 | 5/5 | 3.756 / 0.363 | 1 |
| h4 | adaptive | stride=2, span factor=0.637 | 5/5 | 3.756 / 0.403 | 3 |
| h8 | fixed | stride=1 | 5/5 | 3.756 / 0.363 | 1 |
| h8 | adaptive | stride=2, span factor=0.637 | 5/5 | 3.756 / 0.403 | 3 |
| uniform radius | fixed | N=104, R=1.075 | 10/10 | 3.776 / 1.112 | 3 |
| uniform radius | adaptive | s=0.35, degree=12, cap=1.3 | 9/10 | 3.821 / 2.302 | 3 |
| uniform knn | fixed | N=104, R=1.075, K=9 | 10/10 | 3.931 / 2.960 | 3 |
| uniform knn | adaptive | s=0.425, degree=10, cap=1.175, K=7 | 9/10 | 4.011 / 4.672 | 3 |
| uniform backfill | fixed | N=104, R=1.075, K=9, B=18 | 10/10 | 3.837 / 2.903 | 3 |
| uniform backfill | adaptive | s=0.425, degree=10, cap=1.175, K=7, B=14 | 9/10 | 4.011 / 4.672 | 3 |
| halton radius | fixed | N=104, R=1.075 | 10/10 | 3.786 / 1.230 | 3 |
| halton radius | adaptive | s=0.35, degree=12, cap=1.3 | 10/10 | 3.791 / 1.457 | 3 |
| halton knn | fixed | N=104, R=1.075, K=9 | 10/10 | 3.813 / 2.375 | 3 |
| halton knn | adaptive | s=0.35, degree=12, cap=1.3, K=9 | 10/10 | 3.811 / 1.968 | 3 |
| halton backfill | fixed | N=104, R=1.075, K=9, B=18 | 10/10 | 3.813 / 2.375 | 3 |
| halton backfill | adaptive | s=0.35, degree=12, cap=1.3, K=9, B=18 | 10/10 | 3.811 / 1.968 | 3 |

A fixed PRM holds N/R/K/B constant as applicable and calculates an attempt cap from the observed valid fraction. An adaptive PRM derives N and R per snapshot from its frozen s, degree and radius cap. Its effective KNN target degree is bounded between K and 2K and capped at 12. Adaptive lattice stride is the lesser of nominal stride and floor(span factor × observed span / resolution), with a one-cell minimum. The fixed/adaptive rules in the runner apply these profiles without map-specific overrides. [Selected profiles and Pareto alternatives](artifacts/mission_3b_ground/initial_selected.json)

## Joint search and mathematical checks

- Screened 88 profiles across open room, clutter, doorway, maze, ramp and partial observation, with paired PRM seeds 7 and 19. Refined or retested 60 profiles on open room, corridor, multiroom, uneven terrain, maze and a solid-wall control, using paired seeds 11 and 29. Lattice runs used one deterministic seed per fixture. For each bucket the runner retested the two coarse leaders and varied neighboring combinations jointly. Fixed lattices exhausted their four discrete strides in the coarse stage. Boundary refinement extended fixed PRM density to N=104 and tested adaptive spacing down to 0.35 m and caps up to 1.30 m. All six fixed PRMs selected N=104 and R=1.075 m, so the winning densities remain near the edge of this search.
- Reused N = ceil(A_valid/s²), p = A_valid/A_sampling and ceil(N/p). Lattice spacing is stride × grid resolution. NumPy and SciPy supplied the mask and distance transform. The existing FFT mask autocorrelation supplied A_mean(R). Both the circle estimate R = √(degree × A_valid / (π × (N−1))) and the shape model degree = (N−1) × A_mean(R)/A_valid were recorded. A shape target above the achievable degree at the cap uses the capped radius and records the shortfall in the estimate. Accepted directed neighbors still depend on XYZ distance, K, B and validation. SciPy Halton and uniform sampling reused the existing seed streams and compatible accepted prefixes.
- The attempt planner stressed p to 0.8p and sought a modeled binomial shortfall risk of at most 5%, subject to a hard cap of 384 attempts. The binomial probability is a planning approximation for estimated, changing acceptance and dependent Halton points. 48 of 1468 actual PRM builds missed their N target, with maximum shortfall 62. XY admitted 192 extra directed pairs out of 976,390 over the actual XYZ cutoff.
- At seed 31, increasing uniform radius from 0.8 to 1.0 m in the maze added 80 checks at N=40 and 212 at N=64, with no recovered route. In the corridor, the increase added 98 and 224 checks without shortening either distance-first route. The higher corridor N target stopped at 57 accepted positions. Halton backfill B=8 versus B=4 added 5 valid maze edges at s=0.50 m and 2 at s=0.625 m, with no recovered maze route. It made no difference in the corridor at either spacing. [Coarse coverage](artifacts/mission_3b_ground/coarse_coverage.json) · [Refinement coverage](artifacts/mission_3b_ground/refinement_coverage.json) · [Interaction plan](artifacts/mission_3b_ground/interaction_plan.json)

## Performance and remaining limitations

Across the selected refinement rows, feasible misses by family were maze bottleneck dead end 3. The solid-wall control was reached in 0 selected refinement rows. All 160 partial-room coarse records were preserved. Selected refinement graphs used 136–7,904 heading states, 94.93–4,432.79 ms generation wall and 92.94–4,318.06 ms CPU. Selected retained estimates ranged from 109.92–7,820.70 kB. The serial clutter probe measured 819.68–5,959.86 kB peak traced allocations. These measurements cover Python allocations and retained object estimates. Wall time for the search may include worker contention. Median cold calibration was 144.19 ms and the warm-context decision median was 0.99 ms. Full independent auditing and query evaluation are logged apart from generation and profiling.

The frozen profiles are the strongest tested under this selection and fixture panel. Sparse or constrained sampled roadmaps can still miss known-feasible queries, especially in the maze. A two-seed refinement per PRM limits consistency claims. The planar approximation and the global lattice span proxy do not resolve local bottlenecks. Comprehensive optimized comparisons, replay maintenance and the final Cost Function remain outside this checkpoint.

## Changed files and resumption

- [optimize_ground_mission3b.py](scripts/optimize_ground_mission3b.py) defines both panels, paired joint profiles, incremental JSONL journaling, effective-build reuse, selection and representative profiling.
- [heading_reference.py](m4_planning_core/heading_reference.py) checks lattice cell/bin/turn completeness and PRM rotation topology. It uses SciPy cKDTree to find a conservative candidate superset, applies the exact XYZ cutoff, and caches ordered swept-geometry results within a snapshot. Earlier independent reference results remain available.
- [benchmark_mission1.py](scripts/benchmark_mission1.py) separates optional memory profiling, reuses snapshot audit context and compares exact sums of represented primitive metrics for deterministic ties. [test_mission3b.py](test/test_mission3b.py) covers missing records, numerical ties and interrupted journals.

Resume from the same workspace and source manifest with:

~~~bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLBACKEND=Agg .venv/bin/python -m scripts.optimize_ground_mission3b --output-dir artifacts/mission_3b_ground --workers 6
~~~
