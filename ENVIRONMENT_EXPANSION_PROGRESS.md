# Mission 1 — Environment expansion and validation foundation

This checkpoint preserves the Stage 6–9 and Stage 8.1 implementations and historical artifacts. The expansion defines synthetic development, optimization and held-out layouts, censored map inputs, replay frames, independent motion witnesses and reusable benchmark adapters. No parameter sweep, algorithm selection, heading-aware PRM or new Stage 9.2 work is in scope.

## Checkpoints

- Verified the existing repository inventory and wrote a reusable preliminary baseline before receiving the detailed prompt. Its eight smoke graphs passed. The artifacts are under `artifacts/mission_1_repository_baseline/`.
- Implemented the detailed Mission 1 fixtures, reference audit, plan matrix, smoke runner and atlas. The first expanded run built 44 development graphs. Optimization and held-out fixtures were outside that run.
- The independent ramp check rejected the first proposed gentle slopes because discrete terrain bands spanned by the footprint exceeded the support range. The gentle values were reduced and a distinct steep negative case was kept. The OMPL wall reference initially read empty PlannerData before calling the extraction API; the harness now explicitly exports the roadmap. No production algorithm changes were needed.

## Environment coverage and intended use

There are **117 reproducible fixtures across 26 families**, with **39 each** in development, optimization and held-out. A seed and split determine each layout. The benchmark runs only development fixtures and rejects held-out trial requests. The published fixture configuration includes development and optimization geometries and queries. The held-out rows expose IDs and applicability, while their geometry and queries are excluded from that export. This is a protocol separation within one repository; it is not an access-control boundary.

All constraints are provisional simulation parameters. Ground uses a 0.15 m disk, 0.03 m support-variation limit and 0.08 m step limit. Flight uses a 0.15 m sphere and the existing directional transition envelope. The mission fixtures use 0.125 m ground cells and air voxels. Obstacles that overlap a raster element can reduce observed feasibility relative to the analytic truth.

| Families | Rescue relevance and weakness exercised | Independent expectation and limitation |
| --- | --- | --- |
| Open room, clutter | Baseline coverage over varying size and aspect ratio; sparse placement near debris | Clear setup or bypass witness; clutter uses seeded boxes, without deformable debris. |
| Solid wall, disconnected regions | Ground-first operation must respect partitions; detects false links between components | Full partition blocks a WALK crossing; local rooms can still be traversable. |
| Doorway, corridor | Common rescue bottlenecks stress sampling, grid phase and connectivity | Passages are below, at or above the 0.30 m disk diameter. Closed-contact equality fails. Raster clearance may be more restrictive. |
| Multiroom, maze/bottleneck/dead end | Routes around staggered partitions test coverage, corners and heading attachments | Explicit piecewise-linear routes witness connectivity; they do not establish that a given roadmap will recover the route. |
| Ramp/slope, rough steps | Sloped and damaged floors test discretized height, envelope support and missed thin bands | Gentle rasterized risers fit the support limit; a steep full-width ramp and a rough band do not. The oracle uses the represented 2.5D relief, without traction modelling. |
| Uneven surface, raised platform | Hazard avoidance and a full-width no-WALK crossing | The uneven patch blocks a direct move but has a known bypass. The raised step exceeds the provisional limit. No compliance or articulated contact dynamics. |
| Partial room, progressive discovery, expanding mapped area | Observed evidence governs what the robot may enter as mapping proceeds | The physical witness can be clear while its corridor or goal is unobserved. Replay expands the known area within a fixed world frame. Grid resizing and map uncertainty are not modeled. |
| Dynamic obstacle, blocked/reopened route | Detects future stale edges and validates recovery after blockage clears | Moves a box or toggles a full partition over three snapshots. These runs rebuild from scratch; no incremental update latency or moving-obstacle prediction is claimed. |
| Open air, varying ceiling, low ceiling | Flight coverage and vertical constraints in tight indoor spaces | Open flight witnesses are clear. A 0.25 m ceiling cannot contain the 0.30 m sphere. These are synthetic volumetric observations. |
| Overhead obstacle, restricted air | Tests conservative 3D clearance, narrow usable altitude bands and route loss from sparse altitude placement | A low or side bypass is analytically clear. Coarse lattice samples can lie outside its usable height band. No flight dynamics or propeller wash. |
| Unknown air | Avoid treating occluded space as confirmed free flight volume | The same direct segment is physically feasible and unavailable in the observed snapshot; an observed detour may exist in other layouts. |
| Flight-assisted crossing | Ground-first route can require a validated change of mode across a low obstruction | The WALK-only crossing is impossible; a known WALK–TAKEOFF–FLY–LAND–WALK witness clears the partition. Flight mapping evidence and hardware envelopes remain unconfirmed. |
| Takeoff regions, landing regions | Directional transition feasibility matters independently of air connectivity | Separate clear and blocked staging probes for each direction using existing contact-column, staging and swept-sphere checks. No measured morphing or thrust model. |

Physical truth is immutable fixture geometry and represented terrain. Production builders receive only the censored `WorldModel` and their provisional settings. Ground masks take precedence over occupied and free cells alike and erase hidden heights; aerial masks hide both occupied and free voxels. Tests changed concealed physical solids and confirmed identical observed input arrays. The independent audit uses analytic segment/disk and segment/sphere geometry, a separate ray/box-contact oracle for uneven raster terrain, and the existing analytic transition reference. Reference witnesses are separate from any graph result. A blocked single motion carries no global infeasibility claim, and a valid detour can still succeed.

[Environment inventory](artifacts/environment_expansion/environment_coverage.csv) · [Development/optimization fixture definitions and witness coordinates](artifacts/environment_expansion/environment_configs.json) · [Ground atlas](artifacts/environment_expansion/ground_baseline_atlas.png) · [Replay atlas](artifacts/environment_expansion/observation_replay_atlas.png) · [Aerial XZ atlas](artifacts/environment_expansion/aerial_atlas.png)

## Smoke results and benchmark support

The smoke runner completed **44 builds across all 39 development fixtures**, with **2,078 states, 15,596 edges and zero independent feasibility findings**. Desktop WSL graph-generation time ranged from **1.45 to 391 ms**. These are smoke timings at small fixed configurations and provide no Jetson estimates or algorithm rankings.

| Outcome across 49 query trials | Count |
| --- | ---: |
| Known feasible witness reached | 19 |
| Known feasible witness missed | 6 |
| Physical infeasibility control | 13 |
| Known witness lacked observed evidence | 7 |
| Alternate fully observed route found | 2 |
| Blocked witness without a global route claim | 2 |

Three of the six misses had no endpoint attachments (open H4, maze H8, lower-altitude ceiling probe). Three had attachments without a graph path (open Random radius, overhead lattice, and flight-assisted Random multimodal). The smoke runner retains misses. No valid configuration was eliminated. The progressive discovery sequence changed from unobserved to reachable; the full-wall sequence went reachable → physically infeasible → reachable.

The benchmark separates observation construction, graph CPU and wall time, and independent audit/reference query evaluation. It records regular unique samples separately from staging additions and heading states, directed edge counts and components, candidate traces where exposed, route lengths, rotations, flight distance, and mode transitions. The reference uses Dijkstra only in the benchmark (unit-action search for the heading adapter). It never adds its virtual attachment arcs to the production graph. Peak memory, cached calibration timing, and incremental update timing remain unavailable for these smoke adapters; the fields are empty. Heading retained-memory accounting and deterministic candidate instrumentation remain gaps. Stored seeds, settings, dimensions, constraints and library versions support repeatability.

The **17,199-row coverage matrix** contains **147 algorithm or planned combination IDs**. It distinguishes developed baselines, embedded aerial components, future variants, not-applicable rows, pending work, tested/failed smoke outcomes and held-out rows. It includes heading H4/H8, heading Random/Halton radius, candidate-limited and backfilling KNN, direct and local aerial alternatives, retained-ground × retained-flight slots, and replay comparisons. The backfilling policies remain planned. It records the joint search axes, fixed/adaptive strategy and future seed set. It does not fix acceptance budgets, optimization ranges, or quality thresholds.

[Benchmark records](artifacts/environment_expansion/smoke.jsonl) · [Algorithm, environment and parameter matrix](artifacts/environment_expansion/algorithm_parameter_coverage.csv)

## Calibration and external validation

The existing ground density and shape-adjusted radius functions are preserved. The new flight helpers encode the agreed volume/spacing and spherical-neighborhood equations, with unreachable degree and distance-cap handling. Independently estimated observed-centre area and volume are reported on a **0.25 m probe grid** for one development example per family. They are coarse, can miss narrow valid regions, and do not set smoke parameters. For example, the open-air and masked-air fixtures had estimated valid volumes of **8.75 m³ and 6.25 m³**, and the low ceiling gave **0 m³**. These are simulations, not verified operational air volumes.

For 256 synthetic uniform points and target degree 12, the 2D circle approximation produced **10.63** mean neighbors in a square and **9.77** in a thin rectangle. The 3D sphere approximation gave **9.77** in a cube and **5.20** in a thin slab. The effect is boundary truncation; the model is an initial guess rather than a matched-degree guarantee. Joint parameter searches remain reserved.

The new SciPy and NetworkX checks cover multiroom, partial evidence, ramp, and uneven ground with shared sampled positions. Shapely supplies an independent 2D distance check for solid-wall and open-door witnesses. The pinned PythonRobotics generator matched independent backfilling neighbors in a wall fixture, without Dijkstra. Its point-obstacle model and backfill policy differ from production. OMPL 2.0.3 constructed and exported a wall-obstacle PRM; the verified focused run extracted **67 vertices and 1,054 directed adjacency records**, with no independently detected wall crossing. OMPL uses a separately seeded flat R² state space; this checks construction and validation, not matched sampling or uneven-terrain equivalence. The latter remains out of scope for both external R² examples; internal analytical terrain checks cover uneven cases and external graph libraries check their connectivity and candidate sets. Stage 8.1 ground/flight reference work remains available.

[Calibration examples](artifacts/environment_expansion/calibration_examples.csv) · [Reference versions](artifacts/environment_expansion/external_versions.json) · [External reference test log](artifacts/environment_expansion/external_references_verified.txt)

## Verification and changed files

- Verified full historical suite with references present: **585 passed, 0 failed, 0 skipped**, with three existing Matplotlib warnings. The focused external run had **30 passed**. All six Stage 0 golden checksums passed. Preliminary logs record the missing temporary dependencies and the OMPL extraction failure before correction.
- Added `m4_planning_core/mission1_environments.py`, `mission1_oracle.py`, `mission1_parameters.py`; `scripts/benchmark_mission1.py`, `scripts/mission1_atlas.py`, and the preliminary inventory runner `scripts/mission1_baseline.py`; `test/test_environment_expansion.py` and `test/test_mission1_baseline.py`; this report and the two new artifact directories.
- No existing production PRM, lattice, transition validator, Cost Function schema, or historical artifact was changed. The preliminary inventory wrapper adjusted only dormant contact/support defaults for a larger ground-only footprint, because the existing shared configuration validates transition fields even when no air layer is supplied.

[Verified full-suite log](artifacts/environment_expansion/pytest_verified.txt)

## Reproduce

From the WSL repository root, in the existing virtual environment:

```bash
export MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
timeout 105s .venv/bin/python -m scripts.benchmark_mission1 --output-dir "$out/expansion"
timeout 30s .venv/bin/python -m scripts.mission1_baseline --output-dir "$out/legacy_baseline"
mkdir -p .pytest_cache/mission1-reference-deps
.venv/bin/python -m pip install --only-binary=:all: --no-deps --target .pytest_cache/mission1-reference-deps networkx==3.4.2 ompl==2.0.3 shapely==2.1.2
curl -fsSL https://raw.githubusercontent.com/AtsushiSakai/PythonRobotics/ef64608ceb0012f2a0b3d532fddc80243e807cfa/PathPlanning/ProbabilisticRoadMap/probabilistic_road_map.py -o .pytest_cache/mission1-reference-deps/probabilistic_road_map.py
timeout 145s env -u PYTHONPATH -u PYTHONHOME PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 M4_REFERENCE_DEPS=.pytest_cache/mission1-reference-deps .venv/bin/python -m pytest -q -p no:cacheprovider
(cd golden && sha256sum -c SHA256SUMS)
```

## Review checkpoint

Review fixture splits, query anchors and operating envelopes before proceeding. Agree on minimum quality thresholds, resource limits and joint optimization ranges, then complete the ground alternatives under common heading and primitive semantics. Future work must measure replay latency, cold and reused calibration costs and Jetson resource use before selecting ground or flight configurations. Combined ground and flight methods need their own transition and route evaluation. Ranking uses mandatory physical and observed feasibility, followed by quality and computational Pareto comparisons.
