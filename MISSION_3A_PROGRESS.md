# Mission 3A progress

The common ground benchmark now compares H4, H8 and the six heading-aware PRMs using the same fixtures, observation model and 0.8 m endpoint attachment cap. Every reachable query reports two routes. One minimizes XYZ travel distance, then absolute rotation. The other minimizes absolute rotation, then XYZ travel distance. Both use fewer actions as the third criterion and stable state-ID order to resolve remaining ties. Distances, turn counts, total absolute turn and actions include endpoint motions. Zero-action aliases remain available. The historical action-count mode and position-only benchmark entry points remain available.

The comparison independently checks graph records and swept motions, then reconstructs lattice stride candidates or PRM XYZ candidate lists. For PRM it checks distance/ID ordering where applicable, each candidate's verdict, and the radius, K and budget stopping rules. Physical forward checks and accepted directed connections are counted separately from rotation edges. The JSONL records mapping, graph CPU/wall time, independent audit time, query time, retained memory and a separate generation memory-profile rebuild. The peak is Python allocation as traced by `tracemalloc`. Retained memory uses object-size estimates. Neither is process RSS. The profiled rebuild must equal the timed build.

## Proposed joint search ranges

The following are search proposals for the 0.125 m development raster. They are simulation settings. Keep the starting and goal poses, attachment cap, evidence, seed streams and validators paired across comparisons.

| Algorithms | Fixed search | Adaptive search |
|---|---|---|
| H4 and H8 | Strides 1, 2, 3 and 4 cells, or 0.125–0.50 m. Compare both headings at each paired stride. | Start with a nominal stride of 2–4 cells and reduce it when the estimated valid-space span is smaller. Include one-cell coverage checks in narrow or uneven regions. |
| Uniform and Halton radius | N in {24, 40, 64, 96} and R in {0.625, 0.80, 1.00, 1.25} m. Use the full radius candidate list as a control. | s in {0.375, 0.50, 0.625} m, target candidate degree in {4, 6, 8, 12}, and a radius cap in {0.80, 1.00, 1.25} m. |
| Uniform and Halton ordinary KNN | Same N and R range, with K in {3, 4, 6, 8}. Uncapped check budget is equivalent to B = K for ordinary KNN. | Same s and radius-cap range, with K in {3, 4, 6, 8}. Choose a pre-validation candidate-degree target between K and 2K within the proposed degree range. |
| Uniform and Halton backfill KNN | Same N, R and K range, with B in {K, 2K, 3K}, capped at 24 checks per source. | Same adaptive N and R calculation as ordinary KNN, with the same K/B options. Pair B = K and B = 2K to measure the benefit of additional checks. |

For sampled roadmaps N is the number of accepted unique physical positions, s is a target spacing, R is the maximum XYZ connection distance, K is a physical-neighbor cap, and B caps candidate checks per physical source. The existing equations set `N = ceil(A_valid / s²)` and estimate candidate degree by `(N − 1) × A_mean(R) / A_valid`. The full-circle approximation uses `πR²` for the mean area. Shape calibration uses the valid-mask pair distance distribution. A requested degree cannot exceed N − 1. When the shape solve exceeds the radius ceiling, record the ceiling and its achievable estimate. For backfill, the degree is pre-validation and K counts valid outgoing neighbors. Ordinary KNN consumes a slot even on a failed check.

Four cells give a 0.50 m axial step or about 0.707 m for an H8 diagonal on flat ground. Smaller strides are useful when valid centers cluster in narrow corridors or are broken up by relief. The pilot's lattice rule caps the nominal spacing using twice the lower-quartile distance to invalid space on the probed mask. This is a global proxy and can miss a narrow bottleneck in a mostly open room. Include narrow-corridor, bottleneck and uneven-terrain strata. Candidate area, raster support and swept motion answer different questions. For PRMs compare realized XY and XYZ degrees on the same accepted positions and report the lost pairs and valid connection rate before choosing R or K. For any new map resolution, express the lattice range in cells and reassess the spacing and radius range against representable clearance and support.

The sampling budget uses the existing estimated acceptance probability and records ceil(N/p) as an expectation. For the pilot, cap attempts at 160 and size the budget to a modeled shortfall probability at or below 5% when possible, using an acceptance rate of 0.8p in a binomial model. A proposed Mission 3B ceiling is 384 attempts per run, with the same explicit capped risk and observed shortfall reporting. Probe discretization, duplicates and Halton dependence make the estimate a planning heuristic. Keep shortfalls in the results, record realized N and avoid claiming matched density when it differs. In addition to fixed versus adaptive end-to-end trials, pair the same samples at equal realized N when isolating radius or connection-policy effects.

## Development pilot

**19 trials across five development fixtures, zero audit findings.** No held-out runs. All eight methods ran on the open room at seed 7. The four ramp trials compared fixed N = 24 and R = 0.8 m with adaptive s = 0.50 m and target candidate degree 6.

| Case | Observed result |
|---|---|
| Open room | H4/H8 both reached at 2.761 m and 0.679 rad over 10 actions. All three Halton variants reached at 3.215 m and 3.444 rad over 11 actions. All three uniform variants missed at the tested settings. |
| Ramp, uniform radius | The fixed run missed. Adaptive N = 42 and R = 0.763 m gave a distance-first route of 2.977 m and 3.088 rad, and a rotation-first route of 3.014 m and 2.923 rad. Both used 14 actions. |
| Ramp, Halton radius | The fixed run missed. At the same adaptive settings, the distance-first route was 3.128 m and 4.162 rad, and the rotation-first route was 3.313 m and 3.316 rad. Both used 15 actions. |
| Corridor above threshold | Adaptive H4/H8 used stride 1 and reached at 2.756 m and 0.363 rad. Fixed Halton backfill accepted 23 of 24 positions at the attempt cap and reached. Adaptive Halton backfill reached with N = 8 and R = 1.25 m. At that ceiling the shape model estimated degree 3.83 against the target of 6. |
| Solid wall and partial observation | Both remained unreachable under both objectives. |

The ramp's adaptive shape estimate was degree 6. The measured XYZ means were 6.29 for uniform and 5.14 for Halton. Across those two runs, 444 directed candidate pairs had a height change. None crossed the planar-to-XYZ radius cutoff. A focused boundary test confirms XYZ can exclude planar neighbors at the cap. The adaptive ramp expected 49 attempts and allowed 70. The pilot is one seed and changes N and R together on the ramp. Treat the differences as benchmark verification and retain every algorithm.

Generation took 16–461 ms wall and 15–454 ms CPU. Audit took 44 ms–8.45 s and query evaluation took 13–693 ms. Profiled rebuilds took 0.13–4.27 s. Peak traced generation allocations were 33–884 kB and retained estimates were 25–920 kB. Cold calibration including the area/shape setup took 39–106 ms. Reused calibration context reduced decision time to under 0.8 ms. The cold measurement includes common pilot diagnostics even when a fixed strategy only needs the budget estimate. [Pilot JSONL](artifacts/mission_3a_ground_pilot/pilot.txt)

**Focused tests** — 68 passed, one historical study deselected. Covered the two objectives and attachment accounting, omitted-check detection, sampling shortfalls, the XY/XYZ cutoff, instrumentation and existing lattice/PRM behavior. [Test log](artifacts/mission_3a_ground_pilot/pytest.txt)

## Replay readiness and campaign proposal

The existing development generator supplies replay IDs and ordered snapshots for progressive discovery, expanding known area, moving obstacles and blocked/reopened routes. These fixtures change occupancy or elevation evidence within a fixed frame. The graph snapshot module provides versioned full exports with map and graph revision metadata. The current benchmark rebuilds from complete observations, and heading roadmaps have no incremental delta contract.

A fair incremental comparison needs an ordered occupancy/elevation delta and map revision contract, stable physical and heading identities, a footprint-to-state/edge dependency index, invalidation and restoration of arcs and attachments, and a deterministic sample reservoir policy for observed-area expansion. For KNN and backfill, a changed candidate can alter neighbors outside the changed cell. Require an atomic graph revision, explicit calibration cache invalidation and full-rebuild equivalence or a documented invariant for any permitted divergence. Compare identical frame and query streams, update latency including dependency work, stale-edge safety, route quality and retained/peak memory. Grid resizing, map uncertainty and actual robot rotation assumptions remain outside this checkpoint.

For review, a two-stage non-Cartesian campaign could use eight joint configurations per PRM, six development maps and three seeds, plus four lattice settings on the same maps, for **912 builds**. A second paired round with three settings per method, ten authorized non-held-out maps and five PRM seeds would add **960 builds**, including 60 deterministic lattice builds. Use a stratified subset for instrumented memory rebuilds. At roughly 0.4–3 s per timed build with audits and queries, all 1,872 builds project to **about 15–100 minutes serial** before slow-terrain overruns. Pilot audit time reached 8.45 s, so measure a capped first batch and refine the estimate. Agree on the run and wall-time budget before Mission 3B. Preserve seed-paired comparisons, record feasible misses separately from audit failures, and retain the distance/rotation trade-off for later Cost Function work.

## Changed files

- [benchmark_mission1.py](scripts/benchmark_mission1.py) adds the common comparison path and phase measurements. [benchmark_mission3a.py](scripts/benchmark_mission3a.py) runs the bounded pilot with fixed and adaptive settings.
- [heading_reference.py](m4_planning_core/heading_reference.py) independently checks candidate policies. [heading_lattice.py](m4_planning_core/heading_lattice.py) counts forward candidate checks. [prm_calibration.py](m4_planning_core/prm_calibration.py) compares XY and XYZ neighborhoods.
- [test_mission3a.py](test/test_mission3a.py) covers route objectives, candidate audit completeness, calibration budgets and instrumentation.
