# Mission 5 progress

Optimized all seven observed-space flight roadmaps with fixed and adaptive policies. The campaign recorded **661 new timed builds and 51 reused records**, under the 700-build limit. All 712 records passed independent audits. Focused and consolidated flight-related regression reported **182 passed, 2 deselected in 10.22s**. Confirmation used two new paired PRM seeds and kept held-out fixtures untouched.

The benchmark now times calibration context and policy resolution, build CPU and wall time, query evaluation, and independent auditing separately. Backfill requires a finite integer candidate budget. Exact-node aliases retain eligible nearby endpoint links, and the independent audit verifies the complete directed attachment set. Thin-volume quadrature uses finer probes, and adaptive lattice resolution checks whether the origin-anchored pitch has predicted support in the valid-center mask. Source and snapshot identities, unique planned jobs, complete records and reused metrics were verified. The Mission 4 records remain historical because their query and audit timings were combined and their exact-node attachment contract differed.

## Frozen flight policies

| Method | Fixed recipe | Adaptive recipe |
|---|---|---|
| local lattice | s=0.375, R/s=1.5 | max s=0.5, span factor=1.25, R/s=1.75 |
| uniform radius | N=96, R=1.15, attempt cap=384 | s=0.5, degree=8, R cap=1.35, attempt cap=640, shape |
| uniform knn | N=96, R=1.15, attempt cap=384, K=10 | s=0.65, degree=10, R cap=1.35, attempt cap=384, shape, K=8 |
| uniform backfill | N=96, R=1.15, attempt cap=384, K=8, B=24 | s=0.65, degree=8, R cap=1.35, attempt cap=384, shape, K=6, B=12 |
| halton radius | N=96, R=1.15, attempt cap=384 | s=0.65, degree=8, R cap=1.35, attempt cap=384, shape |
| halton knn | N=128, R=0.95, attempt cap=640, K=12 | s=0.65, degree=10, R cap=1.35, attempt cap=384, shape, K=8 |
| halton backfill | N=128, R=0.95, attempt cap=640, K=12, B=36 | s=0.65, degree=8, R cap=1.35, attempt cap=384, shape, K=6, B=12 |

N, R, K and B are accepted-position target, metres of radius, neighbor cap and candidate-check budget. Adaptive recipes apply to the currently observed volume and retain the Mission 4 sphere formula, FFT shape correction and bounded sampling plan. A shape target beyond the radius cap is recorded explicitly, with the capped radius tested. The radius neighborhood is pre-validation. Swept validation still decides each connection. The configured spacing and degree are frozen inputs. Calculated N and R change with the map. [Selected profiles and refinement alternatives](artifacts/mission_5_flight/selected.json) · [Coarse coverage](artifacts/mission_5_flight/coarse_coverage.json) · [Refinement coverage](artifacts/mission_5_flight/refinement_coverage.json) · [Finalist coverage](artifacts/mission_5_flight/final_coverage.json)

## Confirmation and shortlist

Each recommended profile reached all eight paired feasible cases across open, thin-ceiling, restricted/cluttered airspace and a vertical detour. Deterministic lattice results were expanded into seed slots for pairing only. Every finalist rejected the disconnected and unknown crossings and the infeasible low-ceiling queries. Direct flight reached **3/4** feasible fixtures and rejected the blocked straight segment on the vertical-detour fixture. Retain direct as a verified fast path when the exact straight sweep is clear.

| Adaptive candidate | Matched median distance | Ascent | Actions | Build CPU | Retained graph |
|---|---:|---:|---:|---:|---:|
| local lattice | 3.822 m | 0.188 m | 7 | 147.2 ms | 1371.8 kB |
| halton radius | 4.434 m | 0.628 m | 6 | 22.5 ms | 263.4 kB |
| uniform backfill | 4.839 m | 0.685 m | 6.5 | 15.6 ms | 208.3 kB |

The shortlist covers a route-quality lattice, a balanced Halton PRM and a low-resource uniform PRM. Fixed lattice remains a route-quality alternative and the other Pareto profiles remain available. The table uses eight common successes and reports metres of 3D travel, vertical ascent, and actions. Pareto axes use successful coverage, distance, CPU and retained graph memory without weighted scores. Per-route descent and per-build wall, query, calibration and audit timings are retained. Across finalist rows, build wall time was 0.1–361.6 ms, query time 0.0–103.4 ms and audit time 0.0–420.1 ms. Cold calibration context took 150.0–751.8 ms per snapshot, shared by its trials. Four selected untimed peak probes ranged from 0.361 to 2.119 MB of traced Python allocations. [Pareto comparison](artifacts/mission_5_flight/pareto.csv) · [Shortlist](artifacts/mission_5_flight/shortlist.json)

## Parameter interactions and progressive evidence

- With the same sample prefix, across 48 coarse pairs, the shape-aware model recovered 24 of the 27 sphere-model misses. None of the 21 sphere successes was lost. The median shape increase was 0.306 m in radius and 86 candidate checks. Thin-volume caps can still prevent the requested degree. [Radius controls](artifacts/mission_5_flight/radius_model_controls.csv)
- The adaptive Halton radius recipe responded to the three observation stages. Estimated valid volume was 10.31 → 11.60 → 12.89 m³, N was 38 → 43 → 47, and R was 1.090 → 1.034 → 1.001 m. Both revealed stages had a route for that recipe. The original unknown band did not. [Progressive records](artifacts/mission_5_flight/progressive.csv)
- At K=6, raising backfill B from 6 to 12 added up to ten candidate checks in the two obstacle controls, with no shortest-route or reachability change. This is a limited sensitivity check. It leaves the selected backfill caps in place. [Budget controls](artifacts/mission_5_flight/budget_controls.csv)
- Adaptive lattice saved a median 66 ms build CPU and 1.31 MB retained graph on matched successes, with 0.041 m more distance than fixed lattice. Adaptive Halton radius saved 46 ms and 0.44 MB with 0.215 m more distance than its fixed counterpart. The sampler table restricts direct Uniform/Halton resource comparisons to paired cases within 25% retained size (radius fixed 8/8, radius adaptive 0/8, knn fixed 0/8, knn adaptive 8/8, backfill fixed 0/8, backfill adaptive 8/8). [Paired resources](artifacts/mission_5_flight/paired_resources.csv) · [Matched sampler resources](artifacts/mission_5_flight/matched_sampler_resources.csv)
- No confirmed PRM shortfall occurred on feasible finalist queries. Fixed recipes recorded 12 shortfall records on negative controls. Coarse and refinement misses remain in the raw rows as missing endpoint links or disconnected roadmaps. A sampling failure on a feasible query is distinct from physical infeasibility.

## Reproduction and limits

Run `python -m scripts.optimize_flight_mission5`, then `python -m scripts.verify_flight_mission5` from the project root. The per-fixture journals persist each record and reuse compatible builds across phases. The manifest records source hashes, profiles, fixtures, seeds and the bounded design. The supplemental manifest covers the progressive trials, backfill control and peak probes. A peak-run reproducibility check compares graph and trace counts. Retained-byte estimates varied by up to 120 bytes across processes, so they are treated as measurements. [Run manifest](artifacts/mission_5_flight/manifest.json) · [Supplement](artifacts/mission_5_flight/supplementary_manifest.json) · [Journals and regression log](artifacts/mission_5_flight/)

The clearance sphere and straight segments remain provisional synthetic assumptions. Mask estimates depend on probe resolution. The lattice support check cannot promise coverage of every component, and tested recipes are not globally optimal. WSL timings and Python allocation estimates do not establish Jetson performance. Frozen ground code and the graph and Cost interfaces were preserved. Mission 6 integration, transitions and incremental maintenance remain pending.
