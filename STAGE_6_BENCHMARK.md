# Stage 6 multimodal graph benchmark

The comparison uses the verified Stage 6.1 implementation at `8f7b9476cb57a78898a8178d8c27c973890a6dbd`. The original Stage 6 safety-gate report and the Stage 6.1 correction report remain historical records. All dimensions, clearances, terrain limits and transition envelopes in this benchmark are synthetic test assumptions.

## Experiment design

The runner calls the existing deterministic lattice, Uniform Random MM-PRM, and scrambled Halton MM-PRM entry points. All build the production four-dictionary graph and use the same WALK, FLY, TAKEOFF and LAND validation rules. The experiment uses the existing snapshot format and checks a save/load round trip for each structural build.

The 11 environments are empty, solid wall, doorway, narrow corridor, disconnected ground, raised platform, ramp, overhead obstacle, unknown airspace, asymmetric pad with fine voxels and the same pad with coarse voxels. The doorway appears as `ground_only` in the results. Like the existing raised platform and ramp, it has no verified air layer, so these three scenarios intentionally have no FLY or transition candidates. The other eight scenarios include volumetric airspace. The settings file records each room's analytic geometry, surface, resolutions, and synthetic limits.

The three paired PRM attempt budgets are **40 WALK / 56 FLY**, **80 / 96**, and **128 / 152**. Physical limits, a 0.80 m PRM WALK radius, a 1.10 m FLY radius, and a 0.90 m vertical staging offset stay fixed within each room. The lattice uses its original adjacent-offset WALK policy, including its diagonal corner precheck. Its stride is chosen by the closest actual lattice candidate count among strides with diagonal horizontal reach at most 0.80 m. Native lattice offsets do not fill the entire PRM radius. Its FLY spacing is selected to approximate the requested FLY attempts, exploring spacings from 0.50 to 1.70 m in 0.01 m increments. The actual attempts, stride and spacing are recorded. Ground-only FLY attempts are zero.

The accepted-node comparison matches each PRM to the regular accepted WALK and FLY candidate counts of the room's medium lattice. It tries a deterministic prefix of each original sample stream up to four times the larger of the target count and the medium attempt budget, then builds the full graph once. The measurements charge this calibration and the subsequent revalidation. The lattice's medium graph is reused as the structural observation in both comparisons. Additional staging and transition work is part of graph-generation time for all methods. The raw rows distinguish accepted regular candidates, usable staging positions, the net additional FLY nodes after any staging coincidence, and final nodes.

The main rooms are solid wall, doorway and narrow corridor. Their medium attempt and accepted-node comparisons use seeds 0–29 for both stochastic methods. Other room/budget combinations use seeds 0–2. The lattice has one structural trial per room and budget, with three separate uninstrumented timing observations per medium configuration. The benchmark saves each completed trial to a JSONL checkpoint and can resume it with the same settings. The pilot used three rooms, the low budget, and seed 0. Its nine uninstrumented builds took 0.021–0.559 seconds, used 138–143 MiB of whole-process RSS, and had 0.095–1.28 MiB of traced Python allocations. The fine-voxel high-budget runs in the main matrix were more expensive. The main run used a 1,200-second internal checkpoint deadline, a 1,500-second process timeout, a 3 GiB virtual-memory limit, and single-threaded BLAS settings.

## Measurements and analysis

- WALK coverage uses independent 0.15 m XY probes within valid support and a 0.40 m nearest-node threshold. FLY coverage uses independent 0.25 m XYZ probes and a 0.55 m threshold. Coverage counts final nodes, including staging positions. It measures spatial representation.
- The common exact endpoint coordinates come from the fixture geometry and are saved with each query. Each temporary endpoint connects to its own mode within 0.80 m for WALK or 1.10 m for FLY, with directional production validation. Both endpoints and their attachment counts are kept outside the generated graph. There is no direct virtual start-to-goal edge. The raised platform's impossible crossing and the pad's directional diagnostics are reported separately from the positive success rate.
- SciPy sparse graph routines measure directed shortest geometric length and weak and strong components. Average neighbor degree is the number of directed edges divided by nodes, including isolated nodes. Route lengths include endpoint attachments and all vertical transition edges. The independent approximate reference uses a denser 0.20 m WALK and 0.35 m FLY lattice with analytic edge and transition checks.
- Uninstrumented generation timing excludes world rasterization, independent audit, snapshots, connectivity analysis and plotting. A repeat build measures coordinate sampling, separable candidate validation, spatial hash neighbor discovery, edge validation and staging/transition validation. Parent scopes retain their nested work. Lattice WALK offset lookup and any inseparable assembly remain in the residual. Peak process RSS and its increase over the pre-build baseline are recorded per build. Allocator reuse limits the latter's resolution. Separate traced allocations for seed 0 and each medium lattice compare Python heap peaks on representative builds. Snapshot size is separate.
- Statistics are by room, budget, regime and method. The summary records mean, median and sample standard deviation, 95% Wilson intervals for individual stochastic queries, and 2,000-resample percentile intervals for per-seed means and paired Halton-minus-Uniform differences. Fixed lattice geometry has no stochastic quality interval. Timing repeatability is reported separately. Route quality conditions on reachability, and paired route deltas compare only queries reached by both methods.

## Recorded results

**GO for Stage 7 under the tested synthetic assumptions.** Use the deterministic lattice when its stride has been checked against the map's narrow passages. Prefer Halton when using a stochastic roadmap. Uniform remains a useful baseline and was faster in some rooms. The results support a conditional choice.

The main matrix completed **621 structural trials** across 11 rooms. It contains 33 lattice configurations and 294 trials for each PRM. A separate stride-1 corridor sensitivity run added **61 trials** and the pilot added **9**, for **691 structural trials**. Timing, allocation and reproducibility repeats are tracked separately from those trials. Every matched PRM build reached both regular candidate counts within its cap, including all 228 main matches and all 60 stride-1 sensitivity matches. The number of added staging nodes still differs with the positions sampled.

### Main rooms at the medium attempt budget

The table uses medians across seeds for PRM counts, coverage and time, and the repeated timing median for lattice. Half nodes or edges are medians of integer counts. Query totals are two fixed positive queries per build. FLY coverage is inapplicable in the doorway.

| Room | Method | Actual WALK / FLY attempts | Final nodes / directed edges | WALK / FLY coverage | Queries reached | Generation |
|---|---|---:|---:|---:|---:|---:|
| Solid wall | Lattice | 64 / 100 | 194 / 1,718 | 100% / 95.1% | 2/2 | 164 ms |
| Solid wall | Uniform | 80 / 96 | 188 / 2,429 | 89.2% / 81.5% | 60/60 | 244 ms |
| Solid wall | Halton | 80 / 96 | 188 / 2,354 | 97.6% / 87.8% | 60/60 | 259 ms |
| Doorway | Lattice | 100 / 0 | 73 / 432 | 97.6% / — | 2/2 | 570 ms |
| Doorway | Uniform | 80 / 0 | 67.5 / 321 | 76.5% / — | 28/60 | 416 ms |
| Doorway | Halton | 80 / 0 | 67 / 275 | 88.6% / — | 46/60 | 378 ms |
| Narrow corridor | Lattice | 64 / 100 | 80 / 358 | 0% / 94.5% | 0/2 | 44 ms |
| Narrow corridor | Uniform | 80 / 96 | 73 / 552 | 81.3% / 73.1% | 55/60 | 94 ms |
| Narrow corridor | Halton | 80 / 96 | 75 / 509 | 86.0% / 81.8% | 58/60 | 127 ms |

The solid wall blocks WALK-only reachability in both fixed queries. In the medium attempt and matched comparisons, all methods route over it using the complete directed graph. At matched regular counts of **64 WALK / 95 FLY**, WALK coverage was **100%, 89.5%, and 97.6%** for lattice, Uniform, and Halton, respectively. Median total generation plus calibration was **281 ms for Uniform** and **281 ms for Halton**. The median final graph grew to 211.5 nodes for Uniform and 211 for Halton, compared with 194 for lattice, because staging positions differ. In the matched doorway comparison, **73 WALK nodes** yielded **2/2**, **31/60**, and **48/60** successful queries, respectively. Uniform and Halton needed median **86 and 87 WALK attempts**, respectively, compared with 100 lattice candidates. Median calibrated times were **493 and 469 ms**.

The closest-count lattice used stride 2 throughout the corridor matrix. Its WALK sample columns miss the valid strip, so even the larger FLY budget leaves both ground queries unattached. Matching the zero-WALK medium graph reproduces that failure by construction. The supplemental stride-1 lattice used **256 WALK / 100 FLY attempts** and accepted **14 regular WALK / 80 regular FLY nodes**. With those same accepted targets, lattice, Uniform and Halton all reached every query. Their WALK coverage was **100%, 94.7%, and 100%**, with **66.7, 213, and 261 ms** median generation or calibrated time, respectively. This is evidence that suitable lattice spacing matters more here than the choice of stochastic sequence.

The medium doorway had one strong component for lattice and a median of one for Halton and four for Uniform. Uniform had a median of one isolated node, while the other two had zero. The medium solid-wall graphs all had one strong component and zero isolated nodes at the median. The stride-2 corridor lattice also had one strong component even though it contained only FLY nodes. Component counts and spatial coverage therefore need the directed query results to establish usefulness.

### Variability, memory and route length

At equal medium attempts in the doorway, the paired Halton advantage over Uniform was **30 percentage points** in success, with a **95% bootstrap interval of 8.3–51.7 points**. At matched accepted counts, it was **28.3 points** with an interval of **6.7–50.0 points**. In the solid wall, Halton improved mean WALK coverage by **8.8 points** and FLY coverage by **6.3 points** at equal attempts, with paired 95% intervals of **7.7–9.9** and **5.3–7.4** points. The corridor's medium success difference was **5 points**, with an interval of **−6.7 to 15.0 points**. The 30/30 outcomes on individual solid-wall queries have an approximately **88.6%–100%** Wilson interval. The other budget and room groups with three seeds are exploratory.

The largest whole-process RSS among main builds was **154.6 MiB**, and the slowest single build took **8.05 s**, in the high-budget overhead case. On the medium solid wall, traced Python peaks were **1.67 MiB lattice, 2.29 MiB Uniform, and 2.16 MiB Halton**. In the doorway they were **0.53, 0.30, and 0.27 MiB**. On the stride-1 corridor matched comparison they were **0.83, 1.31, and 1.03 MiB**, respectively. Edge validation takes the largest measured phase on the medium solid-wall lattice. Python heap measurements cover the representative repeat builds, and phase timings are separate from the uninstrumented generation totals.

The independent approximate reference lengths on the wall were **3.829 and 3.813 m**. Median mean-of-query lengths at medium attempts were **4.095 m lattice, 4.139 m Uniform, and 3.959 m Halton**. At matched regular counts the PRM values were **4.109 m and 3.932 m**. The reference also covers empty and doorway graphs. These lengths include the evaluation attachments, and the aggregate lengths for a method cover only its reachable queries. The measured route lengths describe geometric distance.

### Correctness and preservation

The independent representative audit covered **133 builds**, including 121 main, three sensitivity and nine pilot graphs. It checked **18,725 emitted nodes and 238,131 directed edges**, with **zero false accepts or consistency failures**. The original analytic shapes check stationary and swept WALK/FLY clearance, unknown space and boundaries. The terrain oracle separately checks the full-width raster support bands in the ramp and raised platform. Directed transition checks use the independent transition cases. Edge metrics, modes and adjacency are checked in each audit. Main-audit conservative false rejects numbered **263 lattice, 444 Uniform, and 397 Halton** where measured. These counts use different candidate sets, and lattice terrain false rejects are unscored. The corridor sensitivity audits had zero false rejects. The pilot had two Uniform false rejects.

The raised platform crossing is tracked separately as an impossible query in the ground-only model. The asymmetric pad's nominal takeoff passes the independent transition oracle, while the nominal landing violates ground support. Pad-direction queries are reported separately from positive ground-to-ground queries, and routes can use other staging sites when connected. The coarse voxels are more restrictive than their underlying analytic geometry. These safety results apply to the represented map and synthetic envelopes.

The full standalone suite passed **506 tests**, including **seven new benchmark tests**, with zero failures, skips or expected failures. It reported three existing Matplotlib warnings in **39.56 seconds**. The 64-case Stage 6.1 safety gate reproduced byte for byte. Pilot structural results, including graph hashes, queries and audits, matched across all nine reruns. The three representative snapshots, seven plots, CSV, and JSON summaries also reproduced byte for byte from the saved data. Timing and allocator measurements vary from run to run. All six golden checksums passed. Production code, earlier stage artifacts and unrelated editor changes were preserved.

The WSL2 host reported an Intel Core i7-12650H, 16 visible logical CPUs and 7,993,212 KiB of memory. The environment used Python 3.12.16, NumPy 2.5.5 and SciPy 1.18.0. **The next stage can use the conditional choice above.** The smaller exploratory cohorts and the fixed query set warrant caution when extending conclusions to new environments.

## Reproduction

From `/home/amr/projects/m4_graph_generation` in the existing standalone Python environment:

```bash
export MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export MPLCONFIGDIR=.pytest_cache/stage6-benchmark-plot
out=.pytest_cache/stage6-benchmark-reproduction
mkdir -p "$out"
(
  ulimit -v 3145728
  timeout 180 .venv/bin/python -m scripts.benchmark_stage6 --pilot --output-dir "$out"
  timeout 1500 .venv/bin/python -m scripts.benchmark_stage6 --main-seeds 30 --other-seeds 3 \
    --wall-seconds 1200 --output-dir "$out"
  timeout 300 .venv/bin/python -m scripts.benchmark_stage6 --corridor-sensitivity \
    --wall-seconds 240 --output-dir "$out/corridor_sensitivity"
)
.venv/bin/python -m scripts.benchmark_stage6_report --output-dir "$out"
.venv/bin/python -m scripts.audit_stage6_support --output "$out/walk_support_gate.json"
cmp artifacts/stage_6_1/walk_support_gate.json "$out/walk_support_gate.json"
.venv/bin/python -m pytest -ra test/ --basetemp=.pytest_cache/stage6-benchmark-final
git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
git log -1 --format=%H -- STAGE_6_BENCHMARK.md
```

[Benchmark settings](artifacts/stage_6_benchmark/settings.json) · [Pilot results](artifacts/stage_6_benchmark/pilot_runs.jsonl) · [Raw checkpoint](artifacts/stage_6_benchmark/runs.jsonl) · [Per-room and per-budget CSV](artifacts/stage_6_benchmark/summary.csv) · [Statistics and paired contrasts](artifacts/stage_6_benchmark/summary.json) · [Independent audit summary](artifacts/stage_6_benchmark/audit_summary.json) · [Approximate route references](artifacts/stage_6_benchmark/route_references.json) · [Reproducibility checks](artifacts/stage_6_benchmark/reproducibility.json)

[Graph size](artifacts/stage_6_benchmark/graph_size.png) · [Runtime](artifacts/stage_6_benchmark/runtime.png) · [Memory](artifacts/stage_6_benchmark/memory.png) · [Coverage](artifacts/stage_6_benchmark/coverage.png) · [Reachability](artifacts/stage_6_benchmark/reachability.png) · [Solid-wall plan](artifacts/stage_6_benchmark/solid_wall_plan.png) · [Solid-wall 3D](artifacts/stage_6_benchmark/solid_wall_3d.png)
