# Mission 7 held-out algorithm comparison

## Design and evidence

Part A crosses three frozen ground algorithms with three frozen flight algorithms. Part B adds one adaptive MM-PRM candidate, J, combining the approved adaptive Uniform Radius profiles with the same validated transition and attachment policy. The graph uses full poses with directed segments. Neither phase tunes parameters or selects the default. The paper equations and both Uniform Radius profiles were frozen before opening held-out outcomes. [Frozen plan](artifacts/mission_7/frozen_plan.json) · [Mathematical specification](artifacts/mission_7/ALGORITHMS.md) · [Original M4 paper](https://www.nature.com/articles/s41467-023-39018-y)

The held-out inventory comprises 30 ground-only, six flight-only and three cross-mode fixtures. Two paired seed slots are used for static comparisons. A deterministic component is built once and its other seed slot is an explicit alias. Single-mode fixtures reuse the applicable native graph across the other mode's labels. On the three cross-mode fixtures the evaluator independently audits each native component and each unique composition. The right metric for a mode-specific query is its matching mode. A safe flight-assisted route does not count as success for a ground-only infeasibility control.

Shared-build timing retains separately measured calibration, native build and assembly/publication times. Cold probes measure a fresh end-to-end build on the same revealed bridge at the same seed for A, E, I and J. Those four cold probes each have a separate Python peak trace. Query-only search omits endpoint checking and audit, which have their own recorded fields. The six-frame replay tests every combination at the same seed. Fresh graph references share equivalent layers and reuse prior complete references where the map is identical. Replay route equivalence follows from exact graph, settings, snapshot and endpoint inputs verified against the audited fresh results. Replay timing measures each incremental update independently. The parts reuse graph and calibration evidence inside each snapshot campaign. J resolves its cold calibration in a separate process because its targets and radii need the full shape context. No sum of cached timings is presented as a cold measurement.

Separate route objectives expose distance-first, rotation-first and ground-first diagnostics. Held-out misses, impossible or censored controls and blocked direct motions are retained in separate raw rows. In the matched tables, the median of individual B-minus-A differences is separate from the difference of medians on the matching set. Paired relative percentages exclude zero denominators. Reported p95 is linearly interpolated on a sorted sample. The sample count and worst value accompany each distribution.


## Numerical results

Part A used **360 new timed operations**. Including all 26 accepted preflight attempts, its total was **386**. Part B used **105**. The ledger contains **491** attempted operations in total. The two parts record 702 and 78 fixture/candidate/seed pairing rows, with 471 and 0 explicit equivalents. Independent audits recorded **zero safety findings and zero fixture-witness discrepancies**. All **60** incremental pairs equalled fresh regeneration. [Part A verification](artifacts/mission_7/verification_A.json) · [Part B verification](artifacts/mission_7/verification_B.json)

### Reachability and changed-frame overhead

Counts use paired seed slots. Deterministic aliases provide common anchors and are not additional independent builds. Each combined feasible query requires at least one mode transition. The changed-frame update column shows wall median / p95 / worst in ms over four frames. Retained estimates include the live graph and caches for the updated path.

| ID | Ground-only | Flight-only | Required transition | Update wall median / p95 / worst (ms) | Update CPU median (ms) | Update retained (MiB) |
|---|---:|---:|---:|---:|---:|---:|
| A | 28/28 | 8/8 | 6/6 | 564 / 727 / 727 | 539 | 27.75 |
| B | 28/28 | 8/8 | 6/6 | 257 / 864 / 962 | 245 | 22.77 |
| C | 28/28 | 8/8 | 6/6 | 452 / 687 / 701 | 423 | 22.58 |
| D | 28/28 | 8/8 | 6/6 | 539 / 816 / 829 | 511 | 21.65 |
| E | 28/28 | 8/8 | 6/6 | 211 / 940 / 1061 | 204 | 16.68 |
| F | 28/28 | 8/8 | 6/6 | 202 / 717 / 801 | 196 | 16.49 |
| G | 28/28 | 8/8 | 6/6 | 236 / 641 / 699 | 236 | 19.20 |
| H | 28/28 | 8/8 | 6/6 | 596 / 736 / 750 | 549 | 13.53 |
| I | 28/28 | 8/8 | 6/6 | 191 / 796 / 893 | 176 | 13.34 |
| J | 28/28 | 7/8 | 6/6 | 345 / 933 / 1024 | 327 | 24.58 |

All unobserved crossing controls are retained in the results alongside feasible misses, physically infeasible controls and blocked witness motions. The initially censored replay remained closed for each candidate. Reuse did not suppress safety audits on distinct graph material. [Mode metrics](artifacts/mission_7/summary_AB/mode_comparison.csv) · [Per-query outcomes](artifacts/mission_7/summary_AB/per_fixture.csv) · [Failures and controls](artifacts/mission_7/summary_AB/failures_and_controls.csv)

J's only feasible miss was the seed-73 restricted-air corridor below and beside the shelves. Its roadmap accepted all 156 targeted centers in 300 attempts and had 1,544 directed edges. Both endpoint attachments existed, and no roadmap path joined them. The independent direct-flight check was clear. The conditional direct path is therefore available for this fixture while the **7/8 flight-roadmap result** remains a miss. No native PRM trial showed an accepted-position shortfall.

### Cold construction and memory

| ID | Fresh CPU (ms) | Fresh wall (ms) | Reveal update wall (ms) | Cold peak traced (MiB) |
|---|---:|---:|---:|---:|
| A | 2249 | 2318 | 727 | 15.33 |
| E | 2129 | 2186 | 1061 | 9.83 |
| I | 1627 | 1721 | 893 | 9.32 |
| J | 2845 | 3018 | 1024 | 12.94 |

Each cold or peak value is one independent observation at the predeclared revealed snapshot. Peak covers Python-traced cold allocations, and the replay comparison covers retained memory with and without maintenance caches. The probe scope omits operating-system resident memory and runtime interference from a deployed robot. Native construction and calibration timings, paired query overhead, graph density and sampling/check workloads are in the tables. [Replay statistics](artifacts/mission_7/summary_AB/replay_comparison.csv) · [Native measurements and workload](artifacts/mission_7/summary_AB/native_comparison.csv) · [Matched resources](artifacts/mission_7/summary_AB/matched_resources.csv)

### Matched quality and engineering trade-offs

| Pair, B minus A | Mode | Matches | Median paired distance change (m) | Median paired distance change (%) | Separate median difference (m) |
|---|---|---:|---:|---:|---:|
| E − A | ground | 28 | 0.038 | 1.2 | 0.080 |
| E − A | flight | 8 | 0.482 | 14.2 | 0.504 |
| E − A | combined | 6 | 0.134 | 11.1 | 0.163 |
| I − E | ground | 28 | 0.036 | 1.1 | 0.089 |
| I − E | flight | 8 | 0.019 | 0.5 | 0.164 |
| I − E | combined | 6 | 0.000 | 0.0 | 0.000 |
| J − E | ground | 28 | 0.087 | 2.7 | 0.042 |
| J − E | flight | 7 | 0.041 | 1.0 | 0.667 |
| J − E | combined | 6 | -0.211 | -10.6 | -0.170 |
| J − I | ground | 28 | -0.018 | -0.5 | -0.047 |
| J − I | flight | 7 | 0.041 | 1.0 | 0.378 |
| J − I | combined | 6 | -0.223 | -10.6 | -0.170 |
| H − B | ground | 28 | 0.095 | 2.9 | 0.169 |
| H − B | flight | 8 | 0.000 | 0.0 | 0.000 |
| H − B | combined | 6 | 0.127 | 11.1 | 0.163 |
| G − D | ground | 28 | 0.036 | 1.1 | 0.089 |
| G − D | flight | 4 | 0.000 | 0.0 | 0.000 |
| G − D | combined | 6 | 0.000 | 0.0 | 0.000 |

- **Halton Radius and Backfill.** From E to I, median paired shortest routes grew by 0.036 m on 28 ground matches and 0.019 m on eight flight matches. On the ground, the median paired shortest-route rotation increased by 0.738 rad and the action count by four. The native Backfill recipes reduced median directed checks from 1,652 to 1,251 on ground and from 570 to 436 in air. Both retained full feasible coverage here.
- **Lattice and mixed combinations.** The flight lattice saved 0.482 m on the median matched flight-only route compared with Halton Radius. Its native retained memory median was 2.85 MiB versus 0.54 MiB. Both reached all eight paired flight slots, so the constraint evidence here is about route quality and resources. C kept the H4 ground layer and used Halton Backfill in air. Its median paired combined distance change relative to A was zero, and its changed-frame retained memory was 22.58 versus 27.75 MiB.
- **MM-PRM.** J shortened the median paired combined route by 0.223 m (10.6%) versus I on six matches. J's changed-frame update median was 345 ms and its retained median 24.58 MiB, versus 191 ms and 13.34 MiB for I. The stronger combined route result coexists with the restricted-air roadmap miss and higher maintenance footprint.

The system Pareto set on the tested axes is **B, C, F, G, H, I, J**. Dominance requires coverage inclusion plus no increase in the common-success distance, rotation or action medians, retained memory or measured update costs, with at least one strict improvement. The scope is this fixture panel and replay. Reported labels are evidence for review, not an algorithm decision. [System Pareto table](artifacts/mission_7/summary_AB/systems_pareto.csv) · [Mode Pareto table](artifacts/mission_7/summary_AB/pareto.csv) · [All paired routes, including rotation, ascent, descent and actions](artifacts/mission_7/summary_AB/matched_routes.csv)

The project shares the sampler/neighbor implementation, independently verified transitions and incremental infrastructure across the mixed and same-family options. Ground support and yaw handling and flight clearance and connectivity remain separate. J therefore measures different sample distributions and frozen density/degree policies within the existing architecture. It does not measure an advantage from merging unrelated physical validators. The original M4 physical demonstration and documented OMPL/Nav2 use establish the research context. These results establish only the project-specific synthetic comparisons. [Research and practical use](artifacts/mission_7/ALGORITHMS.md)


### Progressive observed-space example

| Variant and replay stage | Valid ground (m²) | Ground target / radius (m) | Valid air (m³) | Air target / radius (m) | Poses / directed edges |
|---|---:|---:|---:|---:|---:|
| E, censored | 13.656 | 112 / 0.8124 | 20.781 | 76 / 1.0179 | 2623 / 8902 |
| E, revealed | 17.812 | 146 / 0.7724 | 24.344 | 89 / 0.9667 | 3324 / 11534 |
| E, shelf and elevation | 17.812 | 146 / 0.7724 | 23.578 | 86 / 0.9781 | 3317 / 11346 |
| E, restored | 17.812 | 146 / 0.7724 | 24.344 | 89 / 0.9667 | 3324 / 11534 |
| I, censored | 13.656 | 112 / 0.8124 | 20.781 | 76 / 1.0179 | 2019 / 6823 |
| I, revealed | 17.812 | 146 / 0.7724 | 24.344 | 89 / 0.9667 | 2594 / 9013 |
| I, shelf and elevation | 17.812 | 146 / 0.7724 | 23.578 | 86 / 0.9781 | 2587 / 8832 |
| I, restored | 17.812 | 146 / 0.7724 | 24.344 | 89 / 0.9667 | 2594 / 9013 |
| J, censored | 13.656 | 112 / 0.9556 | 20.781 | 167 / 0.7246 | 3684 / 12794 |
| J, revealed | 17.812 | 146 / 0.9217 | 24.344 | 195 / 0.7075 | 4979 / 17484 |
| J, shelf and elevation | 17.812 | 146 / 0.9217 | 23.578 | 189 / 0.7118 | 4969 / 17134 |
| J, restored | 17.812 | 146 / 0.9217 | 24.344 | 195 / 0.7075 | 4979 / 17484 |

New observations can raise N while reducing the radius needed for the requested degree. The shelf removes valid air and revalidates intersecting motion dependencies. Restoring the surface without changing the air reuses flight calibration and the native flight graph. No-op frames preserved their graph revision. Full-pose and incident edge identities were compared at every stage. This replay expands observation within fixed bounds. [All six replay stages](artifacts/mission_7/summary_AB/progressive_expansion.csv) · [Raw replay, work and references](artifacts/mission_7/replay.jsonl)

## Verification and reproduction

The consolidated relevant regression reported **270 passed in 42.05s**. Both saved-result verifiers checked fixture coverage, effective seeds and native bindings, equivalence aliases, timing-ledger membership, coverage of the peak subset, independent safety and replay equivalence. User-requested frozen inputs and the accepted preflight journal are preserved. No production algorithm source or physics recipe was changed. [Regression transcript](artifacts/mission_7/pytest.txt)

From the original WSL repository root, using the existing virtual environment and the saved frozen plan:

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python -m scripts.benchmark_mission7 --part A
.venv/bin/python -m scripts.summarize_mission7 --part A
.venv/bin/python -m scripts.benchmark_mission7 --part B
.venv/bin/python -m scripts.summarize_mission7 --part B
.venv/bin/python -m scripts.summarize_mission7 --part both
.venv/bin/python -m scripts.package_mission7
~~~

For a fresh campaign use one new --output path for the benchmark and summary commands and seed its operations.jsonl with the 26 accepted development preflight entries. Keep the previously frozen plan at artifacts/mission_7/frozen_plan.json. The original results directory resumes at a completed fixture checkpoint. Use the command in pytest.txt for the relevant regression.

The comparison uses synthetic observation and physical envelopes, one combined six-frame incremental sequence, two static stochastic seed slots, and selected cold/peak probes. Synthetic WSL data cannot establish Jetson performance or hardware safety margins. A verified ground-only or flight-only connection does not endorse that movement in deployment. Held-out failures remain evidence and were kept outside tuning. The owner and external reviewer retain the final algorithm decision. Mission 8 has not begun.
