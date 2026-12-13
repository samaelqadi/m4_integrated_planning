# Stage 7 — Ground PRM radius sensitivity

## Verified starting point

The active repository was `/home/amr/projects/m4_graph_generation` in WSL Ubuntu 22.04, on `main` at `ac3db08` with Python 3.12.16. The working tree already contained a modified `.vscode/settings.json`, three untracked `.vscode` files and `PRE_STAGE4_VERIFICATION.md`. The baseline suite ran before any Stage 7 additions and reported **506 passed in 37.17 s**, with three existing Matplotlib pending-deprecation warnings. All six Stage 0 golden checksums passed.

| Entry point | Actual representation and connections |
| --- | --- |
| `DeterministicWalkBuilder.build` | Position grid on the raster surface with configurable cell stride, adjacent cardinal/diagonal offsets and a diagonal corner check. The legacy result stores undirected connections. |
| `build_multimodal_graph` | Directed XYZ+mode graph. Uses the deterministic WALK grid and checks the reverse WALK direction. Adds an XYZ FLY lattice, radius-based FLY links and separately validated vertical TAKEOFF/LAND links if the map supports flight. |
| `build_prm_graph` with Uniform Random or scrambled Halton | Directed XYZ+mode graph. Samples XY for WALK and XYZ for FLY, deduplicates valid samples and checks each direction inside its per-mode Euclidean radius. Shares FLY assembly and staging with the deterministic multimodal builder. |
| `demo_graph_sampling.py` | Legacy position-grid and seeded Random PRM demonstration with simplified occupancy checks. It is outside the Stage 6 and Stage 7 comparison. |

The shared directed graph indexes nodes and edges by ID and maintains incoming and outgoing edge sets. Builders assign repeatable IDs for identical inputs. Persistent identity across map updates and incremental maintenance remain roadmap work. Published movements are WALK, FLY, TAKEOFF and LAND. Every production state in the comparison is position-only within its mode. The WALK lattice has no yaw, rotation or forward/backward primitives, and the PRMs use radius connections. K-nearest and heading-aware candidates remain unimplemented.

WALK checks the circular footprint against map bounds, free occupancy, finite elevation and local support variation. Motion checks include continuous swept support and centreline step limits. The FLY model checks a swept sphere in a known-free synthetic voxel layer. TAKEOFF and LAND use distinct ground-contact and vertical flight constraints. The graph exposes geometric edge features for downstream use. All fixture dimensions, clearances and limits are provisional simulation parameters.

## Stage 6 benchmark review

The saved CSV contains **135 grouped summaries**. The main checkpoint has **621 structural builds** across 11 maps, with 33 deterministic configurations and 294 builds per PRM. The stride-1 corridor sensitivity checkpoint has 61 builds and the pilot has nine. The main and sensitivity comparisons have 228 and 60 accepted-count PRM matches, respectively. Reading the saved audits yielded **133 passing representative graph checks**, covering **18,725 emitted nodes and 238,131 directed edges** with zero recorded false accepts. These are historical observations verified against the saved records. The full historical matrix was not regenerated. [Stage 6 benchmark](STAGE_6_BENCHMARK.md) · [Summary CSV](artifacts/stage_6_benchmark/summary.csv) · [Main raw records](artifacts/stage_6_benchmark/runs.jsonl) · [Audit summary](artifacts/stage_6_benchmark/audit_summary.json)

| Fairness check | Finding |
| --- | --- |
| Validation and physical parameters | The two PRMs share map, footprint, support, transition and flight settings with each other. The lattice also uses the shared motion validators within a room, with a diagonal precheck and native offsets for WALK candidate edges. Its edge proposals differ from the PRM radius proposals. |
| Heading representation | All three compared methods omit heading; the results apply to geometric position roadmaps. Turning and heading-constrained reachability are open. |
| Attempts versus accepted nodes | The raw records distinguish attempts, valid attempts, unique regular samples, staging additions and final graph size. Attempt counts are equal for the two PRMs, while lattice counts approximate those budgets. The accepted regime matches regular WALK and FLY counts to the lattice and still allows staging and edge counts to differ. |
| Repeated seeds | Main medium-budget and accepted-node cohorts use 30 paired seeds in the solid wall, doorway and corridor. Other stochastic cohorts use three seeds. Fixed lattice geometry has one structural trial per room/budget and separate timing repeats. |
| Reachability and path quality | All methods use common fixture anchors, directional production-validated attachments and directed shortest geometric paths. Approximate independent reference lengths cover empty, solid wall and doorway. Reachable-only length aggregates depend on which queries each method solves, so paired comparisons use the common reachable queries. |
| Independent correctness | Analytic point and swept segment geometry checks accepted records. The ramp and raised-platform fixtures have an independent raster-band oracle, and the Stage 6.1 support gate exercises adversarial height and occupancy cases. Stage 6 checks representative builds. |
| Runtime and memory | Uninstrumented generation measurements exclude mapping, audit, queries, I/O and rendering. Accepted-count calibration is recorded separately and included in total time. Process RSS includes runtime overhead, and traced Python allocations are available for representative repeats. Generation times also reflect the number of nodes and candidate motions each policy produces. |

Stage 6 provides a meaningful positional comparison under its recorded configurations, especially between the two PRMs. A runtime ranking across lattice and PRM mixes sample placement and edge proposal policy. The corridor illustrates that sensitivity: at the medium attempt budget, stride 2 missed the valid ground strip and reached **0/2**, while Uniform reached **55/60** and Halton **58/60** in the multimodal evaluation. A separately tuned stride-1 lattice and both PRMs at its matched accepted counts reached every query in the sensitivity run. In the doorway at equal medium attempts, Uniform reached **28/60** and Halton **46/60**. The fixed PRM WALK radius of **0.80 m** across all recorded budgets and seeds left its effect on that comparison unmeasured.

## Selected implementation

Task C priority 3 was the first applicable item. The existing independent audits and shared route evaluator satisfy priorities 1 and 2 for the supported fixtures and motion models. Stage 7 adds one focused parameter study using the existing builders, audit and route evaluation. No production source or prior artifact was edited.

The study used the Stage 6 doorway and the same narrow-corridor ground geometry with its synthetic air layer removed. This makes every result WALK-only. The doorway's map resolution and footprint radius are **0.10 m** and **0.12 m**; the corridor uses **0.25 m** and **0.17 m**. Both use a **0.03 m** support-variation limit and a **0.08 m** step limit. Each method makes **80 WALK attempts** per seed. The runner varies only the WALK candidate-connection radius (**0.45, 0.80, 1.10 m**) within a room, seed and sampler. Each room uses its two Stage 6 ground queries and a fixed **0.80 m** attachment radius, with geometric path length including both attachments.

At each radius, the runner checks actual graph records with the existing independent analytic audit and compares radius candidates against brute-force distances. It also verifies that configurations with larger radii use identical sample traces and nodes, preserve previous directed arcs and attachment counts, and never lose or lengthen a previously reachable shortest route. Each completed build is flushed to CSV. A failed audit saves diagnostic details and stops the study.

## Measured Stage 7 results

The two-seed pilot completed **24** builds and the five-seed study completed **60**. The expanded study includes seeds 0–4, so the pilot's 24 rows repeat structurally. All 24 overlapping rows matched in every CSV field except generation time. In the expanded run, all **2,280 emitted node records** and **10,020 directed edge records** passed the independent checks with **zero false accepts, zero measured conservative false rejects and zero consistency failures**. The pilot checked 933 node records and 3,990 directed edge records with zero audit failures. Counts include records from repeated sample sets at different radii.

Each table cell shows **successful queries / 10 · median accepted directed edges · median generation time in ms** across five seeds. Generation time covers the builder call only.

| Room and sampler | 0.45 m | 0.80 m | 1.10 m |
| --- | ---: | ---: | ---: |
| Doorway, Uniform Random | 0/10 · 122 · 96 | 4/10 · 314 · 364 | 8/10 · 572 · 854 |
| Doorway, scrambled Halton | 0/10 · 74 · 68 | 8/10 · 276 · 337 | 10/10 · 528 · 847 |
| Narrow corridor, Uniform Random | 0/10 · 12 · 4 | 2/10 · 16 · 6 | 6/10 · 22 · 10 |
| Narrow corridor, scrambled Halton | 1/10 · 6 · 3 | 3/10 · 16 · 9 | 9/10 · 24 · 11 |

At 0.80 and 1.10 m, both radii reached four doorway queries for Uniform and eight for Halton. Increasing the radius shortened those matched routes by medians of **0.738 m** and **0.211 m**, respectively. In the corridor the corresponding medians were **0.001 m** for two Uniform queries and **0.000 m** for three Halton queries. The largest tested radius improved reachability in all four cohorts. The doorway paid the highest edge-count and build-time increase, while the corridor primarily gained newly reachable routes. The observed radii establish a local trade-off for the tested fixtures and seeds.

The expanded run recorded single-build times of approximately **2.4–989 ms**. These are descriptive WSL measurements with radius evaluated in ascending order and no instrumented memory profiling. Between samplers, valid sample counts can differ even though attempted counts match. The two flat rooms, fixed queries, five seeds and three radius values give a focused sensitivity result. Real ground dynamics, yaw, aerial feasibility, terrain variety and incremental updates are outside this experiment.

## Tests and files

The two new tests exercised the real runner, verified the paired CSV and plot outputs, and checked that it refuses to overwrite an existing output directory. Both initially failed because the runner was absent, then passed in **4.96 s**. The full suite after implementation reported **508 passed in 39.86 s**, with the same three Matplotlib warnings and no failures or skips reported. The six historical golden JSON checksums passed.

- [Study runner](scripts/benchmark_stage7_walk_radius.py)
- [Focused tests](test/test_stage7_walk_radius.py)
- [Pilot CSV](artifacts/stage_7_focused_validation/pilot/runs.csv) · [Pilot settings](artifacts/stage_7_focused_validation/pilot/settings.json) · [Pilot plot](artifacts/stage_7_focused_validation/pilot/connectivity.png)
- [Five-seed CSV](artifacts/stage_7_focused_validation/main/runs.csv) · [Five-seed settings](artifacts/stage_7_focused_validation/main/settings.json) · [Five-seed plot](artifacts/stage_7_focused_validation/main/connectivity.png)
- `STAGE_7_PROGRESS.md` records findings and reproduction steps.

## Reproduction

Run in WSL with the existing standalone environment. The runner requires a fresh output directory. The 70 s and 100 s timeouts bound the pilot and expanded processes, and completed CSV rows remain available on interruption.

```bash
cd /home/amr/projects/m4_graph_generation
export MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
timeout 45s .venv/bin/python -m pytest -q -p no:cacheprovider test/test_stage7_walk_radius.py
timeout 70s .venv/bin/python -m scripts.benchmark_stage7_walk_radius --seeds 2 --output-dir "$out/pilot"
timeout 100s .venv/bin/python -m scripts.benchmark_stage7_walk_radius --seeds 5 --output-dir "$out/main"
timeout 150s .venv/bin/python -m pytest -q -p no:cacheprovider
(cd golden && sha256sum -c SHA256SUMS)
```

## Remaining work in priority order

1. Implement an optional K-nearest WALK connection policy with a configurable distance cap for the two existing PRMs. Keep the production validator for each candidate direction and independently check neighbor selection. Compare against the radius policy using identical accepted samples, fixed attachments and comparable directed edge counts on the doorway and corridor. Include paired route lengths, unreachable queries and timed builds. This is the recommended next Codex task.
2. Specify and implement heading-aware ground states and forward, backward and rotation primitives. Establish comparable heading assumptions before testing a heading-aware lattice against sampled roadmaps.
3. Extend the validated comparisons to more terrain and query families. Evaluate stable identities, map dependencies and selective updates against full regeneration once the ground representation is settled.

Flight experiments remain synthetic TEST work pending confirmed volumetric map evidence. Final energy, time and risk weights belong to the Cost Function.
