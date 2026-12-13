# Mission 6 progress

## Implementation and independent verification

The combined graph preserves the approved heading-aware ground builders and frozen flight recipes. WALK has directed forward and rotation arcs. The roadmap has directed FLY arcs, and ground and air connect through independently checked TAKEOFF and LAND arcs. A verified straight FLY sweep is available as a conditional query fast path. The roadmap remains available when the sweep is blocked. The diagnostics separately expose a ground-first route and a minimum 3D-distance route. Ground-first tries an entirely WALK route before considering multimodal paths. Neither diagnostic sets a Cost or Planner policy.

Internal published state identity is the exact (x, y, z, yaw, mode) tuple. The selected synthetic transition is vertical. The WALK z is the supported base elevation. Its staging FLY z is the supported base plus the staging height. WALK headings are exact native states, and all independently admissible headings at a selected support point have equivalent contact and flight clearance under the circular contact and spherical flight models. FLY uses canonical yaw zero for identity. The FLY yaw field imposes no physical yaw change or actuator requirement. The existing external graph schema and Cost interface were left intact.

Production checks reuse observed ground support and directional transition limits, observed headroom, contact-column clearance and airborne swept-sphere clearance. The independent reference checks fixture truth and actual observed arrays, re-enumerates pad selection and capped staging neighbors, verifies directed acceptance and edge features, and checks the constituent endpoint motions. The route search runs only over audited arcs and temporary attachments. Unknown air cannot be traversed by flight. Ground travel may legally bypass a disconnected or censored air region. The reports distinguish those multimodal alternatives from results constrained to the fixture's control mode.

## Frozen input recipes

| Domain | Candidate | Frozen policy |
|---|---|---|
| Ground | Fixed H4 | Stride 1 raster cell |
| Ground | Adaptive Halton Radius | s 0.35 m, target degree 12, R cap 1.30 m |
| Ground | Adaptive Halton Backfill | Same density and radius policy, K 9, B 18 |
| Air | Adaptive 3D lattice | s cap 0.50 m, span factor 1.25, R/s 1.75 |
| Air | Adaptive Halton Radius | s 0.65 m, target degree 8, R cap 1.35 m, up to 384 attempts, shape-aware |
| Air | Adaptive Uniform Backfill | Same density and radius policy, K 6, B 12 |

Adaptive flight PRMs estimate valid observed center volume V, resolve N as ceil(V/s³) under the frozen limits, and use the initial sphere estimate R = [3dV/(4π(N−1))]^(1/3) and the same capped shape-aware resolution as Mission 5. Lattice spacing is resolved using the observed usable span. Fixture maps, synthetic constraints and seed slots 43 and 59 were paired. Source hashes, complete fixtures and frozen input hashes are in the execution manifest. [Manifest](artifacts/mission_6/manifest.json)

## Common panel and transition refinement

| Ground | Flight lattice | Halton Radius flight | Uniform Backfill flight |
|---|---:|---:|---:|
| Fixed H4 | 14/14 | 13/14 | 13/14 |
| Adaptive Halton Radius | 14/14 | 13/14 | 13/14 |
| Adaptive Halton Backfill | 14/14 | 13/14 | 13/14 |

The 162 static records cover nine common development and optimization snapshots and two seed slots. Ground-only reached 6 of the 14 feasible slots per combination. Flight-only reached all four applicable slots with the lattice and three with each flight PRM. Verified direct flight was available for two of those slots. All six feasible-query misses were the seed-59 thin-ceiling query. Halton Radius had endpoint attachments but no roadmap connection. Uniform Backfill lacked an endpoint attachment. Changing the ground method did not recover this flight-only constraint. The three flight-lattice combinations share 13 successful queries with all flight-PRM combinations. The matched shortest-distance medians for the lattice combinations were each 3.177 m. H4 used a median 0.363 rad and 13 movement actions, adaptive ground radius 1.506 rad and 11 actions, and adaptive ground backfill 1.707 rad and 12 actions. The associated retained footprints were 8.83, 6.72 and 5.73 MiB, respectively. Medians for ground-first, ascent, descent and separate ground/flight/transition distances are in the table. [Paired differences](artifacts/mission_6/paired_static.csv) · [Common Pareto table](artifacts/mission_6/nine_combinations_pareto.csv) · [Per-fixture results](artifacts/mission_6/per_fixture.csv) · [Failures and controls](artifacts/mission_6/failures_and_controls.csv)

In transition refinement, H4 and adaptive ground Halton Backfill both used the flight lattice. The transition policies jointly varied tile width, staging height, staging radius, and cap at (0.80 m, 0.875 m, 0.85 m, 6), (0.55 m, 0.625 m, 0.75 m, 4), and (1.00 m, 1.00 m, 1.00 m, 8). They all reached both refinement cases. The middle recipe gave the shortest two-case median for each finalist. H4 improved from 3.287 to 2.931 m versus the initial recipe; ground Backfill improved from 3.480 to 2.935 m. Both use one tile-center-nearest existing supported position per tile, place the stage vertically, check landing separately from takeoff, and validate at most four nearby roadmap candidates in each direction. This test supports the joint recipe. It does not isolate each parameter's individual effect. [Transition comparison](artifacts/mission_6/transition_selection.csv) · [Selected policies](artifacts/mission_6/selected.json)

## Incremental maintenance

The fixed-frame updater reuses the existing ground maintainer. It compares immutable world snapshots, rechecks the flight valid-center mask only where a changed voxel can affect a sphere probe, and reuses the preceding shape fit when the mask stays identical. Stable deterministic sample streams and motion verdicts are reused subject to the exact pose, constraints and conservative swept-region dependencies. A changed flight graph is reconciled with the current full candidate topology. When air and resolved parameters are unchanged the native flight graph is reused. Composition reconciles the global pose and edge sets on changed snapshots. A true no-op republishes the same graph revision for the new map revision. This is local calibration and validation reuse with global topology reconciliation.

Live pose and directed edge IDs remain stable while their identities persist. Removed IDs cannot recur. Elevation changes produce new full poses and incident edges. Staged ground work commits with the combined graph after validation. A failed newer snapshot makes the current publication unavailable for that revision. Resizing, origin shifts and coordinate-frame changes require reconstructing a new fixed-frame graph instance. Discovery inside the same grid requires no reset.

All **24 replay pairs** matched fresh regeneration in graph contents, geometry, adaptive flight calibration and resolved parameters. Both paths use equivalent graph content and endpoint inputs for the route comparison. The replay verified stable incident identities and removal, restoration, and no-op behavior. The four initially censored crossings stayed unreachable. All 20 feasible replay slots reached. On the H4 reveal, estimated valid flight-center volume rose from 10.313 to 12.375 m³, with 24 new poses and 552 net new FLY edges. The shelf and elevation change reduced volume to 11.609 m³ and removed 16 TAKEOFF and 16 LAND edges net. When only the elevation patch was restored, the unchanged flight component and its calibration were reused.

| Combination, changed frames | n | Update wall median / p95 / worst | Fresh wall median / p95 / worst | Update / fresh median CPU | Update / fresh retained |
|---|---:|---:|---:|---:|---:|
| Fixed H4 + adaptive flight lattice | 8 | 232 / 413 / 430 ms | 1,304 / 1,410 / 1,449 ms | 214 / 1,204 ms | 13.78 / 8.63 MiB |
| Adaptive ground Halton Backfill + adaptive flight lattice | 8 | 192 / 355 / 372 ms | 935 / 1,134 / 1,154 ms | 177 / 895 ms | 9.79 / 6.17 MiB |

Each combination also has two initialization measurements and two no-ops. No-op wall medians were 0.089 ms and 0.072 ms, respectively. Across all 12 steps per combination, update wall p95 was 1,082 ms for H4 and 1,001 ms for Halton Backfill, including initialization in the small samples. Table timings include change detection, calibration/resolution, graph work and atomic publication. Median changed-frame cold flight calibration was 154 and 143 ms, respectively. Incremental flight calibration plus resolution was 69 and 56 ms. The full-build flight calibration and resolution fields are separate in the journals. Independent graph audit medians on changed frames were 1,784 and 893 ms. Multiple diagnostic route searches took a median 474 and 249 ms. Both are outside build latency. Endpoint validation and the independent witness/attachment audit are recorded in their own combined field. Retained memory estimates count live map, graph and identity state on both paths and maintenance caches where present. [Replay pairs](artifacts/mission_6/replay.jsonl) · [Timing and memory statistics](artifacts/mission_6/incremental_comparison.csv)

Selective traced-memory probes on the reveal retained the prior result in both paths. Incremental and fresh peaks were respectively 18.59 and 14.16 MiB for H4, and 14.78 and 10.04 MiB for ground Backfill. Measured extra allocation above each path's live baseline was 5.89 versus 7.08 MiB for H4, and 4.82 versus 5.23 MiB for Backfill. The caches raise the absolute live baseline. These are four untimed traces at seed 43, separate from the timed budget. [Peak probes](artifacts/mission_6/peak_memory.json)

## Provisional recommendation

Carry **adaptive ground Halton Backfill + adaptive flight 3D lattice**, with the 0.55 m tile, 0.625 m staging height, 0.75 m attachment radius and cap of four, as the balanced candidate. Keep **Fixed H4 + adaptive flight 3D lattice** as the low-rotation alternative. Both reached the same 14/14 common feasible slots, 6/6 confirmation slots each, and together reached all 20 feasible replay slots. Each reached the supplemental vertical detour at both seed slots after rejecting the blocked straight segment. The flight-only detour took 3.177 m, five actions, 0.5 m ascent and 0.5 m descent.

On the finalists' 14 common matched successes, the median paired shortest-distance difference (Backfill minus H4) was +0.033 m. Their separate distance medians were equal. The paired median rotation difference was zero, and the difference between their rotation medians on these 14 matches was +1.244 rad. Backfill saved a paired median 3.10 MiB of retained static graph state. Its replay update median CPU and p95 wall time were lower in this panel, with higher aggregate ground rotation. Both finalists remain Pareto alternatives. The static comparisons also retain adaptive ground Halton Radius + flight lattice as an 11-action median option. Its update behavior was outside the finalist replay. The smaller flight PRMs remain candidates for cases where their thin-ceiling miss is acceptable to the evaluation, with no algorithm eliminated. [Finalist Pareto](artifacts/mission_6/finalist_pareto.csv) · [Per-fixture comparison](artifacts/mission_6/per_fixture.csv) · [Vertical detour manifest](artifacts/mission_6/vertical_manifest.json)

## Provenance and reproduction

The campaign completed **234 timed operations** with no retries. They comprise 162 common, 12 transition refinement, eight confirmation, four supplemental vertical-detour and 48 replay operations, including all 24 fresh references. The common panel reused 117 ground and 117 flight components. Its measured composition columns report assembly and publication only where applicable. Raw operation times include whichever components were built for that operation. Cold complete-system latency is compared on replay against the fresh reference, with separate independent auditing. Deterministic lattice seed labels are pairing slots. All controlled fixtures are development or optimization. The verification checked unique jobs, condition pairing, selection, counts and audit findings. The Mission 5 derived progressive table corrects 30 PRM spacing entries across 39 rows using their frozen adaptive profiles, changing only the spacing column. The archived progressive table and historical Mission 5 review package were preserved. [Coverage](artifacts/mission_6/coverage.json) · [Operations](artifacts/mission_6/operations.jsonl) · [Corrected Mission 5 table](artifacts/mission_5_flight/progressive_corrected.csv)

Reproduce from the original repository using its .venv. Use a clean separate output directory for a fresh independent run. Set the same --output path on the benchmark, vertical-confirmation, memory and summary commands to keep a fresh run separate. The default artifact directory resumes existing results. A replay interrupted mid-run can require rebuilding private state, and every attempted timed operation is charged to the hard cap.

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python -m scripts.benchmark_mission6
.venv/bin/python -m scripts.confirm_vertical_mission6
.venv/bin/python -m scripts.profile_mission6
.venv/bin/python -m scripts.summarize_mission6
cat artifacts/mission_6/pytest.txt
.venv/bin/python -m scripts.package_mission6
~~~

Implementation files include [composition and publication](m4_planning_core/multimodal_heading.py), [independent composition audit](m4_planning_core/multimodal_heading_reference.py), [multimodal maintenance](m4_planning_core/incremental_multimodal.py), [flight generation hooks](m4_planning_core/flight_graph.py), [flight calibration reuse](m4_planning_core/flight_calibration.py), and [focused regressions](test/test_mission6.py). Benchmark and aggregation source, data and logs are indexed in [the review package](ARCHIVE_SCOPE.md).

The consolidated relevant regression passed **268 tests**. Focused cases cover composing and independently auditing a safe crossing, vertical direction limits, unknown staging voxels, calibration matching for both flight PRMs, and publication failure after staging. The benchmark sources and frozen input hashes matched the recorded manifest. Added flight validator/sampler injection and dirty-mask arguments preserve the previous default flight build. The historical Mission 5 source hashes refer to its archived copies. [Pytest output](artifacts/mission_6/pytest.txt) · [Verification transcript](artifacts/mission_6/verification.txt)

## Limitations

The frame is fixed, and the replay is one sequence on a bridge fixture with six snapshots and two seed slots. Only the two finalists received timed incremental replay. The other combinations retain static measurements, and both shortlisted flight PRMs are exercised in focused adaptation and equivalence tests. Static rows count all poses and report directed edges by primitive. The selective memory probes additionally split WALK and FLY pose counts. Ground and flight builder policies remain frozen. The current flight build on changed air reconstructs candidate topology when the air raster or resolved configuration changes. The staged transition policy tests one existing support position per tile. Other safe positions in that tile can be missed. Bounds, resolution, body envelopes and contact/flight models are synthetic. The evaluator does not impose flight yaw dynamics or confirm takeoff/landing controls, sensors, clearance envelopes, or hardware capability. Calibration and topology changes remain global where required. WSL CPU/wall and Python allocation estimates are synthetic, and the compact panel does not establish hardware performance or a universal optimum. Held-out data and the external Cost interface remain reserved for later work.

Mission 6 is ready for external technical review. Mission 7 has not started.
