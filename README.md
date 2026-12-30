# Integrated M4 planning - Local Planner v1.0

Current software stack: Graph Generation -> Cost Function V5 -> Weighted Graph and Hybrid Weighted DFS-NN Global Planner -> modular Local Planner -> simulated Motion Control. The external live controller is not supplied here.

- [Final Graph Generation integration and validation](FINAL_GRAPH_INTEGRATION.md)
- [Pipeline optimization and laptop cycle measurements](PIPELINE_OPTIMIZATION.md)
- [Local Planner module, setup and tests](M4_Local_Planner/README.md)
- [One-page architecture and exact interfaces (PDF)](M4_Local_Planner/M4_Local_Planner_Architecture.pdf)
- [Architecture and complete typed interface contract](M4_Local_Planner/ARCHITECTURE_AND_INTERFACES.md)
- [Mission plan](M4_Local_Planner/MISSION_PLAN.md) and [blind release audit](M4_Local_Planner/BLIND_AUDIT.md)
- [Raw integrated simulation evidence and qualification summary](M4_Local_Planner/results/m4_geometry_integrated_autonomous/qualification_summary.json)
- [Previous Local Planner release verification](integration/local_planner_release_checks/README.md)

The autonomous simulator uses incremental observed occupancy, confirmed poses and native directed edge references. The Local Planner uses bounded motion-primitive A*, swept-volume evidence checks, V5 pricing and Motion Control authorization. After bounded local alternatives are exhausted the Stack receives DEFERRED for event-driven replanning. Flight admits only upstream authorized complete directed movements under the two-case flight policy. Real controller transport and physical capabilities are pending.

## Reproduce the current Local Planner integration

From the root on Linux or WSL, with Python 3.12 and the validation dependencies:

```sh
python -m pip install -r M4_Local_Planner/requirements-validation.txt pybind11==3.1.0
M4_COUNT_OPS=1 bash build.sh
export M4_PROVIDER_ROOT="$PWD"
export PYTHONPATH="$PWD/M4_Local_Planner:$PWD"
cd M4_Local_Planner
python -m pytest -q -rs tests
```

See [SOURCE_REVISION.md](SOURCE_REVISION.md) for provenance and
[the final branch results](FINAL_GRAPH_INTEGRATION.md#profile-i-closed-loop-evidence) for current graph
validation. Final locked mission evaluation and live hardware integration are open.

---

## Historical upstream research and prior reproduction

# Autonomous M4 exploration

No destination list, endpoint or mandatory return. The simulation uses Profile I, V5 and Hybrid Weighted DFS–NN 1.0. The Python part of the Global Planner (integration/exploration.py) computes viewpoints from observed occupancy. The native route selector receives only internally chosen states. No geometry or cost changes were made to the routing algorithm.

## Run

Use the installation instructions below, then run from the project root.

```sh
bash build.sh
bash regress.sh
python3 hidden.py development open_room I 0.5
python3 autonomous_trials.py
```

Use sensor_range and near_range in Stack as shown below. They describe the sensor model, never a destination. Without sensor_range the earlier manual interface remains available for compatibility. The simulation calls the autonomous mode automatically. Use observe for observed maps and structural changes, then feedback for confirmed localization or execution. Call next after events. For new observations between graph publications, call stack.scan(graph_revision, map_revision, state_sequence, floor_occupancy, air_occupancy_or_None) before next. Use immutable arrays aligned to the current map. Publish corrections or obstacle changes via observe before dispatch. Do not issue update_targets in autonomous mode.

The selector checks unknown cells immediately bordering known free space. It tests range, near field, heading and sampled line of sight through known cells. It never authorizes motion through unknown space. Confirmed poses already considered are suppressed until a conflicting map correction. The model assumes a scan at each confirmed pose. A failed scan needs external recovery. Visibility predicts potential observation, not a guaranteed detection. Flight states can contribute floor or air observations only via authorized connectivity. Restrict air upstream to complete approved maneuvers. No approval means no flight. The supplied autonomous trials use no flight authorization. There is no fabricated bypass evidence.

The 0.43 m near field and 1.75 m forward hemisphere are fixture parameters only. Reuse existing sensor observations, not raw camera frames. Frontier extraction scans the observed grid and uses the existing SciPy spatial index for range queries. Visibility is shared across headings at one position. Real hardware, survivor detection and autonomous proof of mission completion are outside these simulations. UNRESOLVED means no current useful candidate with sufficient evidence to move. NO_REACHABLE_TARGET means candidates exist but no allowed path reaches them. COMPLETE still requires independent proof.

Current evidence is autonomous.csv and AUTONOMY_TESTS.txt. The CSV uses one process, so peak_KiB is cumulative high water. The independent room test includes a separate simulator certificate. All earlier screenshots, replay scripts, historic comparisons and OBSERVATION_TARGETS.md describe older modes. See SIMULATION_PROMPT.txt for further validation.

---

# M4 integrated planning stack · V5 rotation candidate

**Profile I** is selected. Read [results](planner_correction/RESULTS.md) and [reproduction commands](planner_correction/README.md). Older research and root CSVs are historical.

Observed WorldModel → GraphGenerator.update_heading → V5 CostFunction.process → native Hybrid Weighted DFS–NN (1.0) → movement reference or cancellation. The historical upstream-only snapshot predates the Local Planner release; live controller and ROS transport are external. The Python cost kernel runs by default. The candidate archive, including the original verification and backend files, is in integration/V5_candidate.zip.

## Reproduce on Linux

Use CPython 3.12 with development headers, g++ with C++17 and ASan/UBSan, and a fresh environment. Run from this directory with assertions enabled. The native build is the existing Global Planner binding. No Dafny or compiled Cost Function backend is required. Evaluation replaces the corresponding CSVs, so use a working copy.

```sh
python3 -m pip install numpy==2.3.5 scipy==1.17.0 PyYAML==6.0.3 pybind11==3.1.0 pytest==9.2.0 matplotlib==3.10.8
export OPENBLAS_NUM_THREADS=1
bash build.sh
bash regress.sh
sha256sum -c locked.sha256
python3 planner_correction/validate_results.py
```

## Event contract

```python
from integration.stack import Stack
stack = Stack(graph_id, fixed_frame, approved_config, authorize_air,
              rotation_cost_per_rad=approved_positive_k, seed=seed,
              sensor_range=forward_range_m, near_range=near_range_m,
              rotation_enabled=False, completion_evidence=trusted_check)
priced, hits = stack.observe(observed_world, map_revision, timestamp_ns, confirmed_pose=launch_pose)
revision = stack.revision
# Supply confirmed localization for this graph. Sequence starts at 1.
accepted = stack.feedback(graph_id, revision.number, 1, timestamp_ns, confirmed_node_id)
decision = stack.next()
if decision["status"] == "MOVE":
    command = decision["command"]
    motion = stack.resolve(command["graph_id"], command["execution_id"],
                           **command["movements"][0])
```

Supply a positive rotation cost per radian explicitly. Changing it requires a fresh instance. Serialize events. Use a unique graph ID per mission, a fixed geometry and frame, known map revisions and actual observations. Supply the approved MultimodalBuildConfig. If WorldModel lacks a frame, the caller certifies the frame passed to Stack. Keep missing air unknown when future observations may cover it. Initial localization must identify a generated full pose, including heading and mode. Never snap to a guessed anchor.

The caller supplies authorize_air(revision, weights) returning a set of approved directed flight, takeoff and landing IDs for this immutable revision. Values in weights are (weight, lower, upper). Approval must cover the full maneuver under the robot's flight policy, including transitions. Generation alone cannot certify a cheaper bypass. Deny uncertain air movements. The callback must be deterministic for a revision. Fence changing external permissions at dispatch. Use a new graph instance after settling commands if policy changes independently. Test oracles are fixture-only.

Use next() after events. Only MOVE.command and CANCEL.cancellation go to execution. Only the first reference is authorized. Resolve immediately before execution and deduplicate by graph ID and execution ID. The generated Motion holds both full poses, movement type and signed turn. External execution owns tracking, safe cancellation and feedback. On any observation failure, stop dispatch, read next() for cancellation, and recover with a higher observation revision. Preserve terminal feedback until recovery. Repeated or stale reports return False. Call feedback with graph_id, graph_version, state_sequence, timestamp_ns, confirmed_current_node_id (or None), execution_id, edge_id, edge_revision and execution_status (IN_PROGRESS, SUCCEEDED, FAILED, STOPPED_EARLY or CANCELLED). Supply a strictly increasing sequence, and the graph version of the report between dispatch and current version. Recovery requires a confirmed anchor for new movement. Successful occupancy is distinct from inspection. Only a trusted mission owner with independent evidence may invoke attest_complete(graph_id, revision_number). Alternatively provide trusted_check(graph_id, graph_version, map_revision) returning True only with independent current proof. Omit it when unavailable. Each observation invalidates old proof. The exact launch_pose tuple is (x, y, z, yaw, NodeMode.WALK) in metres and radians. Pass it at launch, then confirm the matching ID through feedback. Omit confirmed_pose for normal updates. Use next(budget_exhausted=True) at the cap after publishing final observations. Pending execution and verified completion take precedence. BUDGET blocks new moves. WAIT_GRAPH requires an anchor or graph, NO_REACHABLE_TARGET means remaining places lack an eligible route, and UNRESOLVED means no new place remains without proof. Enable turns only with confirmed capability.

---

# M4-Graph-Generation (standalone reference only)

Standalone Python graph generation for the M4 multimodal robot. The runtime consumes observed Ground Mapping snapshots and optional aligned 3D occupancy. It publishes an unweighted sparse directed graph for Cost, with stable full-pose identities and directed validated movement primitives. Unknown air remains unavailable for flight.

| Profile | Ground | Air |
|---|---|---|
| F, default | Adaptive heading-aware Halton Radius | Adaptive Halton Backfill |
| I, resource-efficient alternative | Adaptive Halton Backfill | Adaptive Halton Backfill |
| A, validation baseline | H4 | Adaptive 3D lattice |

## Setup

Use CPython 3.12. The saved measurements were collected in WSL.

~~~bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements-lock.txt
.venv/bin/python -m pip install --no-deps -e .
.venv/bin/python -m pip check
~~~

## Runtime usage

Construct a WorldModel from the accumulated Mapping layers covered by the input contract. Supply the approved motion limits when constructing the generator. Keep one generator instance per fixed-frame map stream.

~~~python
from m4_planning_core.generation import GraphGenerator

generator = GraphGenerator(map_id, approved_motion_config)  # F
publication = generator.update(observed_world, map_revision=map_revision)
sparse_graph = publication.to_graph()
heading_revision = publication.heading_revision
~~~

Cost joins the two views by node and edge ID within one publication. Check that the publication matches the current map revision before consumption. [Mapping input](MAPPING_INPUT_SCHEMA.md) · [Cost schema](COST_OUTPUT_SCHEMA.md) · [Runtime handover](MISSION_8_HANDOVER.md)

## Evidence and reproducibility

- [Mission 7 final decision, mathematics and scalability](mission7_closure_package/REVIEW_INDEX.md)
- [Ten-candidate comparison](MISSION_7_COMPARISON.md) and [Mission 7 raw and derived results](artifacts/mission_7/)
- [Mission 8 regression transcript](artifacts/mission_8/pytest.txt)
- [Earlier environment inventory](ENVIRONMENT_EXPANSION_PROGRESS.md), [ground optimization](MISSION_3B_PROGRESS.md), [flight optimization](MISSION_5_PROGRESS.md) and [multimodal maintenance](MISSION_6_PROGRESS.md)
- [Archive scope and omitted artifacts](ARCHIVE_SCOPE.md)

Run the saved-result verifier to reproduce the Mission 7 tables from the bundled journals without graph builds.

~~~bash
.venv/bin/python mission7_closure_package/verify_saved_results.py
~~~

The affected regression command is recorded in the Mission 8 transcript. Synthetic results do not establish deployed robot safety or Jetson latency. With the agreed 2.5D feed, verified air and transition connectivity remains unavailable until aligned observed 3D evidence is supplied.
See SCREENSHOTS.md for the added replay viewer and regeneration command.
