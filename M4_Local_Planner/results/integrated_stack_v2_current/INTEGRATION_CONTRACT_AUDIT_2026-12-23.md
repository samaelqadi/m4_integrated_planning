# Exact v2 integrated-stack contract audit

**Snapshot:** 2026-12-23. Read-only audit; no source, manifest, or raw matrix row was modified. The official flight-assisted runner was left active.

## Source identity

The selected input archive is `C:\Users\samat\Downloads\M4_Pre_Local_Planner_Fresh_Start_v2.zip`, SHA-256 `62db7a2c04a52b9fd245fd0ff6f217c45dd4b001851be66d1fea8d22c1ea30a5`. The isolated provider tree used by the active runner is `/tmp/m4_integrated_v2_counter`, 125 files, tree SHA-256 `703d950cd9f8e5e3a4474a399d0fedb8a465baecb02eb16a33bad1f3b99c7c5b`. Its native bridge is the separately instrumented build; its source is not edited. The Stack, V5, Global Planner header, native source, Graph Generation, and instrumented bridge hashes checked in that tree are:

| v2 file | SHA-256 |
|---|---|
| `integration/stack.py` | `567e3ff1ba7ca54a5e51097207a7ca97029af0db2678871433751801ed700033` |
| `integration/m4_costfunction.py` | `2fd6c4302b78942dd4bdf79b7e539ba71b65f2f5ecf4137aaed6ba4f98eea7fd` |
| `integration/m4_global_planner.hpp` | `67f579ebebe719da5481f1717f1bfb8f01aff65e85adc97d3ab82bf622e7eb88` |
| `integration/native.cpp` | `40d2d6addb26e45683506be68091a8f9d4259103c358c247215b2d05b5024a88` |
| `m4_planning_core/generation.py` | `4b56adae8c79ca22ee8bd6c44c5088c984f625b88b00e7fe925cb46e01b764aa` |
| `integration/_native.so` (instrumented bridge) | `3259e04fbca2dfaa82596371e710414b07732d60270756dcb44d789b6c503660` |

The original ZIP remains unchanged. The only intentionally separate provider artifact is the counter-enabled native bridge built from the unchanged v2 `integration/native.cpp` and build instructions; the active matrix manifest binds its hash.

## Actual output and input boundary

The v2 Stack emits a top-level status. A `MOVE` has this shape, from the actual pybind conversion:

```json
{
  "status": "MOVE",
  "command": {
    "graph_id": "mission-1",
    "execution_id": 42,
    "movements": [
      {"edge_id": 91, "edge_revision": 3},
      {"edge_id": 104, "edge_revision": 1}
    ]
  }
}
```

This is the real output shape; the command also contains `graph_id`. References are ordered, but the Stack sets the pending execution to `movements[0]`. The Local Planner adapter consumes only that first reference, resolves it through the Stack by graph ID, execution ID, edge ID, and edge revision, obtains the directed source/target/movement object, converts coordinates and mode, and verifies that the ticket source equals confirmed localization before planning. It does not authorize the later route references or rewrite the global route.

| Source location | Verified behavior |
|---|---|
| `/tmp/m4_integrated_v2_counter/integration/native.cpp:48-59` | Returns top-level status and command fields `graph_id`, `execution_id`, and ordered `{edge_id, edge_revision}` movement references. |
| `/tmp/m4_integrated_v2_counter/integration/stack.py:275-302` | `next()` sets pending state from the first movement reference; `resolve()` validates graph, execution, edge and revision before returning the upstream motion. |
| `local_planner/stack_adapter.py:53-81` | Resolves one edge and creates `GlobalEdgeTicket` with graph/map/edge revisions, frame, node IDs, movement and poses; rejects a confirmed-pose/source mismatch. |
| `/tmp/m4_integrated_v2_counter/integration/stack.py:26-27,67-84` | Graph node fields use metres and radians (`x_m`, `y_m`, `z_m`, `yaw_rad`), mode, IDs and frame metadata. V5 edge features use path lengths/ascent/descent in metres and turn radians. |

The proposed Local Planner trajectory is typed as parent ticket, ordered poses, durations and segment movement types in `local_planner/contracts.py:145-167,171-230`. Authorization binds trajectory/pose digests and graph/map/obstacle/localization/capability revisions in lines 233-257; execution results carry attempt ID, outcome, confirmed pose, executed pose prefix, progress fraction and feedback sequence in lines 253-267. These are provisional simulation contracts. No owner-approved physical controller message or production interface was present in this audit.

## V5 prices drive the actual Global Planner

This is not post-execution-only pricing. The actual v2 `Stack.observe()` calls Graph Generation with the observed world and confirmed anchor, then `_price()` invokes Cost Function V5. V5 publications update the Stack weight table, and `_bridge.load()` receives each eligible edge with `self._weights[i][0]` as its weight. The native bridge loads that value into the actual `WeightedGraph`. The bundled Global Planner's `choose_route()` compares direct edge weights and its correction search sums `e.weight`.

| Source location | Evidence |
|---|---|
| `/tmp/m4_integrated_v2_counter/integration/stack.py:4-5,108-146` | Actual Graph Generator update followed by V5 pricing on generated graph revisions. |
| `/tmp/m4_integrated_v2_counter/integration/stack.py:93-106,153-164` | V5 `weight` publications populate the weight table; those exact values feed native graph arcs. |
| `/tmp/m4_integrated_v2_counter/integration/native.cpp:26-35` | Native bridge builds outgoing weighted edges and installs the graph in the Global Planner. |
| `/tmp/m4_integrated_v2_counter/integration/m4_global_planner.hpp:482-525,540-545` | Hybrid 1.0 route selection compares eligible edge weights and adds edge weights during correction search. |
| `tests/test_stack_adapter_v2_integration.py:55-76` | Regression makes edge 10's actual V5 weight lower than edge 20's, then asserts that the actual Stack-selected route begins with edge 10. |

The regression uses a controlled graph revision so it isolates the routing-price boundary. The current integrated mission runner separately calls the actual v2 Graph Generator, V5, Weighted Graph, Global Planner and Local Planner pipeline; the controlled regression is not presented as a full-mission substitute.

## Feedback, deferral and simulated execution

The v2 Stack accepts pending feedback only when command identity and graph revision are consistent. It supports `IN_PROGRESS`, `SUCCEEDED`, `FAILED`, `STOPPED_EARLY`, `CANCELLED` and `DEFERRED`; a deferred failure must confirm the original anchor. The Local Planner reports its exact execution and edge references. A local refusal is passed to actual GP as `DEFERRED`, leaving the confirmed source anchored so the GP can exclude that movement and choose again. The adapter can clear temporary local exclusions after a newer map when Graph Generation reuses the graph revision.

- `/tmp/m4_integrated_v2_counter/integration/stack.py:184-215`: exact feedback validation and pending-command state transitions.
- `local_planner/stack_adapter.py:83-100`: feedback forwarding and local-exclusion refresh boundary.
- `scripts/integrated_mission_smoke.py:325-346,368-425,442-480,509-523`: actual Stack handoff, refusal/oracle deferral, simulated Motion Control execution and feedback, and confirmed-pose reanchor after early stop.
- `tests/test_stack_adapter_v2_integration.py:16-52`: deferred edge remains excluded across a same-graph-revision map update, then is cleared and reconsidered.

Motion Control is `SimMotionControl` only (`local_planner/providers.py:27-43,163-163,237-281`). It supplies a capability snapshot and authorizes, executes, accepts feedback and reconciles simulated outcomes. It is not physical executability or a hardware test.

## Flight authorization and the newly required crawl-versus-flight policy

The current fixture has explicit simulated capability flags in `scripts/run_integrated_matrix_no_timers.py:18-24`. In `scripts/integrated_mission_smoke.py:85-100`, those flags build the Motion Control capability snapshot. The `authorize_air` callback at lines 247-252 returns all `FLY`, `TAKEOFF` and `LAND` edges when the scenario-level `flight_authorized` flag is true. The Stack then excludes rotations when disabled and excludes all aerial/transition edges not returned by the callback (`/tmp/m4_integrated_v2_counter/integration/stack.py:153-164`). Directed transitions retain their edge IDs; the Local Planner ticket contract prohibits implicit mode changes except `TAKEOFF` or `LAND` (`local_planner/contracts.py:145-167`).

The new flight policy is **not** established by this historical matrix: flight may be used only when crawling is infeasible or when an authorized flight route is cheaper by total V5 cost, including takeoff and landing. The present `authorize_air` callback is a scenario-level allowlist; it does not compare crawl feasibility with the full flight-route V5 total. The Local Planner is ticket- and capability-bound and does not select a global route or add a takeoff/landing transition, but no regression locks this complete route-level policy. The current matrix must remain labelled historical with respect to this rule. A new policy test needs paired crawl/flight alternatives, full V5 totals including directed takeoff and landing, an assertion that only the Global Planner selects a flight route under the gate, and an assertion that the Local Planner remains confined to the selected ticket while Motion Control separately authorizes its trajectory.

## Current emitted matrix rows

The five shards share integration source hash `57ff2a7ba5d2d4f0af0d1bffdbd2edd40db52fa2436b9d13e85474c60827a329`; each manifest identifies provider tree `703d950cd9f8e5e3a4474a399d0fedb8a465baecb02eb16a33bad1f3b99c7c5b`, `timers_used=false`, and the Graph Generation `perf_counter` hook stubbed. The manifest's `actual_run_count: 14` is the intended count for each family, not its current output-line count.

At the final pre-note recheck, the four non-flight families each had 14 rows and the flight-assisted shard had 5 rows, for **61/70 emitted arms**. The flight rows are:

| Method | Rotation | Outcome | Decisions | Global replans |
|---|---|---|---:|---:|
| adaptive_switching | off | UNRESOLVED | 96 | 50 |
| orca_vo | on | UNRESOLVED | 96 | 7 |
| adaptive_switching | on | UNRESOLVED | 96 | 3 |
| deterministic_trajectory_sampling | off | UNRESOLVED | 96 | 66 |
| dynamic_window | on | UNRESOLVED | 96 | 3 |

Across 61 emitted rows: 1 `COMPLETE`, 48 `NO_REACHABLE_TARGET`, and 12 `UNRESOLVED`; unsafe approvals 0 and independent-oracle collisions 0. At the pre-note recheck, PID 16619 still existed and the shard remained at 5 rows. No matrix merge was performed. No computational timer is reported.

## Required gaps and boundaries

1. **The 70-arm comparison is incomplete.** Only 5/14 flight-assisted rows are present. The 61-row outcome mix is unsuitable for a final integration selection; most arms do not reach a target and all 5 flight-assisted arms are unresolved.
2. **New policy tests are missing.** There is no crawl-infeasible-or-cheaper gate for flight, no full V5 comparison of a crawl mission against a flight route including takeoff and landing, and no assertion that only the Global Planner authorizes flight.
3. **Integrated randomized coverage is too narrow for the latest request.** This matrix uses five fixed upstream development environment names, not progressive fresh randomized indoor levels with nonuniform layouts, new held-out environment families, and matched failure schedules. In the integrated smoke runner, observation evidence is built with `obstacle_detection_probability=1.0` and `false_positive_probability=0.0` (`scripts/integrated_mission_smoke.py:294-297`); randomized sensing failure cases exist in separate standalone studies, not this integrated matrix.
4. **Controller and provider claims are simulation-only.** The final Motion Control, Mapping, Localization and capability interfaces remain provisional; there is no production provider evidence or physical safety claim.
5. **The full upstream v2 Python test collection has a packaging gap.** Historical test imports refer to absent `scripts.audit_stage5_prm` and `scripts.benchmark_mission6`. The explicit scoped v2 provider suite remains 41 passed plus 36 subtests, with native validation and the bundled GP benchmark logged separately; this is not a full collection pass.
6. **Selection and final holdouts remain open.** Preserve the previous standard/OOD locked results as historical. Do not treat them as final under the new selection process. Fresh locked families belong after algorithm/fallback qualification and freeze.

No reproducible defect in the upstream v2 planning source was identified in this pass. No code correction was made. The currently running flight shard was not restarted or stopped.

## Reproduction and audit commands

From WSL, with the verified provider tree and worktree on `PYTHONPATH`:

```bash
cd /mnt/c/Users/samat/Documents/Codex/2026-12-21/new-chat/work/M4_Local_Planner_Fresh
PYTHONPATH=/tmp/m4_integrated_v2_counter:$PWD /tmp/m4lp-validation-venv/bin/python -m pytest -q tests/test_stack_adapter_v2_integration.py
sha256sum /tmp/m4_integrated_v2_counter/integration/stack.py \
  /tmp/m4_integrated_v2_counter/integration/m4_costfunction.py \
  /tmp/m4_integrated_v2_counter/integration/m4_global_planner.hpp \
  /tmp/m4_integrated_v2_counter/integration/native.cpp \
  /tmp/m4_integrated_v2_counter/m4_planning_core/generation.py \
  /tmp/m4_integrated_v2_counter/integration/_native.so
wc -l results/integrated_stack_v2_current/flight_assisted_development.jsonl
```

The matrix runner is `scripts/run_integrated_matrix_no_timers.py`. Do not rerun that flight shard or duplicate an arm while PID 16619 owns it. The merge guard is `scripts/merge_integrated_matrix_shards.py`; merge only after all 70 unique family/method/rotation keys exist.

