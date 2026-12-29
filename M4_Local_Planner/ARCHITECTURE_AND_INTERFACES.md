# M4 Local Planner architecture and exact Python interfaces

The selected package is `LocalPlanner.for_m4(motion_control, quote_provider)`.
The Local Planner uses bounded motion-primitive A* for WALK and authorized FLY
movements. V5 ranks candidate trajectories and Motion Control authorizes
and executes them. A safe local observation wait preserves the active ticket.
Exhausted recovery reports a local deferral to the Global Planner.

## Component architecture

```mermaid
flowchart LR
  MAP[Mapping and perception] --> GG[Graph Generation]
  LOC[Localization] --> GG
  GG --> V5[Cost Function V5]
  V5 --> WG[Weighted directed graph]
  WG --> GP[Global Planner]
  GP -->|MOVE or CANCEL| AD[StackLocalPlannerAdapter]
  MAP -->|ObservationEvidence| LP[Local Planner]
  LOC -->|Confirmed Pose| LP
  AD -->|GlobalEdgeTicket| LP
  LP -->|Candidate trajectory quote| V5
  V5 -->|V5 weight| LP
  MC[Motion Controller] -->|Capabilities and authorization| LP
  LP -->|Trajectory and attempt ID| MC
  MC -->|ExecutionResult and confirmed pose| AD
  LP -->|GLOBAL_REPLAN or WAIT_FOR_EVIDENCE| AD
  AD -->|Stack.feedback| GP
```

The four integrated planning components are Graph Generation, Cost Function
V5, Global Planner (including its Weighted Graph), and Local Planner. Mapping,
localization and Motion Control are external providers. The code-level Python
contract below is implemented. The transport for the real controller, including
ROS messages or services, still needs to be agreed with that team. The current
software integration uses simulated Motion Control.

## 1. Global Planner output to the Local Planner

The unchanged native Global Planner bridge returns a Python dictionary from
`stack.next(budget_exhausted=False)`.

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

The IDs are illustrative. The field names and nesting are exact. A cancellation
has this shape from the same API.

```json
{
  "status": "CANCEL",
  "cancellation": {
    "graph_id": "mission-1",
    "execution_id": 42,
    "edge": {"edge_id": 91, "edge_revision": 3}
  }
}
```

Other statuses are dictionaries containing the single key `status`.
The available values are `WAIT_EXECUTION`, `WAIT_GRAPH`,
`NO_REACHABLE_TARGET`, `UNRESOLVED`, `COMPLETE`, `INVALID_INPUT`,
`COST_OVERFLOW`, and `BUDGET`.

The adapter resolves only the first movement using the exact call:

```python
motion = stack.resolve(
    command["graph_id"], command["execution_id"], **command["movements"][0]
)
```

The motion supplies `source`, `target`, and `movement`. The active graph
publication supplies the source and target node IDs and graph/map revisions.
The adapter then creates the following strongly typed object from
[`local_planner/contracts.py`](local_planner/contracts.py).

```python
GlobalEdgeTicket(
    graph_id="mission-1", frame_id="map",
    graph_revision=7, map_revision=12,
    execution_id=42, edge_id=91, edge_revision=3,
    source_node_id=8, target_node_id=9,
    movement=Movement.FORWARD,
    source=Pose(x_m=1.0, y_m=2.0, z_m=0.0, yaw_rad=0.0, mode=Mode.WALK),
    target=Pose(x_m=1.5, y_m=2.0, z_m=0.0, yaw_rad=0.0, mode=Mode.WALK),
)
```

The planner consumes `planner.plan(ticket, evidence, confirmed_pose)`.
`Pose` coordinates are metres, yaw is radians, and the mode is `WALK` or
`FLY`. Upstream `CRAWL` is normalized to `WALK`. Supported movement
values are `FORWARD`, `ROTATE`, `FLY`, `TAKEOFF`, `LAND`.
The remaining references in the command are advisory to the Local Planner.

## 2. Other Local Planner inputs

`ObservationEvidence` is the exact dataclass from
[`contracts.py`](local_planner/contracts.py):

| Fields | Meaning |
| --- | --- |
| `graph_id`, `frame_id` | Namespace and metric frame |
| `map_revision`, `obstacle_revision`, `localization_revision`, `sensor_tick` | Nonnegative input revisions and observation tick |
| `known_free_regions`, `observed_obstacles`, `unknown_regions` | Tuples of `Box(low, high, source_id="")` with three metric coordinates per endpoint |
| `dynamic_tracks` | Tuple of `DynamicTrack` values |
| `localization_sigma_m`, `obstacle_uncertainty_m` | Three localization margins and obstacle margin, metres |
| `sensor_origin`, `sensor_yaw_rad`, `sensor_range_m`, `sensor_fov_rad`, `sensor_near_range_m` | Optional sensor geometry |
| `stale` | Observation validity flag |
| `untracked_motion_speed_bound_mps`, `untracked_motion_acceleration_bound_mps2` | Supplied unknown-motion bounds |

`DynamicTrack` fields are `track_id`, `position`, `velocity_mps`,
`radius_m`, `uncertainty_m`, `observed_at_tick`, `valid_through_tick`,
`velocity_uncertainty_mps`, and `acceleration_uncertainty_mps2`.
Only current observed evidence is supplied. Unknown space remains blocked.

The confirmed localization pose is a separate `Pose` and must match the
ticket source at dispatch.

The controller provides `Capabilities` via `capabilities(ticket)`.
The exact fields are:

```python
Capabilities(
    provider_revision=1,
    modes=frozenset({Mode.WALK}),
    movement_types=frozenset({Movement.FORWARD}),
    max_speed_mps=((Mode.WALK, 1.0),),
    max_acceleration_mps2=((Mode.WALK, 1.0),),
    max_yaw_rate_radps=((Mode.WALK, 1.2),),
    max_slope_rad=((Mode.WALK, 0.5),),
    footprint_radius_m=((Mode.WALK, 0.4),),
    can_stop=True, can_rotate=False, can_hover=False, can_reverse=False,
    modified_trajectory_authorized=True,
    authorized_transition_edge_ids=frozenset(),
    robot_geometry=None,
)
```

The example values describe a test fixture. Real capabilities must be supplied
by the controller. The optional `RobotGeometry(reference_id, rolling, flying,
takeoff=None, land=None)` uses `BodyEnvelope(low_m, high_m)` boxes relative
to the agreed pose reference; each coordinate is in metres. Actual intermediate
takeoff/landing geometry and pitch/roll clearance require the responsible
component's confirmation.

V5 implements the scalar `CostQuoteProvider.quote(trajectory) -> float`.
The included adapter uses the external unchanged V5 source.

## 3. Local Planner output to Motion Control

The planner returns one of the following dictionaries. A successful decision
includes typed objects `Trajectory` and `Authorization`, not a JSON string.

```python
{
    "kind": "EXECUTE",
    "attempt_id": 1,
    "trajectory": trajectory,       # exact Trajectory dataclass
    "authorization": authorization, # exact Authorization dataclass
    "quote_v5": 0.5,
    "source": "original_directed_movement",
}
```

```python
Trajectory(
    poses=(source_pose, target_pose),  # tuple[Pose, ...]
    durations_s=(1.4142135623730951,),  # tuple[float, ...], one per segment
    movements=(Movement.FORWARD,),    # tuple[Movement, ...]
    parent_ticket=ticket,             # original GlobalEdgeTicket
)
```

The example duration is for a simulated 0.5 m move with the stated fixture
limits. Motion Control receives the complete trajectory and owns physical
executability. Every candidate must be authorized through the actual interface:

```python
capabilities(ticket: GlobalEdgeTicket) -> Capabilities
authorize(ticket: GlobalEdgeTicket, trajectory: Trajectory,
          evidence: ObservationEvidence, confirmed_pose: Pose) -> Authorization
execute(attempt_id: int, authorization: Authorization,
        trajectory: Trajectory) -> ExecutionResult
reconcile(attempt_id: int) -> Pose | None
```

`Authorization` fields are `accepted: bool`, `token: str | None`,
`binding: SafetyBinding`, and `reason: str`. `SafetyBinding` fields
are `trajectory_digest`, `pose_digest`, `graph_revision`, `map_revision`,
`obstacle_revision`, `localization_revision`, and `capability_revision`.
The controller issues the token. A capability change invalidates the old token.

The controller response is the exact dataclass:

```python
ExecutionResult(
    attempt_id=1,
    outcome=Outcome.SUCCEEDED,
    confirmed_pose=target_pose,
    executed_poses=(source_pose, target_pose),
    progress_fraction=1.0,
    feedback_sequence=1,
    reason="",
)
```

The outcome enum is `SUCCEEDED`, `REJECTED`, `PARTIAL`, `CANCELLED`,
`UNKNOWN`, or `PROVIDER_OUTAGE`. A partial result must preserve the actual
executed prefix and confirmed pose. An ambiguous result requires reconciliation.

Waiting and exhausted recovery have these exact dictionary shapes:

```python
{"kind": "WAIT_FOR_EVIDENCE", "reason": "observation evidence is stale"}
{"kind": "WAIT_FOR_EVIDENCE", "reason": "authorized stationary observation interval",
 "simulated_hold_ticks": 4}
{"kind": "GLOBAL_REPLAN", "reason": "bounded local alternatives exhausted"}
```

An authorized observation interval uses the optional provider method
`authorize_hold(ticket, evidence, confirmed_pose, duration_s) -> bool`.
The live hold execution and cancellation transport still needs the controller.

## 4. Local Planner output to Global Planner

The Local Planner decision is translated to the actual Stack's feedback call
by [`StackLocalPlannerAdapter.feedback()`](local_planner/stack_adapter.py).
The function is the implemented Python interface:

```python
accepted = stack.feedback(
    graph_id=ticket.graph_id,
    graph_version=ticket.graph_revision,
    state_sequence=feedback_sequence,
    timestamp_ns=timestamp_ns,
    confirmed_current_node_id=confirmed_node_id,
    execution_id=ticket.execution_id,
    edge_id=ticket.edge_id,
    edge_revision=ticket.edge_revision,
    execution_status=status,
)
```

For example, exhaustion at the source translates to this call's fields:

```json
{
  "graph_id": "mission-1",
  "graph_version": 7,
  "state_sequence": 2,
  "timestamp_ns": 300,
  "confirmed_current_node_id": 8,
  "execution_id": 42,
  "edge_id": 91,
  "edge_revision": 3,
  "execution_status": "DEFERRED"
}
```

This JSON displays the exact keyword fields of the Python call. The Stack
does not currently receive a JSON message on a live transport.

| Stack status | Meaning |
| --- | --- |
| `IN_PROGRESS` | Authorized command remains active |
| `SUCCEEDED` | Confirmed selected target reached |
| `FAILED` | Executor rejected or failed, or confirmed pose unavailable |
| `STOPPED_EARLY` | Partial move or safe prefix ended before the target |
| `CANCELLED` | Cancellation reported by the controller |
| `DEFERRED` | Bounded local maneuver alternatives exhausted at the unchanged source |

The adapter preserves the original graph namespace, execution ID and directed
edge revision. It uses a monotonically increasing feedback sequence. It returns
the Stack's boolean acceptance result. After a confirmed off-grid stop,
Mapping/Graph Generation must republish and anchor the actual pose; the
confirmed node ID may be `None`. A new observation clears local exclusions
through the upstream Stack's `refresh_local_exclusions()` method.

The simulation data in [examples/interface_payloads.json](examples/interface_payloads.json)
shows a selected planner decision and its API objects serialized with their
actual dataclass fields. It is evidence of the Python contract; transport
serialization is a later integration agreement.

## 5. Safety and validation

See [MISSION_PLAN.md](MISSION_PLAN.md), [BLIND_AUDIT.md](BLIND_AUDIT.md),
[FLIGHT_POLICY.md](FLIGHT_POLICY.md), and
[qualification_summary.json](results/m4_geometry_integrated_autonomous/qualification_summary.json).
The code checks version and frame identity, unknown/occupied space, dynamic
prediction, body sweep, motion constraints, V5 pricing, and controller
authorization. It never converts a directed WALK ticket into an unauthorized
flight. Only bounded local maneuvering belongs to this component.
The latest software evidence uses incremental maps and observed graph updates;
physical capability and live control validation remain future work.
