# Interface boundaries

## Flow

```mermaid
flowchart LR
  MP[Mapping and Perception] --> GG[Graph Generation]
  MP --> LP[Local Planner]
  LO[Localization] --> GG
  LO --> LP
  GG --> V5[V5 Cost Function]
  V5 --> WG[Weighted Graph]
  WG --> GP[Global Planner]
  GP --> ST[Integrated Stack ticket]
  ST --> LP
  MC[Motion Control provider] --> LP
  LP --> MC
  MC --> ST
  LP -->|bounded alternatives exhausted| ST
```

The Global Planner consumes the weighted directed graph exposed by the Stack. The Local Planner does not construct that graph, price movement, choose exploration destinations, define capabilities or command motors.

## Actual Global Planner movement output

The v2 Stack wraps the Global Planner result in a `MOVE` status and ordered
movement references:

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

The Stack binds the pending command to the first movement reference. The Local
Planner resolves that one reference through the Stack and gets its directed
source/target poses, movement type, frame, and revision. It cannot authorize or
execute later references from the ordered route. The exact source evidence is
in `results/integrated_stack_v2_current/INTEGRATION_CONTRACT_AUDIT_2026-12-23.md`.

## Local Planner input

| Field | Type and unit | Source and check |
|---|---|---|
| `GlobalEdgeTicket.graph_id`, `frame_id` | strings | Exact Stack graph and fixed map frame. |
| graph, map and edge revisions | nonnegative integers | Must identify the active Stack publication and selected directed edge. |
| execution ID and edge ID | nonnegative integers | Preserved from the Global Planner command through feedback. |
| source and destination | `Pose`, metres and radians | `Mode.WALK` or `Mode.FLY`; source must equal the confirmed localization pose. |
| movement | enum | `FORWARD`, `FLY`, `TAKEOFF`, `LAND`, or `ROTATE`; never infer reverse connectivity. |
| `ObservationEvidence` | metric boxes and dynamic tracks | Named frame, observation tick, map/obstacle/localization revisions, sensor origin/range/FOV, localization sigma, obstacle uncertainty, stale flag. Unknown regions remain blocked. |
| capabilities | immutable provider snapshot | Speeds in m/s, accelerations in m/s², yaw rate in rad/s, slope in rad, footprint radius in m, mode/movement support, stop/rotate/hover/reverse flags and authorized directed transition IDs. The Local Planner consumes these values; it cannot grant flight capability or authorization. |

The adapters reject stale or foreign revisions, mismatched frames, unsupported movement, missing mode, unauthorized transition IDs and source poses that do not match localization.

## Strict flight policy

Flight may be selected only when crawling is infeasible, or when an authorized
flight route has a lower total V5 cost than a feasible crawling route,
including takeoff and landing. Global route choice and authorization remain
upstream. The Local Planner handles only the authorized first movement ticket
and never changes a WALK ticket into FLY. Required standalone and integrated
cases are defined in `FLIGHT_POLICY.md`.

## Local Planner output

The output is one of:

- `EXECUTE`: a complete candidate trajectory and per attempt authorization token from Motion Control.
- `WAIT_FOR_EVIDENCE`: evidence is stale or, if enabled, a stationary observation interval has been explicitly authorized by the optional controller hold provider.
- `GLOBAL_REPLAN`: the original movement is unsafe, no bounded local candidate is safe, a directed transition is unauthorized, or a required provider operation failed.

For a safe candidate rejected by Motion Control during authorization, the Local
Planner tries the remaining safe candidates in ascending V5 quote order. The
adaptive method advances to another strategy after the current strategy is
exhausted. It requests global replanning only after those local attempts are
exhausted or a required provider is unavailable.

Every trajectory carries the original Global Planner ticket. Each submission receives a separate Local Planner attempt ID. The authorization binds the trajectory digest, confirmed pose digest, graph/map/obstacle/localization revisions and provider capability revision.

Dimension-aware capabilities can carry a `RobotGeometry` with a named pose
reference and separate body envelopes for WALK, FLY and directed transitions.
The supplied endpoint drawings determine the two configuration sizes. Each
transition requires its own supplied bound. The simulation uses a WALK support
reference and a FLY center reference, with explicitly synthetic transformation
bounds. The controller must supply the corresponding calibrated pose and
orientation model for real motion.

The optional `StationaryHoldProvider.authorize_hold` is evaluated only for a
confirmed stationary pose with supplied stoppability (and hover capability
in flight). The simulation caller advances the observation clock over the
authorized interval and audits the entire stationary interval. The real
controller contract must specify hold execution, cancellation and confirmed
state before that option can be enabled on hardware.

In the serialized Stack simulation, an authorized local observation wait
preserves the pending Global Planner command and confirmed source node.
Before retrying, the adapter resolves the original edge reference again
against the active graph and command. The retry uses the new obstacle
observation on the original ticket. The simulation permits at most four
such waits per ticket and sends `DEFERRED` if it exhausts local recovery.

## Provisional Local Planner to Motion Control request

The simulation contract carries the original ticket and a unique attempt ID.
Pose coordinates are metres and yaw is radians in the ticket frame. Each
segment has a movement type and duration; duration semantics remain provisional
until the Motion Control owner approves a physical contract.

```json
{
  "ticket": {"graph_id": "mission-1", "frame_id": "map",
              "execution_id": 42, "edge_id": 91, "edge_revision": 3},
  "attempt_id": 77,
  "trajectory": {
    "poses": [
      {"x_m": 1.0, "y_m": 2.0, "z_m": 0.0, "yaw_rad": 0.0,
       "mode": "WALK"},
      {"x_m": 1.5, "y_m": 2.2, "z_m": 0.0, "yaw_rad": 0.38,
       "mode": "WALK"}
    ],
    "segment_movement_types": ["FORWARD"],
    "segment_durations_s": [0.5]
  },
  "authorization": {"accepted": true, "token": "provider-issued token",
                    "binding": "trajectory/pose and revision digests"}
}
```

Motion Control must report a matching attempt ID, acceptance or rejection,
progress, interruption/execution outcome, feedback sequence, and confirmed
pose. Partial executed pose prefixes are validated segment by segment. Unknown
or stale outcomes are reconciled before retry; an old authorization is
invalidated after capability revision changes.

## Execution and feedback

Motion Control returns progress, a confirmed pose and an outcome. The campaign independently checks every executed segment, including partial and interrupted movement. A stale, duplicate or unknown outcome is reconciled before a replacement attempt. Capability revision changes invalidate an old authorization.

The bundled v2 Stack accepts `DEFERRED` as a temporary local exclusion. When
bounded local alternatives fail, the adapter reports `DEFERRED` at the
unchanged confirmed source; the Global Planner can then choose another edge.
After each accepted newer map observation, the adapter calls
`refresh_local_exclusions()`, even when Graph Generation keeps the same graph
revision. This allows a formerly blocked edge to be considered again using the
new evidence. Actual executor failure remains `FAILED`; it is not rewritten as
a local refusal.

A trajectory ending at the selected graph target is reported as `SUCCEEDED`.
A safe local prefix or sensing turn that ends before the target is
`STOPPED_EARLY` with no fabricated node ID; Mapping republishes and the Stack
can anchor the confirmed off-grid pose before global planning resumes.

## V5 quote boundary

`IntegratedV5QuoteAdapter` translates each local trajectory segment into the same node and edge records accepted by `integration.m4_costfunction.CostFunction`. The returned V5 weights rank safe candidates. Local Planner code does not contain V5 coefficients or reproduce its equations. The adapter coefficient is an input to the unchanged source and is swept for sensitivity only.

## Integrated Stack adapter

`StackLocalPlannerAdapter.next()` calls the actual Stack `next()` and
`resolve()` methods, preserves all route references, converts the first
selected directed movement into a `GlobalEdgeTicket`, and calls the Local
Planner. Its feedback method sends the same Stack execution ID and edge
revision to the actual Stack. Its observation refresh clears temporary local
exclusions after a newly accepted map revision. The Global Planner sees no
Local Planner candidate list or local cost calculation.
