# Cost output schema

**Status** — Implemented Graph Generation interface, sent for Cost review before any interface changes.

## Publication

`GraphGenerator.update(world, map_revision=...)` returns one immutable `CostInput`. Cost receives the unweighted graph. Graph Generation validates feasible directed primitives and supplies their geometry. Cost owns weights.

| Field | Implemented type | Meaning |
|---|---|---|
| `snapshot` | `GraphSnapshot` | Shared graph v1 and revision metadata |
| `heading_revision` | `Revision` | Full poses and heading-aware primitive records keyed by the same IDs |
| `ground_sampling`, `flight_sampling` | `SamplingReport \| None` | Per-mode PRM diagnostics. A lattice has `None`. |

A sampling report has integer `target`, `accepted`, `attempts`, `attempt_budget`, float `radius_m` in metres, and the computed integer property `shortfall=max(0,target-accepted)`. Accepted counts native physical positions before heading expansion or staging. The reports belong to the in-process publication.

## GraphSnapshot v1

| Field | Implemented type and semantics |
|---|---|
| `schema_version` | JSON integer `1` |
| `map_id` | Caller-supplied nonempty string on the Mission 8 path |
| `map_revision`, `graph_revision` | Integers on the Mission 8 path. The general v1 class also accepts nonempty string revisions and a null map revision. |
| `algorithm` | String profile ID `F`, `I` or `A` on the Mission 8 path. The general v1 class permits null. |
| `settings` | JSON object. Mission 8 emits `frame_id` (string or null) and `seed` (nonnegative integer). |
| `nodes`, `edges` | In-memory tuples of records. JSON arrays sorted by integer ID. |

Node fields are `id: int`, `x_m: float`, `y_m: float`, `z_m: float`, `mode: NodeMode`. Coordinates are finite metres in the Mapping frame. WALK z is the supported base elevation. FLY z is the flight sphere center height. Mode values are `WALK` and `FLY`.

Edge fields are `id: int`, `source_id: int`, `target_id: int`, `movement_type: MovementType`, `length_m: float`, `horizontal_length_m: float | None`, `delta_z_m: float | None`, and `slope_rad: float | None`. The Mission 8 projection provides all four geometry fields. Lengths are metres, rise is target z minus source z, and slope is signed in radians (`atan2(delta_z_m, horizontal_length_m)`). The general v1 schema allows the three optional geometry features to be null or omitted on input.

`publication.to_graph()` reconstructs an independently owned `DirectedGraph` with `nodes: dict[int, Node]`, `edges: dict[int, Edge]`, `out_edges: dict[int, set[int]]` and `in_edges: dict[int, set[int]]`. Adjacency values are edge IDs. Isolated nodes have empty sets. Adjacency is derived from the edge list and is absent from the JSON. Each direction requires its own edge. [Graph records and validation](m4_planning_core/graph.py) · [v1 snapshot](m4_planning_core/graph_snapshot.py)

## Heading-aware Revision

`number: int` matches `snapshot.graph_revision`. `map_revision: int` matches `snapshot.map_revision`. `states: Mapping[int, Pose]` is keyed by node ID. A pose is `(x_m, y_m, z_m, yaw_rad, mode)`. FLY has canonical yaw zero for the sphere model. `edges: Mapping[int, tuple[int,int,Motion]]` is keyed by edge ID. Each value is `(source_id, target_id, motion)`. `Motion` contains `source` and `target` full poses, `movement` as a `HeadingMotion | MovementType`, and the numeric fields `length_m`, `horizontal_length_m`, `delta_z_m`, `slope_rad`, `turn_rad`. The last field is signed yaw change in radians, zero for forward, flight and transitions.

| Heading primitive | v1 movement type | Directed semantics |
|---|---|---|
| `FORWARD` | `WALK` | Validated movement between supported positions at the connection heading |
| `ROTATE` | `WALK` | Validated change of yaw at identical XYZ, with zero travel length |
| `FLY` | `FLY` | Validated swept-sphere straight motion |
| `TAKEOFF` | `TAKEOFF` | Validated WALK base to FLY staging center |
| `LAND` | `LAND` | Independently validated FLY staging center to WALK base |

For each outgoing edge ID, use the v1 record for adjacency and geometric features and `heading_revision.edges[edge_id][2]` for the primitive and turn. Use the same publication throughout a Cost evaluation. Distinct yaw states can have identical XYZ. Standalone v1 JSON omits yaw and primitive detail. Heading-aware consumption uses the paired in-process revision. [Heading records and publication](m4_planning_core/multimodal_heading.py) · [Cost projection](m4_planning_core/generation.py)

## Revisions and validity

Each accepted update publishes a **complete snapshot**. Incremental cache reuse, dependency invalidation and topology reconciliation happen internally. The consumer receives no graph deltas, removed-ID messages, map-layer references, semantic fields or weights. Compare map and graph revisions and use only the current publication for the current map. IDs persist while full poses and directed arcs survive. A removed ID is never reused within that generator instance. A no-op advances the map revision while preserving the graph revision. During an update or after a failed newer revision, `current` is `None`. New map identity, origin, dimensions, frame or profile requires an explicit generator reset. Discard IDs from the old instance.

## Example

This two-node rotation is a structurally valid v1 snapshot. Both nodes share XYZ and have distinct node IDs. The matching in-process revision gives yaw 0 and π/2, respectively. Its edge 9 points from 3 to 8, has primitive `ROTATE` and `turn_rad=1.5707963267948966`.

~~~json
{
  "schema_version": 1,
  "map_id": "floor-1",
  "map_revision": 12,
  "graph_revision": 4,
  "algorithm": "F",
  "settings": {"frame_id": "map", "seed": 7},
  "nodes": [
    {"id": 3, "x_m": 1.05, "y_m": 2.05, "z_m": 0.0, "mode": "WALK"},
    {"id": 8, "x_m": 1.05, "y_m": 2.05, "z_m": 0.0, "mode": "WALK"}
  ],
  "edges": [
    {"id": 9, "source_id": 3, "target_id": 8, "movement_type": "WALK",
     "length_m": 0.0, "horizontal_length_m": 0.0, "delta_z_m": 0.0, "slope_rad": 0.0}
  ]
}
~~~

~~~python
graph = publication.to_graph()
for edge_id in graph.out_edges[3]:
    edge = graph.edges[edge_id]
    motion = publication.heading_revision.edges[edge_id][2]
    source_pose = publication.heading_revision.states[edge.source_id]
    # The Cost model supplies its own weight for edge, motion and source_pose.
~~~
