# Stage 1 shared graph and map contracts

## Directed graph

`m4_planning_core.graph` defines immutable `Node` and `Edge` records:

- A node has an integer `id`, coordinates `x_m`, `y_m` and `z_m` in metres, and a `NodeMode` of `WALK` or `FLY`.
- An edge has an integer `id`, `source_id`, `target_id`, a `MovementType` and physical `length_m`. Optional geometric features are `horizontal_length_m`, signed `delta_z_m` and signed `slope_rad`.

| Movement | Source mode | Target mode |
| --- | --- | --- |
| WALK | WALK | WALK |
| FLY | FLY | FLY |
| TAKEOFF | WALK | FLY |
| LAND | FLY | WALK |

```python
nodes: dict[int, Node]
edges: dict[int, Edge]
out_edges: dict[int, set[int]]
in_edges: dict[int, set[int]]
```

`DirectedGraph.from_records(nodes, edges)` builds all four dictionaries. For a given node ID, `out_edges` contains edge IDs whose source is that node and `in_edges` contains edge IDs whose target is that node. Isolated nodes have empty sets in both indexes. An empty graph has four empty dictionaries.

`validate_graph(graph)` checks integer IDs, matching record keys, endpoint references and modes, finite coordinates and edge features, finite nonnegative lengths, and exact adjacency. It checks structure only. Physical feasibility belongs to the graph generator. A direction exists only when its edge record is present.

## Converting the Stage 0 WALK graph

`m4_planning_core.walk_graph_conversion.from_walk_graph(walk_graph)` keeps the accepted node IDs, coordinates and metric connection lengths. Each legacy edge at index `i` becomes a forward WALK edge with ID `2 * i` and a reverse WALK edge with ID `2 * i + 1`. Horizontal length is the same in both directions. Signed elevation change and slope reverse sign.

This assumes legacy WALK connections are bidirectional, as represented by the Stage 0 graph and its sampled footprint and absolute height-step checks. The conversion does no new motion checking. Regression tests rebuild all six golden graphs in memory, compare the legacy records, check the reverse motions, and check the converted records and neighbors. Any future direction-specific feasibility rules must supply their own directed edges. Candidate rejections and lattice row/column bookkeeping stay in the legacy graph.

## Map capabilities

`capabilities_for(world)` in `m4_planning_core.capabilities` reports evidence supplied by the existing `WorldModel`.

| Flag | Meaning for the current world |
| --- | --- |
| `ground_occupancy` | At least one cell has a free or occupied ground classification. An unknown cell stays unknown. |
| `terrain_elevation` | At least one finite elevation observation exists. Local slope and step checks need sufficient suitable elevation at the positions being checked. |
| `fly_clearance` | Known-free 3D evidence can support flight clearance checks. This flag is always false for the current 2.5D model. |

The flags describe the available data across the map. Individual states and motions still need local evidence and robot-specific validation. Other map providers can report capabilities based on their own data when those providers are implemented.

The future map contract needs a map ID and revision, coordinate frame, grid or voxel resolution, origin and orientation, units, and explicit free, occupied and unknown encodings. It also needs the meaning of each layer, such as the surface measured by elevation and the volume covered by known-free 3D observations.

## GraphSnapshot v1

`m4_planning_core.graph_snapshot.GraphSnapshot` captures the validated graph and caller-supplied metadata. The records and metadata are fixed after capture. `settings` returns a copy, and `to_graph()` reconstructs an independent mutable graph with both adjacency indexes.

The UTF-8 JSON file stores `schema_version`, `map_id`, `map_revision`, `graph_revision`, `algorithm`, `settings`, `nodes` and `edges`. Node and edge arrays are ordered by ID. The edge endpoints are enough to reconstruct adjacency. Coordinates and lengths are in metres, slope is in radians, and modes and movement types use their uppercase string values. Optional geometric features may be null or omitted when reading. Map ID, map revision and algorithm can be null when unknown. A graph revision is required. Revisions are nonnegative integers or nonempty strings. Settings is a JSON object with string keys and finite numeric values.

```python
from m4_planning_core.graph_snapshot import GraphSnapshot
from m4_planning_core.walk_graph_conversion import from_walk_graph

# walk_graph is the result of the existing DeterministicWalkBuilder.
graph = from_walk_graph(walk_graph)
snapshot = GraphSnapshot(graph, graph_revision=1, algorithm="deterministic_walk")
snapshot.save("walk.json")
assert GraphSnapshot.load("walk.json").to_graph() == graph
```

Stage 1 adds the shared graph, WALK conversion, map capability reporting and portable export. New multimodal generators, FLY and transition validity, physical costs, incremental map updates and path search remain future work. Final hardware limits and the mapping team's output format remain open.
