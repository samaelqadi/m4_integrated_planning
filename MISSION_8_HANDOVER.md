# Mission 8 integration and handover

## Runtime entry point

Use m4_planning_core.generation.GraphGenerator for one fixed-frame mapping stream. It selects F by default, accepts profile="I" for the resource-efficient alternative, and accepts profile="A" for validation. The profile and seed are fixed for the life of the generator. The constructor requires the caller's approved MultimodalBuildConfig for the physical WALK, FLY, TAKEOFF and LAND limits. It supplies no hardware assumptions. Mission 7 profiles, validation and archived results are preserved. [Approved profiles](mission7_closure_package/final_profiles.json) · [Runtime entry point](m4_planning_core/generation.py)

## Mapping → Graph Generation

Mapping supplies a WorldModel and its nonnegative, strictly increasing integer map revision. WorldModel owns immutable copies of the input arrays. Ground arrays use [row, col] for occupancy and elevations in metres. Airspace uses [z, y, x] occupancy and an explicitly aligned frame. Supply actual observed free, occupied and unknown data under the existing enum encodings. Ground height is support elevation and provides no air clearance. An absent air layer yields a ground-only graph. If the air layer will be revealed later, initialize it as UNKNOWN with the same grid geometry that later snapshots will use.

Keep the same generator for the same map ID and fixed geometry. Create a new generator when switching maps, frames, geometries or profiles. ID scope is one graph instance. A consumer retaining IDs across an explicit reset must also track that reset.

~~~python
from m4_planning_core.generation import GraphGenerator

generator = GraphGenerator(map_id, approved_motion_config)
publication = generator.update(observed_world, map_revision=map_revision)
~~~

[World and raster contract](m4_planning_core/world.py) · [Aerial occupancy contract](m4_planning_core/airspace.py)

## Graph Generation → Cost

Pass the whole CostInput publication to Cost. All fields describe the same map and graph revision. The existing GraphSnapshot v1 format remains the geometric export. Call publication.to_graph() once per consumed revision to obtain the existing sparse DirectedGraph with nodes, edges, out_edges and in_edges. Incoming and outgoing indexes hold edge IDs. Each arc carries its direction, physical length, horizontal length, signed rise and slope. Cost can look up full pose (x, y, z, yaw, mode) in heading_revision.states[node_id]. Read heading_revision.edges[edge_id] for source ID, target ID and the validated Motion, including its primitive and signed turn.

The v1 graph carries both FORWARD and ROTATE under the existing WALK movement type. Heading-aware Cost must use the corresponding primitive and turn in heading_revision. A standalone v1 JSON export carries the shared geometric graph and omits yaw and turn. The in-process publication preserves both views without changing v1. Cost should never deduplicate by XYZ or infer bidirectional edges. Weights, endpoint-specific costs and planner behavior remain with their respective modules.

~~~python
sparse = publication.to_graph()
for edge_id in sparse.out_edges[node_id]:
    edge = sparse.edges[edge_id]
    _, _, primitive = publication.heading_revision.edges[edge_id]
    # Cost can read edge.length_m, edge.delta_z_m, primitive.movement and primitive.turn_rad.
~~~

[Graph and sparse indexes](m4_planning_core/graph.py) · [Snapshot v1](m4_planning_core/graph_snapshot.py)

## Updates, failures and sampling

Capture generator.current once when requesting a complete publication. It is None while an accepted newer revision is in progress or after that revision fails. A stale revision raises without invalidating the current publication. An accepted failed revision is consumed. Submit a higher revision for recovery. A prior publication held by a consumer remains immutable and retains its original revision. The consumer must compare its map revision with Mapping before using it as current. No-op inputs advance map revision and reuse the graph revision. Stable pose and edge IDs are carried through updates, and removed IDs are not reused within that instance.

SamplingReport records target and accepted physical poses, actual draws, resolved attempt budget, effective radius and shortfall. For flight the accepted count excludes staging pads. For ground it excludes heading multiplicity. A lattice report is None. Empty observed valid air gives zero PRM target and draws. Budget exhaustion reports the actual graph and missing samples. No fallback profile is invoked. The adaptive shape corrections and maximum 384 attempts remain in force. Use the existing Mission 7 scalability assessment to interpret shortfalls. [Scalability assessment](mission7_closure_package/SCALABILITY_ASSESSMENT.md)

## Verification and remaining integration

The tests exercise each profile against the approved fresh builder, progressive update and no-op revisions, stable publication, removed-air geometry failure and recovery, both sparse adjacency directions, graph export, absent air, and shortfall reporting. Use the saved regression command and output to reproduce the check. The affected regression suite passed 219 tests in 48.85 seconds. The new integration cases use development fixtures. No benchmark campaign ran. [Regression log](artifacts/mission_8/pytest.txt)

This repository supplies the standalone Mapping input and Cost output contracts. The team's live Mapping producer and Cost implementation are external, so the handoff is verified with in-process contract tests. The current transport needs no new format. Any separate-process heading transport or change to the approved schema requires coordination with the receiving module.
