"""Compare conversion and legacy builder records against the Stage 0 fixtures."""

from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path

import pytest

from m4_planning_core.graph import MovementType, NodeMode, validate_graph
from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkBuildConfig
from m4_planning_core.walk_graph_conversion import from_walk_graph
from m4_planning_core.world import GridGeometry, WorldModel


GOLDEN_DIR = Path(__file__).resolve().parents[1] / "golden"


@pytest.mark.parametrize("fixture", [
    "room", "step_strict", "step_permissive",
    "footprint_occupied", "footprint_unknown", "footprint_uneven",
])
def test_conversion_preserves_each_stage_0_fixture(fixture):
    payload = (GOLDEN_DIR / f"{fixture}.json").read_bytes()
    checksums = {name: digest for digest, name in
                 (line.split() for line in (GOLDEN_DIR / "SHA256SUMS").read_text().splitlines())}
    assert sha256(payload).hexdigest() == checksums[f"{fixture}.json"]

    record = json.loads(payload)
    reference = record["walk_graph"]
    terrain = record["world"]
    world = WorldModel(GridGeometry(**terrain["geometry"]), terrain["elevation_m"],
                       terrain["occupancy"])
    builder = DeterministicWalkBuilder(WalkBuildConfig(**reference["config"]))
    walk_graph = builder.build(world)
    assert json.loads(json.dumps(asdict(walk_graph))) == reference
    legacy_nodes = {node.id: node for node in walk_graph.nodes}
    for edge in walk_graph.edges:
        assert builder.check_motion(world, legacy_nodes[edge.target_id], legacy_nodes[edge.source_id])

    graph = from_walk_graph(walk_graph)
    validate_graph(graph)
    assert list(graph.nodes) == [node["id"] for node in reference["nodes"]]
    for source in reference["nodes"]:
        node = graph.nodes[source["id"]]
        assert (node.x_m, node.y_m, node.z_m) == (source["x_m"], source["y_m"], source["z_m"])
        assert node.mode is NodeMode.WALK

    assert list(graph.edges) == list(range(2 * len(reference["edges"])))
    for index, source in enumerate(reference["edges"]):
        forward, reverse = graph.edges[2 * index], graph.edges[2 * index + 1]
        assert (forward.source_id, forward.target_id) == (source["source_id"], source["target_id"])
        assert (reverse.source_id, reverse.target_id) == (source["target_id"], source["source_id"])
        for edge, direction in ((forward, 1), (reverse, -1)):
            assert edge.movement_type is MovementType.WALK
            assert edge.length_m == source["length_m"]
            assert edge.horizontal_length_m == source["horizontal_length_m"]
            assert edge.delta_z_m == direction * source["delta_z_m"]
            assert edge.slope_rad == direction * source["slope_rad"]

    neighbours = {
        node_id: tuple(sorted(graph.edges[edge_id].target_id for edge_id in edge_ids))
        for node_id, edge_ids in graph.out_edges.items()
    }
    assert neighbours == walk_graph.adjacency()
