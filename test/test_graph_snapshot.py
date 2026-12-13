"""Check fixed snapshots and JSON round-trip validation."""

from dataclasses import FrozenInstanceError
import json

import pytest

from m4_planning_core.graph import DirectedGraph, Edge, MovementType, Node, NodeMode
from m4_planning_core.graph_snapshot import GraphSnapshot


def test_snapshot_roundtrip_keeps_graph_and_metadata_fixed(tmp_path):
    start = Node(5, 1, 0, 0, NodeMode.WALK)
    end = Node(2, 1, 0, 2, NodeMode.FLY)
    isolated = Node(30, 0, 7, 0, NodeMode.WALK)
    edges = [
        Edge(9, 5, 2, MovementType.TAKEOFF, 2, horizontal_length_m=0, delta_z_m=2),
        Edge(7, 2, 5, MovementType.LAND, 2, delta_z_m=-2),
    ]
    graph = DirectedGraph.from_records([start, end, isolated], edges)
    settings = {"levels": [1, 2], "limits": {"step_m": 0.08}}
    snapshot = GraphSnapshot(graph, map_id="room", map_revision="terrain-4",
                             graph_revision=8, algorithm="test fixture", settings=settings)
    assert snapshot.to_graph() == graph
    graph.out_edges[5].clear()
    graph.nodes.clear()
    settings["levels"].append(3)
    snapshot.settings["limits"]["step_m"] = 1.0
    with pytest.raises(FrozenInstanceError):
        snapshot.graph_revision = 9

    path = tmp_path / "graph.json"
    snapshot.save(path)
    document = json.loads(path.read_bytes())
    assert document["schema_version"] == 1
    assert [record["id"] for record in document["nodes"]] == [2, 5, 30]
    assert [record["id"] for record in document["edges"]] == [7, 9]
    assert document["settings"] == {"levels": [1, 2], "limits": {"step_m": 0.08}}

    loaded = GraphSnapshot.load(path)
    assert loaded == snapshot
    assert loaded.to_graph() == DirectedGraph.from_records([start, end, isolated], edges)
    original_bytes = path.read_bytes()
    loaded.save(path)
    assert path.read_bytes() == original_bytes


def test_empty_snapshot_roundtrip(tmp_path):
    snapshot = GraphSnapshot(DirectedGraph(), graph_revision=0)
    path = tmp_path / "empty.json"
    snapshot.save(path)
    loaded = GraphSnapshot.load(path)
    assert loaded == snapshot
    assert loaded.to_graph() == DirectedGraph()
    assert loaded.map_revision is None
    assert loaded.settings == {}


@pytest.mark.parametrize("changes,error", [
    ({"schema_version": 2}, "unsupported snapshot"),
    ({"nodes": {}}, "v1 schema"),
    ({"nodes": [{"id": 1, "mode": "OTHER"}]}, "malformed"),
    ({"edges": [{"id": 1, "source_id": 2, "target_id": 3,
                 "movement_type": "WALK", "length_m": 1}]}, "existing nodes"),
    ({"graph_revision": None}, "graph_revision"),
    ({"settings": {"limit": float("nan")}}, "finite JSON"),
])
def test_load_rejects_invalid_snapshots(tmp_path, changes, error):
    path = tmp_path / "invalid.json"
    GraphSnapshot(DirectedGraph(), graph_revision=0).save(path)
    document = json.loads(path.read_bytes())
    path.write_text(json.dumps(document | changes), encoding="utf-8")
    with pytest.raises(ValueError, match=error):
        GraphSnapshot.load(path)


def test_load_rejects_duplicate_json_fields(tmp_path):
    path = tmp_path / "duplicate.json"
    path.write_text('{"schema_version": 1, "schema_version": 2}', encoding="utf-8")
    with pytest.raises(ValueError, match="duplicate snapshot JSON key"):
        GraphSnapshot.load(path)


def test_settings_require_string_object_keys():
    with pytest.raises(ValueError, match="keys must be strings"):
        GraphSnapshot(DirectedGraph(), graph_revision=1, settings={"nested": [{1: 2}]})


def test_snapshot_rejects_stale_adjacency():
    node = Node(1, 0, 0, 0, NodeMode.WALK)
    with pytest.raises(ValueError, match="out_edges"):
        GraphSnapshot(DirectedGraph(nodes={1: node}), graph_revision=1)
