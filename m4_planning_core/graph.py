"""Shared sparse directed graph and structural validation."""

from collections.abc import Iterable
from dataclasses import dataclass, field
from enum import StrEnum
import math


class NodeMode(StrEnum):
    WALK = "WALK"
    FLY = "FLY"


class MovementType(StrEnum):
    WALK = "WALK"
    FLY = "FLY"
    TAKEOFF = "TAKEOFF"
    LAND = "LAND"


@dataclass(frozen=True)
class Node:
    id: int
    x_m: float
    y_m: float
    z_m: float
    mode: NodeMode


@dataclass(frozen=True)
class Edge:
    id: int
    source_id: int
    target_id: int
    movement_type: MovementType
    length_m: float
    horizontal_length_m: float | None = None
    delta_z_m: float | None = None
    slope_rad: float | None = None


@dataclass
class DirectedGraph:
    nodes: dict[int, Node] = field(default_factory=dict)
    edges: dict[int, Edge] = field(default_factory=dict)
    out_edges: dict[int, set[int]] = field(default_factory=dict)
    in_edges: dict[int, set[int]] = field(default_factory=dict)

    @classmethod
    def from_records(cls, nodes: Iterable[Node], edges: Iterable[Edge]) -> "DirectedGraph":
        """Index records and derive both adjacency dictionaries."""
        nodes_by_id = {}
        for node in nodes:
            if not isinstance(node, Node) or type(node.id) is not int:
                raise ValueError("expected a Node with an integer ID")
            if node.id in nodes_by_id:
                raise ValueError(f"duplicate node ID {node.id}")
            nodes_by_id[node.id] = node

        edges_by_id = {}
        for edge in edges:
            if not isinstance(edge, Edge) or type(edge.id) is not int:
                raise ValueError("expected an Edge with an integer ID")
            if edge.id in edges_by_id:
                raise ValueError(f"duplicate edge ID {edge.id}")
            edges_by_id[edge.id] = edge

        outgoing, incoming = _validated_adjacency(nodes_by_id, edges_by_id)
        return cls(nodes_by_id, edges_by_id, outgoing, incoming)


_ENDPOINT_MODES = {
    MovementType.WALK: (NodeMode.WALK, NodeMode.WALK),
    MovementType.FLY: (NodeMode.FLY, NodeMode.FLY),
    MovementType.TAKEOFF: (NodeMode.WALK, NodeMode.FLY),
    MovementType.LAND: (NodeMode.FLY, NodeMode.WALK),
}


def _finite_number(value: object) -> bool:
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _validated_adjacency(
    nodes: dict[int, Node], edges: dict[int, Edge],
) -> tuple[dict[int, set[int]], dict[int, set[int]]]:
    outgoing = {node_id: set() for node_id in nodes}
    incoming = {node_id: set() for node_id in nodes}
    for node_id, node in nodes.items():
        if (not isinstance(node, Node) or type(node_id) is not int
                or type(node.id) is not int or node.id != node_id):
            raise ValueError(f"node key {node_id!r} must match an integer node ID")
        if not isinstance(node.mode, NodeMode):
            raise ValueError(f"node {node_id} has an invalid mode")
        if not all(_finite_number(value) for value in (node.x_m, node.y_m, node.z_m)):
            raise ValueError(f"node {node_id} coordinates must be finite")

    for edge_id, edge in edges.items():
        if (not isinstance(edge, Edge) or type(edge_id) is not int
                or type(edge.id) is not int or edge.id != edge_id):
            raise ValueError(f"edge key {edge_id!r} must match an integer edge ID")
        if (type(edge.source_id) is not int or type(edge.target_id) is not int
                or edge.source_id not in nodes or edge.target_id not in nodes):
            raise ValueError(f"edge {edge_id} must reference existing nodes by integer ID")
        modes = (nodes[edge.source_id].mode, nodes[edge.target_id].mode)
        if (not isinstance(edge.movement_type, MovementType)
                or _ENDPOINT_MODES[edge.movement_type] != modes):
            raise ValueError(f"edge {edge_id} movement type does not match its endpoint modes")
        if not _finite_number(edge.length_m) or edge.length_m < 0:
            raise ValueError(f"edge {edge_id} length must be finite and nonnegative")
        for feature in ("horizontal_length_m", "delta_z_m", "slope_rad"):
            value = getattr(edge, feature)
            if value is not None and not _finite_number(value):
                raise ValueError(f"edge {edge_id} has a nonfinite {feature}")
        if edge.horizontal_length_m is not None and edge.horizontal_length_m < 0:
            raise ValueError(f"edge {edge_id} horizontal length must be nonnegative")

        outgoing[edge.source_id].add(edge_id)
        incoming[edge.target_id].add(edge_id)
    return outgoing, incoming


def validate_graph(graph: DirectedGraph) -> None:
    """Raise ValueError when records or either adjacency index are inconsistent."""
    if not all(isinstance(index, dict) for index in
               (graph.nodes, graph.edges, graph.out_edges, graph.in_edges)):
        raise ValueError("a directed graph requires four dictionaries")
    outgoing, incoming = _validated_adjacency(graph.nodes, graph.edges)
    for name, actual, expected in (("out_edges", graph.out_edges, outgoing),
                                   ("in_edges", graph.in_edges, incoming)):
        if (not all(type(node_id) is int and isinstance(edge_ids, set)
                    and all(type(edge_id) is int for edge_id in edge_ids)
                    for node_id, edge_ids in actual.items())
                or actual != expected):
            raise ValueError(f"{name} must contain the exact edge ID set for each node")
