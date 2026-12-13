"""Convert the Stage 0 WALK graph to the shared directed representation."""

from collections.abc import Iterator
from dataclasses import replace

from .graph import DirectedGraph, Edge, MovementType, Node, NodeMode
from .walk_graph import WalkGraph


def from_walk_graph(walk_graph: WalkGraph) -> DirectedGraph:
    """Preserve each connection in both directions under the legacy WALK rules."""
    nodes = (Node(int(node.id), float(node.x_m), float(node.y_m), float(node.z_m),
                  NodeMode.WALK)
             for node in walk_graph.nodes)

    def directed_edges() -> Iterator[Edge]:
        for index, original in enumerate(walk_graph.edges):
            forward = Edge(
                id=2 * index,
                source_id=int(original.source_id),
                target_id=int(original.target_id),
                movement_type=MovementType.WALK,
                length_m=original.length_m,
                horizontal_length_m=original.horizontal_length_m,
                delta_z_m=original.delta_z_m,
                slope_rad=original.slope_rad,
            )
            yield forward
            yield replace(forward, id=forward.id + 1,
                          source_id=forward.target_id, target_id=forward.source_id,
                          delta_z_m=-original.delta_z_m, slope_rad=-original.slope_rad)

    return DirectedGraph.from_records(nodes, directed_edges())
