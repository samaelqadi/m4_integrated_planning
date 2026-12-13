"""Check the directed representation and its invariants."""

from dataclasses import replace
from itertools import product

import pytest

from m4_planning_core.graph import (
    DirectedGraph, Edge, MovementType, Node, NodeMode, validate_graph,
)


WALK_A = Node(2, 0.0, 0.0, 0.0, NodeMode.WALK)
WALK_B = Node(5, 1.0, 0.0, 0.0, NodeMode.WALK)
WALK_EDGE = Edge(11, 2, 5, MovementType.WALK, 1.0)


def test_four_dictionaries_store_direction_and_isolated_nodes():
    isolated = replace(WALK_A, id=9)
    graph = DirectedGraph.from_records([WALK_A, WALK_B, isolated], [WALK_EDGE])
    assert graph.nodes == {2: WALK_A, 5: WALK_B, 9: isolated}
    assert graph.edges == {11: WALK_EDGE}
    assert graph.out_edges == {2: {11}, 5: set(), 9: set()}
    assert graph.in_edges == {2: set(), 5: {11}, 9: set()}
    validate_graph(graph)


def test_empty_graph():
    graph = DirectedGraph.from_records([], [])
    assert graph == DirectedGraph()
    validate_graph(graph)


EXPECTED_MODES = {
    MovementType.WALK: (NodeMode.WALK, NodeMode.WALK),
    MovementType.FLY: (NodeMode.FLY, NodeMode.FLY),
    MovementType.TAKEOFF: (NodeMode.WALK, NodeMode.FLY),
    MovementType.LAND: (NodeMode.FLY, NodeMode.WALK),
}


@pytest.mark.parametrize("movement,source_mode,target_mode",
                         list(product(MovementType, NodeMode, NodeMode)))
def test_movement_endpoint_modes(movement, source_mode, target_mode):
    source = replace(WALK_A, mode=source_mode)
    target = replace(WALK_B, mode=target_mode)
    edge = replace(WALK_EDGE, movement_type=movement, length_m=0.0)
    if (source_mode, target_mode) == EXPECTED_MODES[movement]:
        graph = DirectedGraph.from_records([source, target], [edge])
        assert graph.edges[11] == edge
    else:
        with pytest.raises(ValueError, match="endpoint modes"):
            DirectedGraph.from_records([source, target], [edge])


@pytest.mark.parametrize("nodes,edges,error", [
    ([WALK_A, WALK_A], [], "duplicate node ID"),
    ([WALK_A, WALK_B], [WALK_EDGE, WALK_EDGE], "duplicate edge ID"),
    ([WALK_A], [WALK_EDGE], "existing nodes"),
    ([replace(WALK_A, id=True)], [], "integer ID"),
    ([replace(WALK_A, x_m=float("nan"))], [], "coordinates must be finite"),
    ([WALK_A, WALK_B], [replace(WALK_EDGE, length_m=-1)], "nonnegative"),
    ([WALK_A, WALK_B], [replace(WALK_EDGE, length_m=float("inf"))], "finite"),
    ([WALK_A, WALK_B], [replace(WALK_EDGE, slope_rad=float("nan"))], "slope_rad"),
])
def test_invalid_records(nodes, edges, error):
    with pytest.raises(ValueError, match=error):
        DirectedGraph.from_records(nodes, edges)


@pytest.mark.parametrize("field,key,value,error", [
    ("nodes", 3, WALK_A, "node key"),
    ("edges", 12, WALK_EDGE, "edge key"),
    ("out_edges", 5, {11}, "out_edges"),
    ("in_edges", 2, {99}, "in_edges"),
    ("in_edges", 9, set(), "in_edges"),
])
def test_validate_rejects_inconsistent_graph_indexes(field, key, value, error):
    graph = DirectedGraph.from_records([WALK_A, WALK_B], [WALK_EDGE])
    getattr(graph, field)[key] = value
    with pytest.raises(ValueError, match=error):
        validate_graph(graph)


def test_validate_requires_adjacency_keys_for_nodes_with_no_edges():
    graph = DirectedGraph.from_records([WALK_A], [])
    del graph.in_edges[WALK_A.id]
    with pytest.raises(ValueError, match="in_edges"):
        validate_graph(graph)
