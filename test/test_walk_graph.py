"""Test the active deterministic WALK builder and its graph visualization."""

from pathlib import Path

import numpy as np
import pytest

from m4_planning_core.adapter import SyntheticMapAdapter
from m4_planning_core.room import load_room_config, make_room_mapping_output
from m4_planning_core.walk_graph import (
    DeterministicWalkBuilder, WalkBuildConfig,
)
from m4_planning_core.walk_graph_visualization import plot_walk_graph
from m4_planning_core.world import GridGeometry, Occupancy, WorldModel


CONFIG_PATH = Path(__file__).resolve().parents[1] / 'config' / 'room.yaml'


def room_and_builder():
    """Use explicit synthetic robot limits with the existing room pipeline."""
    room = load_room_config(CONFIG_PATH)
    world = SyntheticMapAdapter().to_world(make_room_mapping_output(room))
    limits = WalkBuildConfig(0.12, 0.03, 0.08, 2)
    return room, world, DeterministicWalkBuilder(limits)


@pytest.mark.parametrize('values', [
    (-0.1, 0, 0, 1), (0, -0.1, 0, 1), (0, 0, -0.1, 1),
    (np.nan, 0, 0, 1), (0, np.inf, 0, 1), (0, 0, 0, 0),
    (0, 0, 0, True),
])
def test_robot_limits_must_be_explicit_and_valid(values):
    """Reject physically meaningless or missing builder parameters."""
    with pytest.raises(ValueError):
        WalkBuildConfig(*values)


def test_candidate_filter_precedes_node_creation_and_is_repeatable():
    """Every selected position is evaluated before a stable node ID appears."""
    _, world, builder = room_and_builder()
    first = builder.build(world)
    second = builder.build(world)
    assert first == second
    assert len(first.candidates) == 625
    assert len(first.nodes) < len(first.candidates)
    assert len({node.id for node in first.nodes}) == len(first.nodes)
    assert all(node.mode == 'WALK' for node in first.nodes)
    assert all(candidate.check.valid for candidate in first.candidates
               if any(node.row == candidate.row and node.col == candidate.col
                      for node in first.nodes))
    assert all(world.occupancy[node.row, node.col] == Occupancy.FREE
               for node in first.nodes)
    assert all(np.isfinite(node.z_m) for node in first.nodes)
    assert all(world.occupancy[node.row, node.col] != Occupancy.OCCUPIED
               for node in first.nodes)


def test_footprint_known_space_and_support_variation():
    """A free centre can still be invalid when its footprint is unsafe."""
    geometry = GridGeometry(3, 3, 0.1)
    elevation = np.zeros((3, 3))
    occupancy = np.zeros((3, 3), dtype=np.int8)
    occupancy[1, 2] = Occupancy.OCCUPIED
    world = WorldModel(geometry, elevation, occupancy)
    builder = DeterministicWalkBuilder(WalkBuildConfig(0.11, 0.05, 0.08, 1))
    assert builder.check_state(world, 0.15, 0.15).reason == 'footprint_not_free'
    occupancy[1, 2] = Occupancy.UNKNOWN
    unknown_world = WorldModel(geometry, elevation, occupancy)
    assert not builder.check_state(unknown_world, 0.15, 0.15).valid
    occupancy[1, 2] = Occupancy.FREE
    elevation[1, 2] = 0.1
    uneven_world = WorldModel(geometry, elevation, occupancy)
    assert builder.check_state(uneven_world, 0.15, 0.15).reason == 'uneven_support'
    assert builder.check_state(uneven_world, 0.05, 0.05).reason == 'footprint_outside_map'


def test_wall_blocks_edges_except_through_known_doorway():
    """Accept a doorway connection and reject full-wall crossings."""
    room, world, builder = room_and_builder()
    graph = builder.build(world)
    by_id = {node.id: node for node in graph.nodes}
    crossing = []
    for edge in graph.edges:
        source, target = by_id[edge.source_id], by_id[edge.target_id]
        assert builder.check_motion(world, source, target)
        assert edge.length_m == pytest.approx(
            np.linalg.norm([target.x_m - source.x_m,
                            target.y_m - source.y_m,
                            target.z_m - source.z_m]))
        assert edge.horizontal_length_m > 0
        assert edge.mode == 'WALK'
        if min(source.x_m, target.x_m) <= 2.5 <= max(source.x_m, target.x_m):
            fraction = (2.5 - source.x_m) / (target.x_m - source.x_m)
            y_at_wall = source.y_m + fraction * (target.y_m - source.y_m)
            crossing.append(y_at_wall)
            assert room.doorway_y_min_m < y_at_wall < room.doorway_y_max_m
    assert crossing
    assert graph.adjacency()


def test_step_limit_filters_motion_and_metric_delta_z_is_recorded():
    """Different known heights need a feasible motion before an edge exists."""
    world = WorldModel(GridGeometry(1, 3, 0.1), [[0.0, 0.15, 0.15]],
                       [[0, 0, 0]])
    strict = DeterministicWalkBuilder(WalkBuildConfig(0, 1.0, 0.08, 1))
    strict_graph = strict.build(world)
    assert len(strict_graph.nodes) == 3
    assert [(e.source_id, e.target_id) for e in strict_graph.edges] == [(1, 2)]
    permissive = DeterministicWalkBuilder(WalkBuildConfig(0, 1.0, 0.20, 1))
    graph = permissive.build(world)
    edge = next(e for e in graph.edges if e.source_id == 0)
    assert edge.delta_z_m == pytest.approx(0.15)
    assert edge.horizontal_length_m == pytest.approx(0.1)
    assert edge.length_m == pytest.approx(np.hypot(0.1, 0.15))
    assert edge.slope_rad == pytest.approx(np.arctan2(0.15, 0.1))


def test_graph_plot_renders_without_a_gui(tmp_path):
    """Render the actual graph rather than the older demonstration graph."""
    room, world, builder = room_and_builder()
    figure = plot_walk_graph(world, builder.build(world), room)
    output = tmp_path / 'walk_graph.png'
    figure.savefig(output)
    assert output.read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
