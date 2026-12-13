"""Targeted checks for the isolated educational graph-sampling demo."""

from pathlib import Path

import numpy as np

from m4_planning_core.adapter import SyntheticMapAdapter
from m4_planning_core.demo_graph_sampling import (
    component_sizes, demo_edge_valid, demo_state_valid, deterministic_lattice,
    run_demo, sampled_roadmap,
)
from m4_planning_core.room import load_room_config, make_room_mapping_output


CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'room.yaml'


def room_world():
    """Reuse the active room/adapter pipeline rather than making another map."""
    config = load_room_config(CONFIG)
    return SyntheticMapAdapter().to_world(make_room_mapping_output(config))


def test_deterministic_generation_repeats_exactly():
    world = room_world()
    first = deterministic_lattice(world, 0.2)
    second = deterministic_lattice(world, 0.2)
    np.testing.assert_array_equal(first.candidates_xy, second.candidates_xy)
    np.testing.assert_array_equal(first.accepted_xy, second.accepted_xy)
    assert first.edges == second.edges
    assert first.attempted == 625
    assert len(first.rejected_xy) > 0


def test_seeded_sampling_repeats_and_another_seed_changes_positions():
    world = room_world()
    first = sampled_roadmap(world, 70, 0.55, 7)
    repeat = sampled_roadmap(world, 70, 0.55, 7)
    different = sampled_roadmap(world, 70, 0.55, 8)
    np.testing.assert_array_equal(first.candidates_xy, repeat.candidates_xy)
    assert first.edges == repeat.edges
    assert not np.array_equal(first.candidates_xy, different.candidates_xy)


def test_invalid_positions_and_wall_crossings_are_not_edges():
    world = room_world()
    assert not demo_state_valid(world, 2.5, 1.5)  # inside wall
    assert demo_state_valid(world, 2.5, 2.5)      # doorway
    assert not demo_edge_valid(world, np.array([2.25, 1.5]), np.array([2.75, 1.5]))
    assert demo_edge_valid(world, np.array([2.25, 2.5]), np.array([2.75, 2.5]))
    for graph in (deterministic_lattice(world), sampled_roadmap(world, 220, 0.55, 7)):
        assert all(demo_state_valid(world, *xy) for xy in graph.accepted_xy)
        assert all(demo_edge_valid(world, graph.accepted_xy[a], graph.accepted_xy[b])
                   for a, b in graph.edges)


def test_prm_radius_and_nested_sample_levels():
    world = room_world()
    low = sampled_roadmap(world, 35, 0.55, 7)
    high = sampled_roadmap(world, 220, 0.55, 7)
    np.testing.assert_array_equal(low.candidates_xy, high.candidates_xy[:35])
    np.testing.assert_array_equal(low.accepted_xy,
                                  high.accepted_xy[:len(low.accepted_xy)])
    assert high.attempted > low.attempted
    assert len(high.accepted_xy) > len(low.accepted_xy)
    assert all(np.linalg.norm(high.accepted_xy[a] - high.accepted_xy[b]) <= 0.55 + 1e-12
               for a, b in high.edges)
    assert len(component_sizes(low)) > len(component_sizes(high))


def test_one_command_creates_the_three_outputs(tmp_path):
    paths = run_demo(CONFIG, seed=7, output_dir=tmp_path)
    for path in paths[:2]:
        assert path.read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
    report = paths[2].read_text(encoding='utf-8')
    assert 'WALK-layer comparison' in report
    assert 'N_attempted' in report
    assert 'not a benchmark' in report
