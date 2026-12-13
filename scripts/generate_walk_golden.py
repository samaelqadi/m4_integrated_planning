"""Regenerate the Stage 0 references with the existing WALK builder."""

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

import numpy as np

from m4_planning_core.adapter import SyntheticMapAdapter
from m4_planning_core.room import load_room_config, make_room_mapping_output
from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkBuildConfig
from m4_planning_core.walk_graph_visualization import plot_walk_graph
from m4_planning_core.world import GridGeometry, Occupancy, WorldModel


ROOT = Path(__file__).resolve().parents[1]


def write_fixture(output_dir, name, world, limits, source, room=None):
    graph = DeterministicWalkBuilder(limits).build(world)
    records = {
        "fixture": name,
        "source": source,
        "room_config": asdict(room) if room is not None else None,
        "world": {
            "geometry": asdict(world.geometry),
            "elevation_m": world.elevation_m.tolist(),
            "occupancy": world.occupancy.tolist(),
        },
        "walk_graph": asdict(graph),
    }
    payload = (json.dumps(records, sort_keys=True, separators=(",", ":"),
                          allow_nan=False) + "\n").encode("utf-8")
    graph_path = output_dir / f"{name}.json"
    graph_path.write_bytes(payload)
    digest = hashlib.sha256(payload).hexdigest()

    figure = plot_walk_graph(world, graph, room)
    figure.savefig(output_dir / f"{name}.png", dpi=180, bbox_inches="tight")
    figure.clear()
    print(f"{name}: {len(graph.candidates)} candidates, {len(graph.nodes)} nodes, "
          f"{len(graph.edges)} edges, SHA-256 {digest}")
    return f"{digest}  {graph_path.name}\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "golden")
    output_dir = parser.parse_args().output_dir
    output_dir.mkdir(parents=True, exist_ok=True)
    checksums = []

    room = load_room_config(ROOT / "config" / "room.yaml")
    world = SyntheticMapAdapter().to_world(make_room_mapping_output(room))
    checksums.append(write_fixture(
        output_dir, "room", world, WalkBuildConfig(0.12, 0.03, 0.08, 2),
        "config/room.yaml + test/test_walk_graph.py::room_and_builder", room,
    ))

    world = WorldModel(GridGeometry(1, 3, 0.1), [[0.0, 0.15, 0.15]], [[0, 0, 0]])
    step_source = "test/test_walk_graph.py::test_step_limit_filters_motion_and_metric_delta_z_is_recorded"
    for name, step in (("step_strict", 0.08), ("step_permissive", 0.20)):
        checksums.append(write_fixture(
            output_dir, name, world, WalkBuildConfig(0, 1.0, step, 1), step_source,
        ))

    # The existing test checks states only. Capture the builder on the same inputs.
    support_source = "test/test_walk_graph.py::test_footprint_known_space_and_support_variation"
    grid = GridGeometry(3, 3, 0.1)
    limits = WalkBuildConfig(0.11, 0.05, 0.08, 1)
    for name, occupancy_code, height in (
        ("footprint_occupied", Occupancy.OCCUPIED, 0.0),
        ("footprint_unknown", Occupancy.UNKNOWN, 0.0),
        ("footprint_uneven", Occupancy.FREE, 0.1),
    ):
        elevation = np.zeros((3, 3))
        occupancy = np.zeros((3, 3), dtype=np.int8)
        elevation[1, 2] = height
        occupancy[1, 2] = occupancy_code
        world = WorldModel(grid, elevation, occupancy)
        checksums.append(write_fixture(output_dir, name, world, limits, support_source))

    (output_dir / "SHA256SUMS").write_text("".join(checksums), encoding="ascii")


if __name__ == "__main__":
    main()
