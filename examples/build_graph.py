"""Build a graph for a small synthetic room with I (main), A (validation) or F (alternative).

    PYTHONPATH=. python examples/build_graph.py        # main profile
    PYTHONPATH=. python examples/build_graph.py A

The terrain and height limits below are the ones used when the settings were tested.
The room is made up; a real map comes from Mapping in the same WorldModel format.
"""
from pathlib import Path
import sys

import numpy as np

from m4_planning_core.airspace import Airspace, VoxelGeometry, VoxelOccupancy
from m4_planning_core.robot_geometry import build_robot_config, load_robot_geometry
from m4_planning_core.tuned_profiles import load_profiles, tuned_generator
from m4_planning_core.world import GridGeometry, Occupancy, WorldModel

ROOT = Path(__file__).resolve().parents[1]
SETTINGS = ROOT / "config/profiles/real_scale.yaml"


def robot_config():
    robot = load_robot_geometry(ROOT / load_profiles(SETTINGS)["robot"])
    return build_robot_config(robot, max_support_variation_m=.03, max_step_height_m=.08,
                              staging_height_m=.875, overhead_policy="known_free")


def room(length_m=5.0, width_m=4.0, height_m=2.5, cell_m=.05, voxel_m=.1):
    """Flat floor, outer walls and one pillar; everything else is known to be free."""
    rows, cols = round(width_m / cell_m), round(length_m / cell_m)
    ground = np.full((rows, cols), Occupancy.FREE)
    solid = np.zeros((rows, cols), bool)
    solid[[0, -1], :] = solid[:, [0, -1]] = True
    solid[rows // 2 - 6:rows // 2 + 6, cols // 2 - 6:cols // 2 + 6] = True
    ground[solid] = Occupancy.OCCUPIED

    scale = round(voxel_m / cell_m)
    air = np.full((round(height_m / voxel_m), rows // scale, cols // scale), VoxelOccupancy.FREE)
    air[:, solid[::scale, ::scale]] = VoxelOccupancy.OCCUPIED
    airspace = Airspace(VoxelGeometry(air.shape, voxel_m, (0., 0., 0.), "map"), air)
    return WorldModel(GridGeometry(rows, cols, cell_m), np.zeros((rows, cols)), ground,
                      frame_id="map", airspace=airspace)


def main(profile=None):
    generator = tuned_generator("example", robot_config(), SETTINGS, profile=profile)
    graph = generator.update(room(), map_revision=1).to_graph()
    print("profile", profile or load_profiles(SETTINGS)["main"],
          "| nodes", len(graph.nodes), "| edges", len(graph.edges))
    return graph


if __name__ == "__main__":
    main(*sys.argv[1:2])
