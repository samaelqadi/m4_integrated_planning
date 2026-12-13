"""Independent WALK support checks and integration with each graph builder."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from m4_planning_core import prm
from m4_planning_core.analytic_geometry import Box, segment_box_distance
from m4_planning_core.multimodal import build_multimodal_graph
from m4_planning_core.room import load_room_config
from m4_planning_core.stage5_fixtures import make_prm_scenarios, prm_config
from m4_planning_core.walk_graph import WalkBuildConfig
from m4_planning_core.world import GridGeometry, WorldModel
from scripts.audit_stage6_support import CASES, EXTRA_CASES, TRANSLATIONS, audit_case, audit_gradual


@pytest.mark.parametrize("origin", TRANSLATIONS)
@pytest.mark.parametrize("reverse", [False, True], ids=["forward", "reverse"])
@pytest.mark.parametrize("case", CASES + EXTRA_CASES, ids=lambda case: case.name)
def test_walk_motion_against_independent_support_check(case, origin, reverse):
    result = audit_case(case, origin, reverse)
    if case.name == "short_raised_flank":
        assert 0 < result["patch_distance_m"] < case.radius
        assert result["oracle_valid"] is False
    assert result["validator_valid"] == result["oracle_valid"]


@pytest.mark.parametrize("origin", TRANSLATIONS)
@pytest.mark.parametrize("reverse", [False, True], ids=["forward", "reverse"])
@pytest.mark.parametrize("resolution", [0.25, 1.0])
@pytest.mark.parametrize("radius_cells", [0.49, 0.5])
def test_local_support_on_gradual_staircase(resolution, origin, reverse, radius_cells):
    result = audit_gradual(resolution, origin, reverse, radius_cells)
    assert result["validator_valid"] == result["oracle_valid"]


@pytest.mark.parametrize("method", ["lattice", *prm.PrmMethod])
@pytest.mark.parametrize("support_limit", [0.05, 0.20])
def test_graph_builders_filter_swept_terrain_contacts(method, support_limit, monkeypatch):
    room_yaml = Path(__file__).resolve().parents[1] / "config/room.yaml"
    scenario = make_prm_scenarios(load_room_config(room_yaml))[0]
    walk = WalkBuildConfig(0.01, support_limit, 0.05, 3)
    heights = np.zeros((4, 4))

    if method == "lattice":
        start, goal = (0.5, 0.5), (3.5, 3.5)
        heights[0, 1] = 0.20
        patch = Box((1, 0), (2, 1))
    else:
        start, goal = (0.4, 1.59), (1.59, 0.4)
        heights[1, 1] = 0.20
        patch = Box((1, 1), (2, 2))

    assert segment_box_distance(start, goal, patch) <= walk.footprint_radius_m
    world = WorldModel(GridGeometry(4, 4, 1), heights, np.zeros((4, 4)))
    if method == "lattice":
        build = build_multimodal_graph(world, replace(scenario.config, walk=walk))
    else:
        # Inject only the two input positions. State, connection and motion
        # validation all run through the production PRM entry point.
        def candidates(method, count, seed, lower, upper):
            return iter((start, goal) if count else ())

        monkeypatch.setattr(prm, "_candidates", candidates)
        config = replace(prm_config(scenario, walk_attempts=2, fly_attempts=0),
                         walk=walk, walk_neighbor_radius_m=2.0)
        build = prm.build_prm_graph(world, config, method)
        assert len(build.walk_motions) == 2

    by_xy = {(node.x_m, node.y_m): node.id for node in build.graph.nodes.values()}
    expected = support_limit == 0.20
    pairs = {(edge.source_id, edge.target_id) for edge in build.graph.edges.values()}
    assert ((by_xy[start], by_xy[goal]) in pairs) == expected
    assert ((by_xy[goal], by_xy[start]) in pairs) == expected
