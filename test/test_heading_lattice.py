"""Independent topology, geometry and attachment checks for the heading lattice."""

from dataclasses import replace
import math

import numpy as np
import pytest

from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region
from m4_planning_core.heading_validation import HeadingGroundState
from m4_planning_core.walk_graph import WalkBuildConfig
from m4_planning_core.world import GridGeometry, Occupancy, WorldModel


def fixture(occupied=False):
    raster = np.zeros((3, 3), dtype=int)
    obstacles = ()
    if occupied:
        raster[1, 1] = Occupancy.OCCUPIED
        obstacles = (Region("centre", Box((1, 1), (2, 2))),)
    return (WorldModel(GridGeometry(3, 3, 1), np.zeros((3, 3)), raster),
            WalkBuildConfig(0.2, 0.05, 0.08, 1),
            AnalyticSpace(Box((0, 0), (3, 3)), obstacles))


@pytest.mark.parametrize("headings,translates", [(4, 24), (8, 40)])
def test_cardinal_and_diagonal_edges_match_closed_form_counts(headings, translates):
    from m4_planning_core.heading_lattice import HeadingMotion, build_heading_lattice
    from scripts.smoke_stage9_2 import audit_lattice

    world, config, space = fixture()
    lattice = build_heading_lattice(world, config, headings=headings)
    edges = [edge for group in lattice.outgoing.values() for edge in group]
    assert len(lattice.states) == 9 * headings
    assert sum(e.motion is HeadingMotion.FORWARD for e in edges) == translates
    assert sum(e.motion is HeadingMotion.ROTATE for e in edges) == 9 * headings * 2
    assert not audit_lattice(lattice, space)
    assert lattice == build_heading_lattice(world, config, headings=headings)


def test_centre_obstacle_blocks_diagonal_corner_cut_and_audit_detects_bad_heading():
    from m4_planning_core.heading_lattice import HeadingMotion, build_heading_lattice
    from scripts.smoke_stage9_2 import audit_lattice

    world, config, space = fixture(occupied=True)
    lattice = build_heading_lattice(world, config, headings=8)
    assert not audit_lattice(lattice, space)
    # North-west from the lower-right neighbor would bypass the blocked corner.
    start = next(k for k, s in lattice.states.items() if (s.x_m, s.y_m, s.yaw_rad)
                 == (2.5, 1.5, 3 * math.pi / 4))
    assert all(e.motion is not HeadingMotion.FORWARD for e in lattice.outgoing[start])
    source, edges = next((i, group) for i, group in lattice.outgoing.items()
                         if any(e.motion is HeadingMotion.FORWARD for e in group))
    forward = next(e for e in edges if e.motion is HeadingMotion.FORWARD)
    target = lattice.states[forward.target_id]
    wrong = next(i for i, s in lattice.states.items()
                 if (s.x_m, s.y_m) == (target.x_m, target.y_m) and s.yaw_rad != target.yaw_rad)
    broken = replace(lattice, outgoing=lattice.outgoing | {source: (replace(forward, target_id=wrong),)})
    assert audit_lattice(broken, space)


def test_attachments_enforce_direction_and_require_explicit_heading_changes():
    from m4_planning_core.heading_lattice import HeadingMotion, build_heading_lattice, heading_attachments
    from scripts.smoke_stage9_2 import find_route

    world, config, _ = fixture()
    lattice = build_heading_lattice(world, config, headings=4)
    start = HeadingGroundState(0.25, 0.5, 0, 0)
    goal = HeadingGroundState(2.5, 2.75, 0, math.pi / 2)
    for endpoint, outgoing in ((start, False), (goal, True)):
        reverse = heading_attachments(world, lattice, endpoint, outgoing=outgoing, max_distance_m=0.5)
        assert reverse and all(link.steps for link in reverse)
    links_in = heading_attachments(world, lattice, start, outgoing=True, max_distance_m=0.5)
    links_out = heading_attachments(world, lattice, goal, outgoing=False, max_distance_m=0.5)
    assert sum(link.motion is HeadingMotion.FORWARD for link in links_in) == 1
    assert sum(link.motion is HeadingMotion.FORWARD for link in links_out) == 1
    route = find_route(lattice, links_in, links_out)
    assert route and any(edge.motion is HeadingMotion.ROTATE for _, edge in route)

    identity = HeadingGroundState(0.5, 0.5, 0, 0)
    links = heading_attachments(world, lattice, identity, outgoing=True, max_distance_m=0)
    assert len(links) == 1 and links[0].motion is None
    off_bin = replace(identity, yaw_rad=math.pi / 4)
    links = heading_attachments(world, lattice, off_bin, outgoing=True, max_distance_m=0)
    assert len(links) == 4 and all(link.motion is HeadingMotion.ROTATE for link in links)


@pytest.mark.parametrize("headings", [0, 16, 4.0, True])
def test_rejects_other_heading_configurations(headings):
    from m4_planning_core.heading_lattice import build_heading_lattice

    world, config, _ = fixture()
    with pytest.raises(ValueError):
        build_heading_lattice(world, config, headings=headings)
