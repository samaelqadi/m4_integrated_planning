"""Independent adversarial WALK checks that gate the Stage 6 comparison."""

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from m4_planning_core.analytic_geometry import Box, segment_box_distance
from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkBuildConfig, WalkNode
from m4_planning_core.world import GridGeometry, Occupancy, WorldModel


@dataclass(frozen=True)
class Case:
    name: str
    start: tuple[float, float]
    goal: tuple[float, float]
    radius: float = 0.01
    cell: tuple[int, int] = (1, 1)
    terrain: str = "raised"
    support_limit: float = 0.05
    step_limit: float = 0.05
    height: float = 0.2
    resolution: float = 1.0


CASES = (
    Case("short_centerline_step", (0.4, 1.61), (1.61, 0.4), support_limit=1),
    Case("permitted_centerline_step", (0.4, 1.61), (1.61, 0.4),
         support_limit=1, step_limit=0.25),
    Case("short_unknown_patch", (0.4, 1.59), (1.59, 0.4), terrain="unknown"),
    Case("short_missing_elevation", (0.4, 1.59), (1.59, 0.4), terrain="missing"),
    Case("short_raised_flank", (0.4, 1.59), (1.59, 0.4)),
    Case("flank_clear", (0.4, 1.59), (1.59, 0.4), radius=0.005),
    Case("near_outer_boundary_inside", (0.01000001, 0.2), (0.01000001, 1.8)),
    Case("near_outer_boundary_outside", (0.00999999, 0.2), (0.00999999, 1.8)),
)
EXTRA_CASES = (
    Case("fine_raised_flank", (0.4, 1.59), (1.59, 0.4),
         radius=0.0025, resolution=0.25),
    Case("permitted_flank_height", (0.4, 1.59), (1.59, 0.4), height=0.05),
    Case("corner_tangency", (0.4, 1.59), (1.59, 0.4), radius=0.01 / math.sqrt(2)),
    Case("face_tangency", (0.5, 0.875), (2.5, 0.875), radius=0.125),
)

TRANSLATIONS = ((0.0, 0.0), (-4.0, 3.0))


def audit_case(case: Case, origin: tuple[float, float], reverse: bool) -> dict:
    """Compare the validator with analytic distances and stated terrain limits."""
    grid = GridGeometry(3, 3, case.resolution, *origin)
    elevation = np.zeros((3, 3))
    occupancy = np.full((3, 3), Occupancy.FREE, dtype=np.int8)
    if case.terrain == "unknown":
        occupancy[case.cell] = Occupancy.UNKNOWN
    else:
        elevation[case.cell] = np.nan if case.terrain == "missing" else case.height
    world = WorldModel(grid, elevation, occupancy)

    def translate(point):
        return tuple(value * case.resolution + offset for value, offset in zip(point, origin))

    endpoints = (case.goal, case.start) if reverse else (case.start, case.goal)
    start, goal = map(translate, endpoints)
    row, col = case.cell
    patch = Box(translate((col, row)), translate((col + 1, row + 1)))
    distance = segment_box_distance(start, goal, patch)
    boundary_distance = case.resolution * min(
        min(x, y, 3 - x, 3 - y) for x, y in endpoints
    )
    # All cases with centreline distance zero cross the patch interior for a
    # positive interval, as the endpoints' line intersects two distinct faces.
    overlap = distance <= case.radius or math.isclose(distance, case.radius, rel_tol=0, abs_tol=1e-14)
    crosses_step = distance == 0 and case.height > case.step_limit
    invalid_patch = case.terrain != "raised" or case.height > case.support_limit or crosses_step
    expected = boundary_distance >= case.radius and not (overlap and invalid_patch)

    builder = DeterministicWalkBuilder(
        WalkBuildConfig(case.radius, case.support_limit, case.step_limit, 1)
    )
    nodes = [
        WalkNode(index, *grid.xy_to_cell(*point), *point, 0.0)
        for index, point in enumerate((start, goal))
    ]
    accepted = builder.check_motion(world, *nodes)
    return {
        **asdict(case), "origin": origin, "reverse": reverse,
        "start_world": start, "goal_world": goal,
        "patch_distance_m": distance, "boundary_distance_m": boundary_distance,
        "oracle_valid": expected, "validator_valid": accepted,
    }


def audit_gradual(resolution: float, origin: tuple[float, float], reverse: bool,
                  radius_cells: float) -> dict:
    """Use exact horizontal disk extents to check a five-band staircase."""
    grid = GridGeometry(3, 5, resolution, *origin)
    heights = np.tile(np.arange(5) / 32, (3, 1))
    world = WorldModel(grid, heights, np.full(heights.shape, Occupancy.FREE))
    radius = radius_cells * resolution
    endpoints = (0.75, 4.25) if not reverse else (4.25, 0.75)
    nodes = []
    for index, x_cells in enumerate(endpoints):
        x, y = origin[0] + x_cells * resolution, origin[1] + 1.5 * resolution
        row, col = grid.xy_to_cell(x, y)
        nodes.append(WalkNode(index, row, col, x, y, float(heights[row, col])))
    # Adjacent bands differ by exactly the allowed height. Nonadjacent bands
    # can only overlap the same disk if its diameter spans a full band.
    expected = 2 * radius < resolution
    config = WalkBuildConfig(radius, 1 / 32, 1 / 32, 1)
    return {
        "name": "gradual_staircase", "origin": origin, "reverse": reverse,
        "resolution": resolution, "radius": radius, "support_limit": 1 / 32,
        "step_limit": 1 / 32, "oracle_valid": expected,
        "validator_valid": DeterministicWalkBuilder(config).check_motion(world, *nodes),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=Path("artifacts/stage_6_1/walk_support_gate.json"))
    args = parser.parse_args()
    checks = [
        audit_case(case, origin, reverse)
        for case in CASES + EXTRA_CASES for origin in TRANSLATIONS for reverse in (False, True)
    ]
    checks.extend(
        audit_gradual(resolution, origin, reverse, radius)
        for resolution in (0.25, 1.0) for origin in TRANSLATIONS
        for reverse in (False, True) for radius in (0.49, 0.5)
    )
    false_accepts = sum(row["validator_valid"] and not row["oracle_valid"] for row in checks)
    false_rejects = sum(row["oracle_valid"] and not row["validator_valid"] for row in checks)
    result = {
        "decision": "NO-GO" if false_accepts else "PASS",
        "false_accepts": false_accepts, "false_rejects": false_rejects, "checks": checks,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f'{result["decision"]} | {len(checks)} checks | '
          f'{false_accepts} false accepts | {false_rejects} false rejects')
    raise SystemExit(1 if false_accepts else 0)


if __name__ == "__main__":
    main()
