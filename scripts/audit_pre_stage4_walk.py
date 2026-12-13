"""Audit the existing WALK rooms and the additional stationary/boundary cases."""

import argparse
from dataclasses import asdict
import math
from pathlib import Path
import json

from m4_planning_core.analytic_geometry import (
    AnalyticSpace, Box, Region, check_point, segment_box_distance,
)
from m4_planning_core.room import load_room_config
from m4_planning_core.test_rooms import GroundRoom, make_ground_rooms
from m4_planning_core.walk_geometry_audit import audit_walk
from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkBuildConfig
from m4_planning_core.world import GridGeometry, WorldModel


_TANGENCY_MAPS = ((1.0, (0.0, 0.0)), (0.25, (4.0, 3.0)), (0.5, (-6.0, -3.0)))
_BOUNDARY_MAPS = ((1.0, (-1.0, 0.0)), (1.0, (0.0, -1.0)), *_TANGENCY_MAPS[1:],
                  (0.25, (0.0, 0.0)))
_NEIGHBORS = ((1, 0), (1, 2), (0, 1), (2, 1), (0, 0), (0, 2), (2, 0), (2, 2))
_HISTORICAL_UNSAFE_PAIRS = {(68, 136), (72, 132)}


def _audit_room(room: GroundRoom) -> tuple[dict, set[tuple[int, int]]]:
    graph, audit = audit_walk(room)
    world = room.to_world()
    builder = DeterministicWalkBuilder(room.settings)
    nodes = {node.id: node for node in graph.nodes}
    edges = {(edge.source_id, edge.target_id) for edge in graph.edges}
    reverse_failures = [
        (edge.target_id, edge.source_id)
        for edge in graph.edges
        if not builder.check_motion(world, nodes[edge.target_id], nodes[edge.source_id])
    ]
    return {
        "room": room.name,
        **asdict(audit),
        "reverse_failures": reverse_failures,
        "passed": audit.passed and not reverse_failures,
    }, edges


def _tangency_graphs() -> list[dict]:
    checks = []
    for resolution, origin in _TANGENCY_MAPS:
        boundary = Box(origin, tuple(value + 3 * resolution for value in origin))
        centre = tuple(value + 1.5 * resolution for value in origin)
        for row, col in _NEIGHBORS:
            x, y = origin
            cell = Box((x + col * resolution, y + row * resolution),
                       (x + (col + 1) * resolution, y + (row + 1) * resolution))
            tangent = segment_box_distance(centre, centre, cell)
            for state in ("occupied", "unknown"):
                region = Region(state, cell)
                space = (AnalyticSpace(boundary, (region,)) if state == "occupied"
                         else AnalyticSpace(boundary, unknown=(region,)))
                limits = WalkBuildConfig(tangent, 0.0, 0.0, 1)
                room = GroundRoom("stationary_tangency", space, resolution, limits, ())
                report, _ = _audit_room(room)
                builder = DeterministicWalkBuilder(limits)
                actual = builder.check_state(room.to_world(), *centre)
                oracle = check_point(space, centre, tangent)
                report.update({
                    "origin_xy_m": origin,
                    "resolution_m": resolution,
                    "blocked_row_col": (row, col),
                    "blocked_state": state,
                    "centre_xy_m": centre,
                    "radius_m": tangent,
                    "centre_oracle": asdict(oracle),
                    "centre_production": asdict(actual),
                    "passed": report["passed"] and not oracle.valid and not actual.valid,
                })
                checks.append(report)
    return checks


def _boundary_probes() -> list[dict]:
    checks = []
    builder = DeterministicWalkBuilder(WalkBuildConfig(0.0, 0.0, 0.0, 1))
    for resolution, origin in _BOUNDARY_MAPS:
        grid = GridGeometry(2, 2, resolution, *origin)
        world = WorldModel(grid, [[0, 0], [0, 0]], [[0, 0], [0, 0]])
        upper = tuple(value + 2 * resolution for value in origin)
        space = AnalyticSpace(Box(origin, upper))
        for axis in (0, 1):
            lo, hi = origin[axis], upper[axis]
            for label, coordinate, index in (
                ("below_lower", math.nextafter(lo, -math.inf), None),
                ("exact_lower", lo, 0),
                ("above_lower", math.nextafter(lo, math.inf), 0),
                ("below_upper", math.nextafter(hi, -math.inf), 1),
                ("exact_upper", hi, None),
                ("above_upper", math.nextafter(hi, math.inf), None),
            ):
                point = [value + resolution / 2 for value in origin]
                point[axis] = coordinate
                rc = None if index is None else ((0, index) if axis == 0 else (index, 0))
                oracle = check_point(space, tuple(point))
                try:
                    actual_rc = grid.xy_to_cell(*point)
                except IndexError:
                    actual_rc = None
                try:
                    actual = builder.check_state(world, *point)
                except IndexError as exc:
                    checks.append({"point_xy_m": point, "exception": str(exc), "passed": False})
                    continue
                checks.append({
                    "origin_xy_m": origin, "resolution_m": resolution, "axis": "xy"[axis],
                    "probe": label, "point_xy_m": point, "expected_cell": rc,
                    "actual_cell": actual_rc, "oracle": asdict(oracle), "production": asdict(actual),
                    "passed": actual_rc == rc and actual.valid == oracle.valid,
                })
    return checks


def _totals(rooms: list[dict]) -> dict:
    return {
        "graphs": len(rooms),
        "nodes": sum(room["nodes"] for room in rooms),
        "edges": sum(room["edges"] for room in rooms),
        "false_accepts": sum(len(room["false_accepts"]) for room in rooms),
        "false_rejects": sum(len(room["false_rejects"] or ()) for room in rooms),
        "metric_mismatches": sum(len(room["metric_mismatches"]) for room in rooms),
        "reverse_failures": sum(len(room["reverse_failures"]) for room in rooms),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=Path("artifacts/pre_stage4_walk/geometry_audit.json"))
    args = parser.parse_args()
    original = []
    removed = set()
    for room in make_ground_rooms(load_room_config("config/room.yaml")):
        report, edges = _audit_room(room)
        original.append(report)
        if room.name == "disconnected":
            removed = _HISTORICAL_UNSAFE_PAIRS - edges
    tangency = _tangency_graphs()
    boundaries = _boundary_probes()
    passed = (removed == _HISTORICAL_UNSAFE_PAIRS
              and all(record["passed"] for record in (*original, *tangency, *boundaries)))
    document = {
        "passed": passed,
        "original_rooms": _totals(original), "original_room_details": original,
        "stationary_tangency": _totals(tangency), "stationary_tangency_details": tangency,
        "historical_unsafe_pairs_absent": sorted(removed),
        "map_boundaries": {
            "checks": len(boundaries),
            "mismatches": sum(not probe["passed"] for probe in boundaries),
        },
        "map_boundary_details": boundaries,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(document, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    for key in ("original_rooms", "stationary_tangency", "map_boundaries"):
        print(key, document[key])
    print("Historical unsafe pairs absent:", sorted(removed))
    print(f"Saved {args.output}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
