"""Inventory and smoke-test existing fixtures before the Mission 1 expansion."""

import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path
from time import perf_counter

from m4_planning_core.graph import MovementType
from m4_planning_core.heading_lattice import HeadingMotion, build_heading_lattice, heading_attachments
from m4_planning_core.heading_validation import HeadingGroundState
from m4_planning_core.multimodal import build_multimodal_graph
from m4_planning_core.prm import PrmMethod, build_prm_graph
from m4_planning_core.room import load_room_config
from m4_planning_core.stage5_fixtures import prm_config
from m4_planning_core.test_rooms import make_air_rooms, make_ground_rooms
from m4_planning_core.transition_fixtures import make_transition_cases
from scripts.benchmark_stage6 import scenarios
from scripts.benchmark_stage6_analysis import correctness, evaluate, probe_points, queries
from scripts.smoke_stage9_2 import (
    ATTACH_DISTANCE_M, CASES as HEADING_QUERIES, audit_lattice, audit_links, find_route,
)


POSITIONAL = ("ground_grid", "ground_random_radius", "ground_halton_radius",
              "ground_random_knn", "ground_halton_knn")
HEADING = ("heading_lattice_h4", "heading_lattice_h8")
FUTURE_HEADING = ("heading_random_radius", "heading_halton_radius", "heading_random_knn", "heading_halton_knn")
FLIGHT = ("flight_lattice", "flight_random_prm", "flight_halton_prm")
MULTIMODAL = ("multimodal_lattice", "multimodal_random", "multimodal_halton")
COLUMNS = (*POSITIONAL, *HEADING, *FUTURE_HEADING, "flight_direct", *FLIGHT, *MULTIMODAL,
           "takeoff_land_oracle", "incremental")


def repository_cases():
    """Unify Stage 6 benchmark fixtures and earlier ground-only probe rooms."""
    cases = {case.name: case for case in scenarios()}
    base = cases["ground_only"]
    used_ground = {case.ground.name for case in cases.values()}
    for room in make_ground_rooms(load_room_config(Path("config/room.yaml"))):
        if room.name not in used_ground:
            # Shared configuration validates dormant transition limits even on ground-only maps.
            radius = room.settings.footprint_radius_m
            limits = {kind: replace(setting, contact_radius_m=max(setting.contact_radius_m, radius),
                                    support_radius_m=max(setting.support_radius_m, radius))
                      for kind, setting in (("takeoff", base.config.takeoff), ("land", base.config.land))}
            cases[room.name] = replace(base, name=room.name, ground=room,
                                       config=replace(base.config, walk=room.settings, **limits))
    return cases


def coverage_rows(cases):
    """Record availability and applicability without inferring unimplemented algorithms."""
    for name, case in cases.items():
        row = {"environment": name, "source_fixture": case.ground.name,
               "kind": "synthetic_multimodal" if case.air else "ground_only",
               "air_resolution_m": case.voxel_resolution_m}
        row.update(dict.fromkeys(POSITIONAL, "available"))
        row.update(dict.fromkeys(HEADING, "available" if case.ground.surface.flat else "oracle_gap"))
        row.update(dict.fromkeys(FUTURE_HEADING, "planned"))
        row.update(dict.fromkeys(FLIGHT, "embedded" if case.air else "not_applicable"))
        row.update(dict.fromkeys(MULTIMODAL, "available" if case.air else "not_applicable"))
        row["flight_direct"] = "planned" if case.air else "not_applicable"
        row["takeoff_land_oracle"] = "available" if case.air else "not_applicable"
        row["incremental"] = "planned"
        yield row
    for room in make_air_rooms():
        row = dict.fromkeys(COLUMNS, "not_applicable")
        yield {"environment": f"probe:{room.name}", "source_fixture": room.name,
               "kind": "synthetic_flight_probe", "air_resolution_m": None,
               **(row | dict.fromkeys(FLIGHT, "probe") | {"flight_direct": "probe"})}
    for case in make_transition_cases():
        row = dict.fromkeys(COLUMNS, "not_applicable")
        yield {"environment": f"probe:{case.name}", "source_fixture": case.name,
               "kind": "synthetic_transition_probe", "air_resolution_m": None,
               **(row | {"takeoff_land_oracle": "probe"})}


def audit_position_graph(case, build):
    """Reuse independent flat/flight/transition and raster-band ground oracles."""
    if not case.ground.surface.flat and case.name not in {"ramp", "raised_platform"}:
        raise ValueError("this terrain profile has no registered independent oracle")
    report = correctness(case, build)
    return {"passed": report["passed"], "false_accepts": report["false_accepts"],
            "metric_errors": report["metric_errors"], "false_rejects": report["false_rejects"]}


def smoke_graph(case, algorithm):
    """Build one small graph, audit emitted records, and run fixed fixture queries."""
    if not (algorithm in POSITIONAL or (algorithm in MULTIMODAL and case.air)):
        raise ValueError(f"algorithm unavailable for {case.name}: {algorithm}")
    if algorithm in POSITIONAL:
        case = replace(case, air=None, voxel_resolution_m=None, asymmetric_walk_xyz=None)
    world = case.to_world()
    start = perf_counter()
    if algorithm in {"ground_grid", "multimodal_lattice"}:
        build = build_multimodal_graph(world, case.config)
    else:
        config = prm_config(case, walk_attempts=24, fly_attempts=24 if case.air else 0, seed=7)
        if algorithm.endswith("knn"):
            config = replace(config, walk_max_candidate_neighbors=4)
        method = PrmMethod.HALTON if "halton" in algorithm else PrmMethod.UNIFORM
        build = build_prm_graph(world, config, method)
    seconds = perf_counter() - start
    report = audit_position_graph(case, build)
    points = probe_points(case)
    metrics = evaluate(case, world, build, points, queries(case, points))
    return {
        "environment": case.name, "algorithm": algorithm, "generation_s": seconds,
        "nodes": len(build.graph.nodes), "edges": len(build.graph.edges),
        "edges_by_movement": {kind.value: sum(edge.movement_type == kind for edge in build.graph.edges.values())
                              for kind in MovementType},
        "weak_components": metrics["weak_components"], "strong_components": metrics["strong_components"],
        "queries": metrics["queries"], "audit": report,
    }


def smoke_heading(case, headings):
    stride, a, b = HEADING_QUERIES[case.name]
    config = replace(case.config.walk, node_stride_cells=stride)
    world = case.ground.to_world()
    start = perf_counter()
    lattice = build_heading_lattice(world, config, headings=headings)
    seconds = perf_counter() - start
    z = case.ground.surface.base_z_m
    source, target = (HeadingGroundState(x, y, z, yaw) for x, y, yaw in (a, b))
    starts = heading_attachments(world, lattice, source, outgoing=True, max_distance_m=ATTACH_DISTANCE_M)
    goals = heading_attachments(world, lattice, target, outgoing=False, max_distance_m=ATTACH_DISTANCE_M)
    errors = audit_lattice(lattice, case.ground.space, elevation_m=z)
    errors.extend(audit_links(lattice, case.ground.space, source, starts, outgoing=True))
    errors.extend(audit_links(lattice, case.ground.space, target, goals, outgoing=False))
    return {
        "environment": case.name, "algorithm": f"heading_lattice_h{headings}", "generation_s": seconds,
        "nodes": len(lattice.states), "physical_positions": lattice.physical_positions,
        "edges_by_movement": {kind.value: sum(edge.motion is kind for arcs in lattice.outgoing.values()
                                              for edge in arcs) for kind in HeadingMotion},
        "reachable": find_route(lattice, starts, goals) is not None, "audit": {"passed": not errors, "errors": errors},
    }


DEFAULT_SMOKE = (
    ("thin_wall", "ground_grid"), ("unknown_ground", "ground_random_radius"),
    ("raised_platform", "ground_halton_knn"), ("ramp", "ground_grid"),
    ("unknown_airspace", "multimodal_lattice"), ("asymmetric_fine", "multimodal_halton"),
    ("narrow_corridor", "heading_lattice_h4"), ("ground_only", "heading_lattice_h8"),
)


def run(output, jobs=DEFAULT_SMOKE):
    cases = repository_cases()
    matrix = list(coverage_rows(cases))
    availability = {row["environment"]: row for row in matrix}
    for room, algorithm in jobs:
        if (room not in cases or algorithm not in (*POSITIONAL, *HEADING, *MULTIMODAL)
                or availability[room][algorithm] != "available"
                or (algorithm in HEADING and room not in HEADING_QUERIES)):
            raise ValueError(f"no registered smoke adapter for {room}/{algorithm}")
    output.mkdir(parents=True)
    with (output / "coverage.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=matrix[0].keys())
        writer.writeheader()
        writer.writerows(matrix)
    passed = True
    with (output / "smoke.jsonl").open("x", encoding="utf-8") as stream:
        for room, algorithm in jobs:
            case = cases[room]
            row = smoke_heading(case, int(algorithm[-1])) if algorithm in HEADING else smoke_graph(case, algorithm)
            stream.write(json.dumps(row, allow_nan=False) + "\n")
            stream.flush()
            passed &= row["audit"]["passed"]
    return 0 if passed else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--job", nargs=2, action="append", metavar=("ENVIRONMENT", "ALGORITHM"),
                        help="repeat to select individual registered smoke cases")
    args = parser.parse_args()
    raise SystemExit(run(args.output_dir, args.job or DEFAULT_SMOKE))
