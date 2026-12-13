"""Independent geometry checks and graph metrics for the Stage 6 experiment."""

from collections import Counter
from dataclasses import asdict, replace
from contextlib import ExitStack
import gc
import json
import math
import os
from pathlib import Path
import platform
from time import perf_counter
import tracemalloc
from unittest.mock import patch

import numpy as np
import scipy
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree

from m4_planning_core import multimodal, prm
from m4_planning_core.analytic_geometry import check_point, check_segment
from m4_planning_core.fly_validation import check_fly_motion, check_fly_position
from m4_planning_core.graph import MovementType, NodeMode, validate_graph
from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkNode
from m4_planning_core.world import GridGeometry
from scripts.audit_stage4_multimodal import _xyz, audit_scenario
from scripts.audit_stage5_prm import LATTICE, audit_prm
from scripts.benchmark_stage6 import (
    ACCEPTED_ATTEMPT_MULTIPLIER, ATTACH_M, BUDGETS, MAIN_ROOMS, METHODS, PILOT_ROOMS,
    WALK_RADIUS, atomic_json, basic_record, lattice_case, measured_build, scenarios,
)


def ground_height(case, x):
    """Evaluate elevations for the two fixtures made of full-height x bands."""
    surface = case.ground.surface
    origin = case.ground.space.bounds.lower[0]
    resolution = case.ground.resolution_m
    center = origin + (math.floor((x - origin) / resolution) + 0.5) * resolution
    raised = surface.platform and surface.platform.box.lower[0] <= center < surface.platform.box.upper[0]
    return surface.base_z_m + (center - origin) * surface.rise_per_m_x + (
        surface.platform_rise_m if raised else 0
    )


def ground_valid(case, a, b):
    config = case.config.walk
    radius = config.footprint_radius_m
    if not check_segment(case.ground.space, a[:2], b[:2], radius).valid:
        return False
    if case.ground.surface.flat:
        return True
    # In these fixtures each band's elevation is constant over the entire y
    # extent. The disk touches a band iff its x projection touches it.
    origin = case.ground.space.bounds.lower[0]
    resolution = case.ground.resolution_m
    count = round(case.ground.space.bounds.size[0] / resolution)
    lo, hi = sorted((a[0], b[0]))
    bands = [(origin + i * resolution, origin + (i + 1) * resolution,
              ground_height(case, origin + (i + 0.5) * resolution)) for i in range(count)]
    relevant = [(left - radius, right + radius, z)
                for left, right, z in bands if left - radius <= hi and right + radius >= lo]
    for index, (left, right, z) in enumerate(relevant):
        for other_left, other_right, other_z in relevant[index + 1:]:
            if max(left, other_left, lo) <= min(right, other_right, hi):
                if abs(z - other_z) > config.max_support_variation_m:
                    return False
    for (_, face, z), (_, _, next_z) in zip(bands, bands[1:]):
        if lo < face <= hi and abs(z - next_z) > config.max_step_height_m + 1e-12:
            return False
    return True


def correctness(case, build):
    if case.ground.surface.flat:
        geometry_case = replace(case, reachability_xyz=None, asymmetric_walk_xyz=None)
        return (audit_prm if isinstance(build, prm.PrmBuild) else audit_scenario)(geometry_case, build)
    graph = build.graph
    validate_graph(graph)
    invalid, metrics, rejects = [], [], []
    for node in graph.nodes.values():
        point = _xyz(node)
        if (node.mode is not NodeMode.WALK or point[2] != ground_height(case, point[0])
                or not ground_valid(case, point, point)):
            invalid.append({"node": node.id, "xyz_m": point})
    for edge in graph.edges.values():
        a, b = (_xyz(graph.nodes[index]) for index in (edge.source_id, edge.target_id))
        horizontal = math.dist(a[:2], b[:2])
        delta = b[2] - a[2]
        length = math.dist(a, b)
        if edge.movement_type is not MovementType.WALK or not ground_valid(case, a, b):
            invalid.append({"edge": edge.id, "start_m": a, "goal_m": b})
        if not all(math.isclose(x, y, abs_tol=1e-12, rel_tol=1e-12) for x, y in zip(
            (edge.length_m, edge.horizontal_length_m, edge.delta_z_m, edge.slope_rad),
            (length, horizontal, delta, math.atan2(delta, horizontal)),
        )):
            metrics.append(edge.id)
    if isinstance(build, prm.PrmBuild):
        for sample in build.walk_samples:
            if not sample.check.valid and ground_valid(case, sample.xy_m, sample.xy_m):
                rejects.append({"candidate": "WALK_sample", "xy_m": sample.xy_m})
        for motion in build.walk_motions:
            a, b = (_xyz(graph.nodes[index]) for index in (motion.source_id, motion.target_id))
            if not motion.valid and ground_valid(case, a, b):
                rejects.append({"candidate": "WALK_motion", "start_m": a, "goal_m": b})
    return {"passed": not invalid and not metrics, "false_accepts": invalid,
            "false_rejects": rejects if isinstance(build, prm.PrmBuild) else None,
            "metric_errors": metrics, "terrain_oracle": "vertical raster bands"}


def probe_points(case):
    """Return common ground and air reference positions, uniformly spaced."""
    ground, air = [], []
    x0, y0 = case.ground.space.bounds.lower
    x1, y1 = case.ground.space.bounds.upper
    for y in np.arange(y0 + 0.0375, y1, 0.15):
        for x in np.arange(x0 + 0.0375, x1, 0.15):
            point = float(x), float(y), ground_height(case, x)
            if ground_valid(case, point, point):
                ground.append(point)
    if case.air:
        region = case.air.space
        axes = [np.arange(lo + 0.125, hi, 0.25)
                for lo, hi in zip(region.bounds.lower, region.bounds.upper)]
        for point in np.array(np.meshgrid(*axes, indexing="ij")).reshape(3, -1).T:
            point = tuple(map(float, point))
            if check_point(region, point, case.config.fly_clearance_m).valid:
                air.append(point)
    return {NodeMode.WALK: ground, NodeMode.FLY: air}


def queries(case, points):
    """Select fixed fixture anchors independently of any algorithm's nodes."""
    x, y = case.ground.space.bounds.lower
    upper_x, upper_y = case.ground.space.bounds.upper
    width, height = upper_x - x, upper_y - y
    anchors = {
        "solid_wall": [(1.125, 1.125, 3.125, 1.125), (1.125, 2.875, 3.125, 2.875)],
        "ground_only": [(1.2, 2.5, 3.8, 2.5), (1.2, 1.0, 3.8, 3.8)],
        "narrow_corridor": [(1.875, 0.65, 1.875, 3.35), (1.875, 1, 1.875, 2.75)],
        "disconnected": [(0.65, 0.65, 3.45, 3.35), (0.65, 3.35, 3.45, 0.65)],
        "raised_platform": [(0.75, 1, 3.25, 1), (0.5, 0.75, 1.5, 3.25)],
    }.get(case.name, [
        (x + width * 0.25, y + height * 0.25, x + width * 0.75, y + height * 0.75),
        (x + width * 0.25, y + height * 0.75, x + width * 0.75, y + height * 0.25),
    ])
    output = []
    for index, (ax, ay, bx, by) in enumerate(anchors):
        start, goal = [(px, py, ground_height(case, px)) for px, py in [(ax, ay), (bx, by)]]
        if not all(ground_valid(case, p, p) for p in (start, goal)):
            start, goal = [min(points[NodeMode.WALK], key=lambda p: math.dist(p[:2], q[:2]))
                           for q in (start, goal)]
        impossible = case.name == "raised_platform" and index == 0
        output.append((f"ground_{index}", start, goal, NodeMode.WALK, NodeMode.WALK,
                       "impossible" if impossible else "positive"))
    if case.asymmetric_walk_xyz:
        walk = case.asymmetric_walk_xyz
        air = (*walk[:2], walk[2] + case.config.staging_height_m)
        if check_point(case.air.space, air, case.config.fly_clearance_m).valid:
            output.extend([
                ("pad_outbound", walk, air, NodeMode.WALK, NodeMode.FLY, "directional"),
                ("pad_inbound", air, walk, NodeMode.FLY, NodeMode.WALK, "directional"),
            ])
    return output


def attachments(case, world, build, point, mode, outgoing):
    """Attach a temporary endpoint through the same validator for every method."""
    checker = DeterministicWalkBuilder(case.config.walk)
    if mode is NodeMode.WALK:
        state = checker.check_state(world, *point[:2])
        if not state.valid or state.ground_z_m != point[2]:
            return []
        row, col = world.geometry.xy_to_cell(*point[:2])
        query = WalkNode(-1, row, col, *point)
    else:
        if not check_fly_position(world, point, case.config.fly_clearance_m).valid:
            return []
    edges = []
    for node in build.graph.nodes.values():
        if node.mode is not mode:
            continue
        xyz = _xyz(node)
        length = math.dist(point, xyz)
        if length > ATTACH_M[mode]:
            continue
        if length == 0:
            valid = True
        elif mode is NodeMode.WALK:
            row, col = world.geometry.xy_to_cell(*xyz[:2])
            sample = WalkNode(node.id, row, col, *xyz)
            valid = checker.check_motion(world, *((query, sample) if outgoing else (sample, query)))
        else:
            start, end = (point, xyz) if outgoing else (xyz, point)
            valid = check_fly_motion(world, start, end, case.config.fly_clearance_m).valid
        if valid:
            edges.append((node.id, length))
    return edges


def sparse_graph(rows, size):
    if not rows:
        return csr_matrix((size, size))
    sources, goals, lengths = zip(*rows)
    return csr_matrix((lengths, (sources, goals)), shape=(size, size))


def evaluate(case, world, build, points, test_queries, *, query_attachments=None):
    graph = build.graph
    ids = {key: i for i, key in enumerate(graph.nodes)}
    rows = [(ids[edge.source_id], ids[edge.target_id], edge.length_m, edge.movement_type)
            for edge in graph.edges.values()]
    size = len(ids)
    matrix = sparse_graph([row[:3] for row in rows], size)
    weak, labels = connected_components(matrix, directed=True, connection="weak")
    strong, strong_labels = connected_components(matrix, directed=True, connection="strong")
    coverage = {}
    for mode, threshold in ((NodeMode.WALK, 0.40), (NodeMode.FLY, 0.55)):
        reference = points[mode]
        locations = [_xyz(node) if mode is NodeMode.FLY else _xyz(node)[:2]
                     for node in graph.nodes.values() if node.mode is mode]
        sample = reference if mode is NodeMode.FLY else [p[:2] for p in reference]
        count = (int(np.count_nonzero(cKDTree(locations).query(sample)[0] <= threshold))
                 if locations and sample else 0)
        coverage[mode] = {"covered": count, "reference": len(sample), "threshold_m": threshold,
                          "fraction": count / len(sample) if sample else None}
    results = {}
    for name, start, goal, start_mode, goal_mode, category in test_queries:
        if query_attachments is None:
            start_links = attachments(case, world, build, start, start_mode, True)
            goal_links = attachments(case, world, build, goal, goal_mode, False)
        else:
            start_links, goal_links = query_attachments[name]
        extra = [(size, ids[node], cost) for node, cost in start_links]
        extra.extend((ids[node], size + 1, cost) for node, cost in goal_links)
        result = {"category": category, "start": start, "goal": goal,
                  "start_mode": start_mode, "goal_mode": goal_mode,
                  "temporary_nodes": 2, "start_links": len(start_links), "goal_links": len(goal_links)}
        for label, walk_only in (("multimodal", False), ("walk", True)):
            distance = math.inf
            if not walk_only or start_mode == goal_mode == NodeMode.WALK:
                arcs = [row[:3] for row in rows if not walk_only or row[3] is MovementType.WALK]
                distance = float(dijkstra(sparse_graph(arcs + extra, size + 2), indices=size)[size + 1])
            result[f"{label}_length_m"] = distance if math.isfinite(distance) else None
        results[name] = result
    return {
        "coverage": coverage, "queries": results, "weak_components": weak,
        "strong_components": strong,
        "largest_weak_fraction": max(Counter(labels).values(), default=0) / max(1, size),
        "largest_strong_fraction": max(Counter(strong_labels).values(), default=0) / max(1, size),
        "isolated_nodes": sum(not graph.in_edges[i] and not graph.out_edges[i] for i in graph.nodes),
    }


def profile_build(world, build):
    """Time disjoint validation scopes on a repeat build."""
    generator = (lambda: multimodal.build_multimodal_graph(world, build.config)) if isinstance(
        build, multimodal.MultimodalBuild) else lambda: prm.build_prm_graph(world, build.config, build.method)
    timings = dict.fromkeys(("sampling", "candidate_validation", "neighbor_discovery",
                             "edge_validation", "transition_validation"), 0.0)
    active = False

    def measure(phase, fn, *args, **kwargs):
        nonlocal active
        if active:
            return fn(*args, **kwargs)
        active = True
        start = perf_counter()
        try:
            return fn(*args, **kwargs)
        finally:
            timings[phase] += perf_counter() - start
            active = False

    def timed(phase, original, iterator):
        if iterator:
            def wrapped(*args, **kwargs):
                stream = original(*args, **kwargs)
                sentinel = object()
                while (item := measure(phase, next, stream, sentinel)) is not sentinel:
                    yield item
        else:
            def wrapped(*args, **kwargs):
                return measure(phase, original, *args, **kwargs)
        return wrapped

    scopes = (
        (GridGeometry, "cell_to_xy", "sampling", False),
        (prm, "_candidates", "sampling", True),
        (multimodal, "_lattice", "sampling", True),
        (prm, "_nearby_pairs", "neighbor_discovery", True),
        (multimodal, "_nearby_pairs", "neighbor_discovery", True),
        (DeterministicWalkBuilder, "check_state", "candidate_validation", False),
        (multimodal, "check_fly_position", "candidate_validation", False),
        (DeterministicWalkBuilder, "check_motion", "edge_validation", False),
        (multimodal, "check_fly_motion", "edge_validation", False),
        (multimodal, "_staging_pairs", "transition_validation", True),
    )
    with ExitStack() as stack:
        for owner, name, phase, iterator in scopes:
            stack.enter_context(patch.object(owner, name, timed(phase, getattr(owner, name), iterator)))
        tick = perf_counter()
        repeated = generator()
        elapsed = perf_counter() - tick
    timings["other"] = max(0.0, elapsed - sum(timings.values()))
    assert repeated.graph == build.graph
    del repeated
    gc.collect()
    tracemalloc.start()
    try:
        repeated = generator()
        _, peak = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()
    assert repeated.graph == build.graph
    return {"profile_attributed_s": timings, "python_allocation_peak_bytes": peak}


def checkpoint_rows(path, *, repair=False):
    """Read complete checkpoint records, optionally discard an interrupted final write."""
    if not path.exists():
        return []
    data = path.read_bytes()
    if data and not data.endswith(b"\n"):
        data = data[:data.rfind(b"\n") + 1]
        if repair:
            with path.open("r+b") as stream:
                stream.truncate(len(data))
    return [json.loads(line) for line in data.splitlines()]


def run(args):
    """Run an interruptible matrix and commit each completed row to JSON lines."""
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    Path(".pytest_cache").mkdir(exist_ok=True)
    path = output / ("pilot_runs.jsonl" if args.pilot else "runs.jsonl")
    existing = {row["id"]: row for row in checkpoint_rows(path, repair=True)}
    if any(row.get("audit") and not row["audit"]["passed"] for row in existing.values()):
        print("The checkpoint contains an independent audit failure.")
        return 2
    cases = [case for case in scenarios()
             if (not args.pilot or case.name in PILOT_ROOMS)
             and (not args.corridor_sensitivity or case.name == "narrow_corridor")]
    settings = {
        "rooms": {case.name: asdict(case) for case in cases},
        "budgets": BUDGETS, "main_rooms": sorted(MAIN_ROOMS),
        "main_seeds": list(range(args.main_seeds)), "other_seeds": list(range(args.other_seeds)),
        "pilot": args.pilot, "corridor_sensitivity": args.corridor_sensitivity, "attach_m": ATTACH_M, "walk_neighbor_radius_m": WALK_RADIUS,
        "accepted_cap_multiplier": ACCEPTED_ATTEMPT_MULTIPLIER, "wall_seconds": args.wall_seconds,
        "python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
        "platform": platform.platform(),
        "cpu": next(line.split(":", 1)[1].strip() for line in Path("/proc/cpuinfo").read_text().splitlines()
                    if line.startswith("model name")),
        "visible_cpu_count": os.cpu_count(),
        "memory_total_kib": int(Path("/proc/meminfo").read_text().splitlines()[0].split()[1]),
    }
    settings_path = output / ("pilot_settings.json" if args.pilot else "settings.json")
    if settings_path.exists():
        saved = json.loads(settings_path.read_text(encoding="utf-8"))
        saved.setdefault("corridor_sensitivity", False)
        normalized = json.loads(json.dumps(settings))
        if any(saved.get(key) != value for key, value in normalized.items() if key != "wall_seconds"):
            raise ValueError("checkpoint settings differ; use a fresh output directory")
    atomic_json(settings_path, settings)
    deadline = perf_counter() + args.wall_seconds
    finished = 0
    for case in cases:
        world = case.to_world()
        points = probe_points(case)
        test_queries = queries(case, points)
        budgets = (("low",) if args.pilot else
                   ("medium",) if args.corridor_sensitivity else tuple(BUDGETS))
        targets = None
        for regime, level in [("attempt", name) for name in budgets] + (
            [] if args.pilot else [("accepted", "medium")]
        ):
            budget = BUDGETS[level]
            lattice = lattice_case(case, world, budget)
            if args.corridor_sensitivity:
                walk = replace(lattice.config.walk, node_stride_cells=1)
                lattice = replace(lattice, ground=replace(lattice.ground, settings=walk),
                                  config=replace(lattice.config, walk=walk))
            count = 1 if args.pilot else (
                args.main_seeds if case.name in MAIN_ROOMS and level == "medium" else args.other_seeds
            )
            jobs = [(LATTICE, None)] if regime == "attempt" else []
            if regime == "accepted" or not args.corridor_sensitivity:
                jobs.extend((method, seed) for seed in range(count) for method in METHODS[1:])
            for method, seed in jobs:
                key = f"{case.name}/{regime}/{level}/{method}/{seed}"
                if key in existing:
                    row = existing[key]
                else:
                    if perf_counter() >= deadline:
                        print(f"Time limit reached after {finished} new builds. Checkpoint saved.", flush=True)
                        return 3
                    build, metrics = measured_build(lattice if method == LATTICE else case, world,
                                                    method, seed, budget,
                                                    targets if regime == "accepted" else None)
                    audit = correctness(lattice if method == LATTICE else case, build) \
                        if method == LATTICE or seed == 0 else None
                    row = basic_record(build, case, metrics) | {
                        "id": key, "room": case.name, "regime": regime, "budget": level,
                        "method": method, "seed": seed,
                        "matched_target": targets if regime == "accepted" else None, "audit": audit,
                    }
                    if not audit or audit["passed"]:
                        row.update(evaluate(case, world, build, points, test_queries))
                        if (args.pilot or seed == 0 and level == "medium"
                                or args.corridor_sensitivity and method == LATTICE):
                            row.update(profile_build(world, build))
                        if method == LATTICE and level == "medium":
                            repeat_times = [metrics["generation_s"]]
                            for _ in range(2):
                                repeated, timing = measured_build(lattice, world, method, seed, budget)
                                assert repeated.graph == build.graph
                                repeat_times.append(timing["generation_s"])
                                del repeated
                            row["lattice_timing_repeat_s"] = repeat_times
                    with path.open("a", encoding="utf-8") as stream:
                        stream.write(json.dumps(row, allow_nan=False) + "\n")
                    del build
                    finished += 1
                    if finished % 20 == 0 or audit and not audit["passed"]:
                        print(f"{finished} saved | {key} | {metrics['total_s']:.3f}s", flush=True)
                    if audit and not audit["passed"]:
                        print(f"Independent audit failed for {key}", flush=True)
                        return 2
                if method == LATTICE and level == "medium":
                    targets = tuple(row["sampling"][f"{mode}_samples"]["unique_valid_positions"]
                                    for mode in ("walk", "fly"))
    print(f"Saved {finished} new structural builds to {path}", flush=True)
    return 0
