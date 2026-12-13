"""Run the Stage 6 synthetic comparison without changing graph generation."""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import gc
import hashlib
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np

from m4_planning_core import multimodal, prm
from m4_planning_core.analytic_geometry import check_point
from m4_planning_core.fly_validation import check_fly_position
from m4_planning_core.graph import MovementType, NodeMode
from m4_planning_core.graph_snapshot import GraphSnapshot
from m4_planning_core.room import load_room_config
from m4_planning_core.stage5_fixtures import make_prm_scenarios, prm_config
from m4_planning_core.test_rooms import make_ground_rooms
from m4_planning_core.walk_graph import DeterministicWalkBuilder
from scripts.audit_stage4_multimodal import _xyz
from scripts.audit_stage5_prm import LATTICE, sampling_counts

METHODS = (LATTICE, *prm.PrmMethod)
BUDGETS = {"low": (40, 56), "medium": (80, 96), "high": (128, 152)}
MAIN_ROOMS = {"solid_wall", "ground_only", "narrow_corridor"}
ATTACH_M = {NodeMode.WALK: 0.80, NodeMode.FLY: 1.10}
WALK_RADIUS = 0.80
PILOT_ROOMS = {"solid_wall", "ground_only", "narrow_corridor"}
ACCEPTED_ATTEMPT_MULTIPLIER = 4
DEFAULT_OUTPUT = Path("artifacts/stage_6_benchmark")


def scenarios():
    doorway = load_room_config(Path("config/room.yaml"))
    base = make_prm_scenarios(doorway)
    terrains = [
        replace(base[4], name=room.name, ground=room,
                config=replace(base[4].config, walk=room.settings))
        for room in make_ground_rooms(doorway) if room.name in {"raised_platform", "ramp"}
    ]
    return (*base, *terrains)


def lattice_case(case, world, budget):
    """Choose the closest candidate counts within the common WALK radius bound."""
    walk_budget, fly_budget = budget
    grid = world.geometry
    stride_limit = max(1, int(WALK_RADIUS / (math.sqrt(2) * grid.resolution_m)))
    stride = min(range(1, stride_limit + 1), key=lambda step: (
        abs(math.ceil(grid.rows / step) * math.ceil(grid.cols / step) - walk_budget), step,
    ))
    walk = replace(case.config.walk, node_stride_cells=stride)
    spacing = case.config.fly_spacing_m
    if world.airspace is not None:
        geometry = world.airspace.geometry
        choices = (index / 100 for index in range(50, 171))
        spacing = min(choices, key=lambda step: (
            abs(math.prod(sum(1 for _ in multimodal._axis_samples(lo, hi, step))
                          for lo, hi in zip(geometry.origin_xyz_m, geometry.upper_xyz_m))
                - fly_budget), abs(step - case.config.fly_spacing_m), step,
        ))
    return replace(case, ground=replace(case.ground, settings=walk),
                   config=replace(case.config, walk=walk, fly_spacing_m=spacing),
                   reachability_xyz=None, asymmetric_walk_xyz=None)


def calibrate(case, world, method, seed, targets, budget):
    """Find the first prefix reaching each unique-node target, within a fixed cap."""
    walk_seed, fly_seed = np.random.SeedSequence(seed).spawn(2)
    grid = world.geometry
    origin = (grid.origin_x_m, grid.origin_y_m)
    upper = (origin[0] + grid.cols * grid.resolution_m, origin[1] + grid.rows * grid.resolution_m)
    checker = DeterministicWalkBuilder(case.config.walk)
    geometry = world.airspace.geometry if world.airspace is not None else None

    def prefix(target, cap, points, valid):
        seen = set()
        if target:
            for index, point in enumerate(points, 1):
                if valid(point):
                    seen.add(point)
                if len(seen) == target:
                    return index
            return cap
        return 0

    walk_cap, fly_cap = (ACCEPTED_ATTEMPT_MULTIPLIER * max(n, t) for n, t in zip(budget, targets))
    walk = prefix(targets[0], walk_cap,
                  prm._candidates(method, walk_cap, walk_seed, origin, upper),
                  lambda p: checker.check_state(world, *p).valid)
    fly = 0 if geometry is None else prefix(
        targets[1], fly_cap,
        prm._candidates(method, fly_cap, fly_seed, geometry.origin_xyz_m, geometry.upper_xyz_m),
        lambda p: check_fly_position(world, p, case.config.fly_clearance_m).valid,
    )
    return walk, fly


def _memory_status():
    wanted = {"VmRSS", "VmHWM"}
    return {key: int(value.split()[0]) * 1024
            for line in Path("/proc/self/status").read_text().splitlines()
            for key, _, value in [line.partition(":")] if key in wanted}


def measured_build(case, world, method, seed, budget, targets=None):
    """Build once and measure unprofiled time and incremental process RSS."""
    gc.collect()
    Path("/proc/self/clear_refs").write_text("5\n")
    before = _memory_status()["VmRSS"]
    tick = perf_counter()
    attempts = calibrate(case, world, method, seed, targets, budget) if targets else budget
    calibrated = perf_counter()
    if method == LATTICE:
        config = case.config
        build = multimodal.build_multimodal_graph(world, config)
    else:
        config = replace(prm_config(case, walk_attempts=attempts[0], fly_attempts=attempts[1],
                                    seed=seed), walk_neighbor_radius_m=WALK_RADIUS)
        build = prm.build_prm_graph(world, config, method)
    done = perf_counter()
    peak = _memory_status()["VmHWM"]
    return build, {
        "generation_s": done - calibrated, "calibration_s": calibrated - tick,
        "total_s": done - tick, "peak_process_rss_bytes": peak,
        "baseline_process_rss_bytes": before, "peak_incremental_rss_bytes": max(0, peak - before),
        "calibration_state_checks": list(attempts) if targets else [0, 0],
        "settings": config.settings(),
    }


def snapshot_metrics(build, room):
    with TemporaryDirectory(dir=".pytest_cache") as temporary:
        path = Path(temporary) / "graph.json"
        build.snapshot(graph_revision=1, map_id=room, map_revision=1).save(path)
        raw = path.read_bytes()
        assert GraphSnapshot.load(path).to_graph() == build.graph
        return {"bytes": len(raw), "sha256": hashlib.sha256(raw).hexdigest()}


def atomic_json(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def basic_record(build, case, metrics):
    counts = Counter(edge.movement_type for edge in build.graph.edges.values())
    return metrics | {
        "sampling": sampling_counts(build),
        "edge_counts": {mode.value: counts[mode] for mode in MovementType},
        "mean_out_degree": len(build.graph.edges) / max(1, len(build.graph.nodes)),
        "snapshot": snapshot_metrics(build, case.name),
    }


def main():
    from scripts.benchmark_stage6_analysis import run
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--corridor-sensitivity", action="store_true",
                        help="Use the narrow corridor's native stride-1 lattice as the matched reference")
    parser.add_argument("--main-seeds", type=int, default=30)
    parser.add_argument("--other-seeds", type=int, default=3)
    parser.add_argument("--wall-seconds", type=float, default=1200.0,
                        help="Stop cleanly between builds after this many seconds")
    args = parser.parse_args()
    if args.pilot and args.corridor_sensitivity:
        parser.error("choose either the pilot or corridor sensitivity")
    if args.corridor_sensitivity and args.output_dir == DEFAULT_OUTPUT:
        args.output_dir = DEFAULT_OUTPUT / "corridor_sensitivity"
    if not 1 <= args.other_seeds <= args.main_seeds <= 100 or args.wall_seconds <= 0:
        parser.error("require 1 <= other seeds <= main seeds <= 100 and a positive time limit")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
