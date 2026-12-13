"""Small development-only preparation pilot for the ground comparison."""

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
from time import perf_counter

from scipy.ndimage import distance_transform_edt
from scipy.stats import binom
import numpy as np

from m4_planning_core.mission1_environments import environments
from m4_planning_core.prm_calibration import (
    estimate_ground_area, estimated_acceptance_probability, estimated_sampling_attempts,
    fit_shape_model, original_radius, solve_shape_radius, target_accepted_nodes,
)
from scripts.benchmark_mission1 import HEADING_PRM, run_trial


def sampling_plan(target, probability, hard_cap):
    """Plan against a stressed acceptance rate and expose the capped shortfall risk."""
    planned = .8 * probability
    expected = estimated_sampling_attempts(target, probability)
    lo, hi = min(target, hard_cap), hard_cap
    if target:
        while lo < hi:
            mid = (lo + hi) // 2
            if binom.cdf(target - 1, mid, planned) <= .05:
                hi = mid
            else:
                lo = mid + 1
    else:
        hi = 0
    return {"expected_attempts": expected, "attempt_cap": hi, "planned_probability": planned,
            "planned_shortfall_probability": float(binom.cdf(target - 1, hi, planned)) if target else 0.0}


def _calibrate(env):
    world = env.observed_world()
    tick = perf_counter()
    area = estimate_ground_area(world, env.config.walk, spacing_m=world.geometry.resolution_m / 2)
    shape = fit_shape_model(area)
    return area, shape, world.geometry.resolution_m, perf_counter() - tick


def _options(area, shape, method, strategy, resolution, clearance_span):
    if method in ("h4", "h8"):
        stride = 4
        if strategy == "adaptive":
            stride = max(1, math.floor(min(.50, clearance_span) / resolution))
        return {"node_stride_cells": stride}, {"clearance_span_proxy_m": clearance_span}
    probability = estimated_acceptance_probability(area.valid_area_m2, area.sampling_area_m2)
    target = 24 if strategy == "fixed" else target_accepted_nodes(area.valid_area_m2, .50)
    budget = sampling_plan(target, probability, 160)
    cap = 1.25
    degree = 6.0
    circle = original_radius(target, area.valid_area_m2, degree, max_radius_m=cap)
    planar = solve_shape_radius(shape, target, degree, max_radius_m=cap)
    radius = .8 if strategy == "fixed" else (planar.radius_m if planar.status == "ok" else cap)
    options = {"walk_target_positions": target, "walk_attempts": budget["attempt_cap"],
               "walk_neighbor_radius_m": radius}
    if method.endswith("_backfill"):
        options["walk_candidate_check_budget"] = 8
    return options, {"sampling_plan": budget, "p_estimate": probability, "valid_area_m2":area.valid_area_m2,
                     "target_candidate_degree": degree if strategy == "adaptive" else None,
                     "circle": asdict(circle), "shape": asdict(planar)}


def run(output):
    fixtures = {e.name: e for e in environments(splits=("development",))}
    jobs = {
        "open_room_development": [(m, "fixed") for m in ("h4", "h8", *HEADING_PRM)],
        "ramp_slope_development": [(m, strategy) for m in ("heading_uniform_radius", "heading_halton_radius")
                                   for strategy in ("fixed", "adaptive")],
        "corridor_above_development": [
            ("h4", "fixed"), ("h4", "adaptive"), ("h8", "adaptive"),
            ("heading_halton_backfill", "fixed"), ("heading_halton_backfill", "adaptive"),
        ],
        "solid_wall_development": [("heading_uniform_backfill", "fixed")],
        "partial_room_development": [("heading_halton_knn", "adaptive")],
    }
    output.mkdir(parents=True)
    passed = True
    with (output / "pilot.jsonl").open("x", encoding="utf-8") as stream:
        for name, trials in jobs.items():
            env = fixtures[name]
            area, shape, resolution, cold = _calibrate(env)
            tick = perf_counter()
            clearances = distance_transform_edt(np.pad(area.valid, 1), sampling=(area.dy_m, area.dx_m))[1:-1, 1:-1]
            span = 2 * float(np.quantile(clearances[area.valid], .25)) if area.valid.any() else 0.0
            cold += perf_counter() - tick
            for method, strategy in trials:
                tick = perf_counter()
                options, calibration = _options(area, shape, method, strategy, resolution, span)
                cached = perf_counter() - tick
                row = run_trial(env, method, options=options, ground_comparison=True)
                if method in HEADING_PRM:
                    target = options["walk_target_positions"]
                    calibration["accepted_target"] = target
                    calibration["spacing_m"] = .5 if strategy == "adaptive" else None
                    calibration["accepted_shortfall"] = max(0, target - row["physical_positions"])
                    calibration["target_reached"] = row["physical_positions"] == target
                    calibration["planar_degree_at_realized_n"] = shape.expected_degree(
                        row["physical_positions"], options["walk_neighbor_radius_m"])
                row.update(strategy=strategy, calibration=calibration,
                           cold_calibration_s=cold + cached if method in HEADING_PRM or strategy == "adaptive" else None,
                           cached_calibration_s=cached if method in HEADING_PRM or strategy == "adaptive" else None)
                stream.write(json.dumps(row, allow_nan=False) + "\n")
                stream.flush()
                passed &= row["passed"]
    return 0 if passed else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True, type=Path)
    raise SystemExit(run(parser.parse_args().output_dir))
