"""Resumable paired ground optimization, with separate coarse/refinement panels."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import statistics
from time import perf_counter

import numpy as np
import scipy
from scipy.ndimage import distance_transform_edt

from m4_planning_core.heading_reference import snapshot_safety
from m4_planning_core.mission1_environments import environments
from m4_planning_core.prm_calibration import (
    estimate_ground_area, estimated_acceptance_probability, fit_shape_model, original_radius,
    solve_shape_radius, target_accepted_nodes,
)
from scripts.benchmark_mission1 import HEADING_PRM, run_trial
from scripts.benchmark_mission3a import sampling_plan


METHODS = ("h4", "h8", *HEADING_PRM)
STRATEGIES = ("fixed", "adaptive")
COARSE = ("open_room_development", "clutter_optimization", "doorway_above_development",
          "maze_bottleneck_dead_end_optimization", "ramp_slope_development", "partial_room_optimization")
REFINE = ("open_room_optimization", "corridor_above_optimization", "multiroom_development",
          "uneven_surface_optimization", "maze_bottleneck_dead_end_development", "solid_wall_optimization")
COARSE_SEEDS = (7, 19)
REFINE_SEEDS = (11, 29)
HARD_CAP = 384
HERE = Path(__file__).resolve().parents[1]


def signature(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def profiles(method, strategy):
    if method in ("h4", "h8"):
        if strategy == "fixed":
            return [{"stride": i} for i in (1, 2, 3, 4)]
        return [{"stride": stride, "span_factor": factor}
                for stride, factor in ((2, .75), (3, 1.), (4, .75), (4, 1.5))]
    # Paired joint screening points spanning density, reach, and neighbor work.
    if strategy == "fixed":
        base = [(24, .80), (40, 1.00), (64, .625), (96, 1.00), (40, 1.25), (64, .80)]
        rows = [{"n": n, "radius": r} for n, r in base]
    else:
        base = [(.625, 4, 1.0), (.5, 8, 1.25), (.375, 6, .8),
                (.375, 12, 1.25), (.625, 8, 1.25), (.5, 6, 1.0)]
        rows = [{"spacing": s, "degree": d, "cap": cap} for s, d, cap in base]
    for row, k, factor in zip(rows, (3, 4, 4, 8, 6, 6), (1, 2, 3, 2, 3, 1), strict=True):
        if not method.endswith("_radius"):
            row["k"] = k
        if method.endswith("_backfill"):
            row["budget"] = factor * k
    return rows


def context(env, world, *, checker=None, previous=None):
    tick = perf_counter()
    res = world.geometry.resolution_m
    area = estimate_ground_area(world, env.config.walk, spacing_m=res / 2, checker=checker)
    if previous is not None and np.array_equal(previous[0].valid, area.valid):
        return previous[0], previous[1], res, previous[3], perf_counter() - tick
    shape = fit_shape_model(area)
    mask = area.valid
    distances = distance_transform_edt(np.pad(mask, 1), sampling=(area.dy_m, area.dx_m))[1:-1, 1:-1]
    span = 2 * float(np.quantile(distances[mask], .25)) if mask.any() else 0.0
    return area, shape, res, span, perf_counter() - tick


def resolve(method, profile, calibration):
    area, shape, res, span, _ = calibration
    if method in ("h4", "h8"):
        stride = profile["stride"]
        if "span_factor" in profile:
            stride = max(1, min(stride, math.floor(profile["span_factor"] * span / res)))
        return {"node_stride_cells": stride}, {"span_m": span, "spacing_m": stride * res}
    p = estimated_acceptance_probability(area.valid_area_m2, area.sampling_area_m2)
    if "n" in profile:
        n, r = profile["n"], profile["radius"]
        report = {}
    else:
        n = target_accepted_nodes(area.valid_area_m2, profile["spacing"])
        cap, degree = profile["cap"], profile["degree"]
        if "k" in profile:
            degree = min(12, max(profile["k"], min(degree, 2 * profile["k"])))
        circle = original_radius(n, area.valid_area_m2, degree, max_radius_m=cap)
        planar = solve_shape_radius(shape, n, degree, max_radius_m=cap)
        r = planar.radius_m if planar.status == "ok" else cap
        report = {"circle": asdict(circle), "shape": asdict(planar), "target_candidate_degree": degree}
    budget = sampling_plan(n, p, HARD_CAP)
    options = {"walk_target_positions": n, "walk_attempts": budget["attempt_cap"],
               "walk_neighbor_radius_m": r}
    if "k" in profile:
        options["walk_max_candidate_neighbors"] = profile["k"]
    if "budget" in profile:
        options["walk_candidate_check_budget"] = profile["budget"]
    return options, report | {"sampling_plan": budget, "p_estimate": p,
                              "valid_area_m2": area.valid_area_m2, "accepted_target": n}


def recover_records(path):
    if not path.exists():
        return []
    records = []
    with path.open("rb+") as stream:
        while True:
            offset = stream.tell()
            line = stream.readline()
            if not line:
                break
            if not line.endswith(b"\n"):
                stream.truncate(offset)
                break
            records.append(json.loads(line))
    return records


def run_fixture(task):
    path, phase, env_name, assignments, seeds = task
    env = next(e for e in environments(splits=("development", "optimization")) if e.name == env_name)
    world = env.observed_world()
    calibration = context(env, world)
    safety = snapshot_safety(env, world)
    rows = recover_records(path)
    finished = {row["job_id"] for row in rows}
    effective = {row["effective_id"]: row for row in rows if "error" not in row}
    resolved = {}
    # Group common sample prefixes across policies by seed.
    with path.open("a", encoding="utf-8") as stream:
        for seed in seeds:
            for method, strategy, profile in assignments:
                if method not in HEADING_PRM and seed != seeds[0]:
                    continue
                profile_id = signature(profile)[:16]
                job_id = signature((phase, env_name, method, strategy, profile_id, seed))
                if job_id in finished:
                    continue
                key = (method, profile_id)
                if key not in resolved:
                    tick = perf_counter()
                    options, diagnostics = resolve(method, profile, calibration)
                    resolved[key] = options, diagnostics, perf_counter() - tick
                options, diagnostics, decision_s = resolved[key]
                effective_id = signature((env_name, method, seed, options))
                prior = effective.get(effective_id)
                if prior is not None:
                    row = prior.copy() | {"reused_from": prior["job_id"]}
                else:
                    profile_memory = phase == "profile"
                    try:
                        row = run_trial(env, method, options=options, seed=seed, ground_comparison=True,
                                        observed_world=world, safety=safety, profile_memory=profile_memory)
                    except Exception as exc:
                        row = {"passed": False, "error": f"{type(exc).__name__}: {exc}", "queries": [],
                               "environment": env_name, "split": env.split, "algorithm": method}
                extra = diagnostics.copy()
                n = options.get("walk_target_positions")
                if n is not None and "physical_positions" in row:
                    accepted = row["physical_positions"]
                    extra.update(accepted_shortfall=max(0, n - accepted),
                                 planar_degree_at_realized_n=calibration[1].expected_degree(
                                     accepted, options["walk_neighbor_radius_m"]))
                row.update(phase=phase, strategy=strategy, profile=profile, profile_id=profile_id,
                           seed=seed, job_id=job_id, effective_id=effective_id, options=options,
                           calibration=extra, cold_calibration_s=calibration[-1] + decision_s,
                           cached_calibration_s=decision_s)
                stream.write(json.dumps(row, allow_nan=False) + "\n")
                stream.flush()
                os.fsync(stream.fileno())
                rows.append(row)
                if "error" not in row:
                    effective.setdefault(effective_id, row)
    return rows


def phase_rows(output, phase, panel, assignments, seeds, workers):
    tasks = [(output / f"{phase}_{env}.jsonl", phase, env, assignments, seeds) for env in panel]
    if workers == 1:
        return [row for task in tasks for row in run_fixture(task)]
    with ProcessPoolExecutor(max_workers=min(workers, len(panel))) as executor:
        return [row for rows in executor.map(run_fixture, tasks) for row in rows]


def summarize(rows):
    by_profile = {}
    for r in rows:
        key = r["algorithm"], r["strategy"], r["profile_id"]
        by_profile.setdefault(key, []).append(r)
    summaries = []
    for (method, strategy, profile_id), group in sorted(by_profile.items()):
        distances, turns, hits, feasible = [], [], [], []
        for row in group:
            for q in row["queries"]:
                if q["expected"] != "feasible":
                    continue
                case = f'{row["environment"]}:{row["seed"]}:{q["name"]}'
                feasible.append(case)
                if q.get("reachable"):
                    hits.append(case)
                    distances.append(q["routes"]["distance"]["path_length_m"])
                    turns.append(q["routes"]["rotation"]["rotation_rad"])
        safe = all(r["passed"] for r in group)
        median = lambda field: statistics.median(r[field] for r in group) if safe else None
        summaries.append({"algorithm": method, "strategy": strategy, "profile_id": profile_id,
                          "profile": group[0]["profile"], "runs": len(group),
                          "safe": safe, "passed_runs": sum(r["passed"] for r in group),
                          "feasible_queries": len(feasible), "reached": len(hits), "reach_cases": sorted(hits),
                          "distance_median": statistics.median(distances) if distances else None,
                          "rotation_median": statistics.median(turns) if turns else None,
                          "cpu_median": median("graph_cpu_s"), "bytes_median": median("retained_graph_bytes"),
                          "shortfall_runs": sum(bool(r["calibration"].get("accepted_shortfall")) for r in group)})
    return summaries


def rank(row):
    metrics = ("distance_median", "rotation_median", "cpu_median", "bytes_median")
    return (not row["safe"], -row["reached"],
            *(row[field] if row[field] is not None else math.inf for field in metrics), row["profile_id"])


def tradeoffs(group):
    metrics = ("distance_median", "rotation_median", "cpu_median", "bytes_median")
    eligible = [r for r in group if r["safe"]]
    front = []
    for r in eligible:
        vector = tuple(r[f] if r[f] is not None else math.inf for f in metrics)
        dominated = False
        for other in eligible:
            # Compare quality on identical reached query panels.
            if other["reach_cases"] != r["reach_cases"]:
                continue
            candidate = tuple(other[f] if other[f] is not None else math.inf for f in metrics)
            if candidate != vector and all(x <= y for x, y in zip(candidate, vector, strict=True)):
                dominated = True
                break
        if not dominated:
            front.append(r)
    return sorted(front, key=rank)


def refinement(method, strategy, group):
    chosen = sorted(group, key=rank)[:2]
    anchor = chosen[0]["profile"]
    result = [r["profile"] for r in chosen]
    if method in ("h4", "h8"):
        if strategy == "adaptive":
            result += [anchor | {"span_factor": round(anchor["span_factor"] * f, 3)} for f in (.85, 1.2)]
    else:
        for sign in (-1, 1):
            if strategy == "fixed":
                n = min(112, max(20, anchor["n"] + sign * 8))
                radius = round(min(1.30, max(.60, anchor["radius"] + sign * .075)), 3)
                profile = anchor | {"n": n, "radius": radius}
            else:
                spacing = round(min(.66, max(.35, anchor["spacing"] - sign * .05)), 3)
                degree = min(12, max(4, anchor["degree"] + 2 * sign))
                cap = round(min(1.30, max(.75, anchor["cap"] + sign * .075)), 3)
                profile = anchor | {"spacing": spacing, "degree": degree, "cap": cap}
            if "k" in profile:
                profile["k"] = max(2, min(9, anchor["k"] + sign))
            if "budget" in profile:
                profile["budget"] = max(profile["k"], min(24, anchor["budget"] + 2 * sign))
            result.append(profile)
    return list({signature(row): row for row in result}.values())


def groups(summary):
    for method in METHODS:
        for strategy in STRATEGIES:
            yield method, strategy, [r for r in summary if (r["algorithm"], r["strategy"]) == (method, strategy)]


def write_json(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def run(output, workers):
    output.mkdir(exist_ok=True, parents=True)
    manifest = {
        "python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
        "coarse": COARSE, "refinement": REFINE, "coarse_seeds": COARSE_SEEDS,
        "refinement_seeds": REFINE_SEEDS, "hard_attempt_cap": HARD_CAP,
        "source": {str(p.relative_to(HERE)): hashlib.sha256(p.read_bytes()).hexdigest()
                   for p in sorted((HERE / "m4_planning_core").glob("*.py")) +
                   [Path(__file__), HERE / "scripts/benchmark_mission1.py", HERE / "scripts/benchmark_mission3a.py"]},
    }
    path = output / "manifest.json"
    if path.exists() and signature(json.loads(path.read_text())) != signature(manifest):
        raise ValueError("campaign manifest changed. Use the recorded source or a new output directory")
    write_json(path, manifest)
    first = [(m, s, p) for m in METHODS for s in STRATEGIES for p in profiles(m, s)]
    coarse = summarize(phase_rows(output, "coarse", COARSE, first, COARSE_SEEDS, workers))
    write_json(output / "coarse_coverage.json", coarse)
    print("Coarse phase complete", flush=True)
    second = [(m, s, p) for m, s, group in groups(coarse) for p in refinement(m, s, group)]
    refined = summarize(phase_rows(output, "refinement", REFINE, second, REFINE_SEEDS, workers))
    write_json(output / "refinement_coverage.json", refined)
    selected = []
    for method, strategy, group in groups(refined):
        front = tradeoffs(group)
        if not front:
            selected.append({"algorithm": method, "strategy": strategy, "recommended": None, "alternatives": []})
            continue
        champion, *alternatives = front
        selected.append({"algorithm": method, "strategy": strategy, "recommended": champion,
                         "alternatives": alternatives})
    write_json(output / "selected.json", selected)
    print("Refinement complete", flush=True)
    chosen = [(r["algorithm"], r["strategy"], r["recommended"]["profile"])
              for r in selected if r["recommended"] is not None]
    phase_rows(output, "profile", ("clutter_optimization",), chosen, (11,), 1)
    return int(len(chosen) != len(METHODS) * len(STRATEGIES))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--workers", type=int, default=6)
    args = parser.parse_args()
    raise SystemExit(run(args.output_dir, args.workers))
