"""Budgeted comparison of frozen ground profiles with resumable fixture journals."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import hashlib
import json
import os
from pathlib import Path
import platform
from time import perf_counter

import numpy as np
import scipy

from m4_planning_core.graph import MovementType
from m4_planning_core.heading_reference import snapshot_safety
from m4_planning_core.mission1_environments import environments
from scripts.benchmark_mission1 import HEADING_PRM, run_trial
from scripts.optimize_ground_mission3b import METHODS, context, recover_records, resolve, signature, write_json


ROOT = Path(__file__).resolve().parents[1]
HISTORY = Path("artifacts/mission_3b_ground")
MAX_BUILDS = 600
# Grouped development and optimization snapshots. Each applicable family is represented.
PANEL = {
    "open_room_optimization": (11, 29),
    "clutter_development": (43, 59),
    "solid_wall_development": (43, 59),
    "doorway_above_optimization": (43, 59),
    "corridor_above_development": (43, 59),
    "corridor_at_optimization": (43, 59),
    "multiroom_optimization": (43, 59),
    "maze_bottleneck_dead_end_development": (11, 29, 43),
    "maze_bottleneck_dead_end_optimization": (7, 19, 59),
    "disconnected_optimization": (43, 59),
    "ramp_slope_development": (7, 19),
    "ramp_slope_steep_optimization": (43, 59),
    "steps_rough_optimization": (43, 59),
    "uneven_surface_development": (43, 59),
    "raised_platform_optimization": (43, 59),
    "partial_room_development": (43, 59),
    "progressive_discovery_1_optimization": (43, 59),
    "expanding_mapped_area_2_optimization": (43, 59),
    "dynamic_obstacle_1_optimization": (43, 59),
    "blocked_reopened_1_development": (43, 59),
    "flight_assisted_optimization": (43, 59),
}
ALTERNATIVE_PANEL = ("corridor_above_development", "multiroom_optimization")
PEAK_CASE = "corridor_above_development"
PEAK_METHODS = ("h4", "h8", "heading_uniform_knn", "heading_halton_radius", "heading_halton_backfill")


def fixtures():
    return {e.name: e for e in environments(splits=("development", "optimization"))
            if any(q.moves and all(m is MovementType.WALK for m in q.moves) for q in e.queries)}


def ground_world(env):
    world = env.observed_world()
    return world if world.airspace is None else replace(world, airspace=None)


def identity(env, world):
    digest = hashlib.sha256(signature(asdict(env)).encode())
    for array in (world.occupancy, world.elevation_m):
        contiguous = np.ascontiguousarray(array)
        digest.update(repr((contiguous.shape, contiguous.dtype.str)).encode())
        digest.update(contiguous.tobytes())
    return digest.hexdigest()


def source_hashes():
    paths = sorted((ROOT / "m4_planning_core").glob("*.py"))
    paths += [ROOT / "scripts" / n for n in ("benchmark_mission1.py", "optimize_ground_mission3b.py",
              "benchmark_mission3a.py", "benchmark_stage8_knn.py", "benchmark_stage6_analysis.py",
              "compare_ground_mission3c.py")]
    return {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}


def historical():
    index = {}
    prior = json.loads((HISTORY / "manifest.json").read_text())
    actual = source_hashes()
    for path, digest in prior["source"].items():
        actual_digest = actual.get(path)
        if actual_digest is None:
            actual_digest = hashlib.sha256((ROOT / path).read_bytes()).hexdigest()
        if actual_digest != digest:
            raise ValueError(f"historical source mismatch: {path}")
    if (prior["python"], prior["numpy"], prior["scipy"]) != (
            platform.python_version(), np.__version__, scipy.__version__):
        raise ValueError("historical library versions differ")
    for path in sorted(HISTORY.rglob("*.jsonl")):
        for line_number, line in enumerate(path.read_text().splitlines(), 1):
            row = json.loads(line)
            if (row.get("split") not in ("development", "optimization") or "options" not in row
                    or "job_id" not in row or "error" in row or not row.get("passed")
                    or not all("routes" in q or q.get("status") == "not_applicable" for q in row["queries"])):
                continue
            seed = row["seed"] if row["algorithm"] in HEADING_PRM else None
            key = signature((row["environment"], row["algorithm"], seed, row["options"]))
            # Prefer an original measurement over an effective duplicate.
            quality = ("reused_from" in row, row.get("peak_bytes") is None)
            if key not in index or quality < index[key][0]:
                index[key] = quality, {"path": str(path), "line": line_number, "job_id": row["job_id"],
                                       "record_hash": signature(row), "measurement_seed": row["seed"]}
    return {key: item for key, (_, item) in index.items()}


def choose_alternative(group):
    pool = group["alternatives"]
    if not pool:
        return None
    # Favor small retained size among finalists with full or near-full reach.
    high = max(row["reached"] / max(1, row["feasible_queries"]) for row in pool)
    viable = [r for r in pool if r["reached"] / max(1, r["feasible_queries"]) >= high - .1]
    return min(viable, key=lambda r: (r["cpu_median"], r["bytes_median"], r["profile_id"]))["profile"]


def check_frozen(selected):
    profiles = {(r["algorithm"], r["strategy"]): r["recommended"]["profile"] for r in selected}
    if len(selected) != 16 or set(profiles) != {(m, s) for m in METHODS for s in ("fixed", "adaptive")}:
        raise ValueError("sixteen unique recommendations are required")
    expected = {
        ("heading_uniform_radius", "adaptive"): {"spacing": .35, "degree": 16, "cap": 1.3},
        ("heading_uniform_knn", "fixed"): {"n": 96, "radius": 1., "k": 9},
        ("heading_uniform_knn", "adaptive"): {"spacing": .4, "degree": 12, "cap": 1.3, "k": 8},
        ("heading_uniform_backfill", "fixed"): {"n": 96, "radius": 1., "k": 9, "budget": 16},
        ("heading_uniform_backfill", "adaptive"): {"spacing": .4, "degree": 12, "cap": 1.3, "k": 8, "budget": 20},
    }
    if any(profiles[key] != value for key, value in expected.items()):
        raise ValueError("updated uniform recommendations do not match the approved checkpoint")


def plan(output):
    files = fixtures()
    if {files[k].family for k in PANEL} != {e.family for e in files.values()}:
        raise ValueError("a family with WALK queries is missing from the comparison")
    selected_path = HISTORY / "selected.json"
    selected = json.loads(selected_path.read_text())
    check_frozen(selected)
    past = historical()
    jobs, snapshots = [], {}
    for name, seeds in PANEL.items():
        env = files[name]
        world = ground_world(env)
        cal = context(env, world)
        digest = identity(env, world)
        snapshots[name] = {"digest": digest, "family": env.family, "split": env.split,
                           "valid_area_m2": cal[0].valid_area_m2, "shape_span_m": cal[3],
                           "query_names": [q.name for q in env.queries],
                           "walk_queries": [q.name for q in env.queries if all(m is MovementType.WALK for m in q.moves)]}
        assignments = [(r["algorithm"], r["strategy"], "recommended", r["recommended"]["profile"]) for r in selected]
        if name in ALTERNATIVE_PANEL:
            assignments += [(r["algorithm"], r["strategy"], "alternative", alt) for r in selected
                            if (alt := choose_alternative(r)) is not None]
        for method, strategy, role, profile in assignments:
            options, details = resolve(method, profile, cal)
            if method == "heading_uniform_radius" and strategy == "adaptive" and role == "recommended":
                if details["target_candidate_degree"] != 16:
                    raise ValueError("the resolved adaptive radius target must remain degree 16")
            for seed in (seeds if method in HEADING_PRM else (None,)):
                key = signature((name, method, seed, options))
                job = {"environment": name, "algorithm": method, "strategy": strategy, "role": role,
                       "profile": profile, "options": options, "seed": seed, "effective_id": key,
                       "snapshot_digest": digest,
                       "job_id": signature((name, method, strategy, role, seed, profile))}
                jobs.append(job | {"reuse": past.get(key)})
    new = len({r["effective_id"] for r in jobs if r["reuse"] is None})
    if new > MAX_BUILDS:
        raise ValueError(f"{new} new builds exceeds {MAX_BUILDS}")
    profiles = [r for r in jobs if r["environment"] == PEAK_CASE and r["algorithm"] in PEAK_METHODS
                and (r["seed"] is None or r["seed"] == PANEL[PEAK_CASE][0])]
    profile_jobs = list({r["effective_id"]: r for r in profiles}.values())
    data = {"sources": source_hashes(), "versions": [platform.python_version(), np.__version__, scipy.__version__],
            "selected_sha256": hashlib.sha256(selected_path.read_bytes()).hexdigest(),
            "budget": MAX_BUILDS, "new_timed_build_ceiling": new, "panel": PANEL,
            "applicable_fixtures": list(files), "unrun_fixtures": sorted(set(files) - set(PANEL)),
            "snapshots": snapshots, "jobs": jobs, "peak_jobs": profile_jobs}
    path = output / "manifest.json"
    if path.exists() and signature(json.loads(path.read_text())) != signature(data):
        raise ValueError("comparison manifest differs; use an empty directory for a different campaign")
    write_json(path, data)
    print(f"{len(jobs)} rows planned; {new} new timed builds at most; {len(profile_jobs)} separate peak profiles.", flush=True)


def read_historical(ref):
    lines = Path(ref["path"]).read_text().splitlines()
    row = json.loads(lines[ref["line"] - 1])
    if row["job_id"] != ref["job_id"] or signature(row) != ref["record_hash"]:
        raise ValueError("historical record no longer matches the manifest")
    return row


def verify_options(row, job):
    params = row["parameters"]
    settings = params["walk"] if job["algorithm"] in ("h4", "h8") else params
    if any(settings[k] != v for k, v in job["options"].items()):
        raise ValueError("builder settings do not match the resolved frozen options")
    if job["algorithm"] in HEADING_PRM and params["walk_backfill"] != job["algorithm"].endswith("_backfill"):
        raise ValueError("incorrect candidate policy")
    if job["seed"] is not None and params["seed"] != job["seed"]:
        raise ValueError("incorrect PRM seed")


def run_fixture(task):
    path, jobs, peak = task
    env = fixtures()[jobs[0]["environment"]]
    setup = perf_counter()
    world = ground_world(env)
    map_s = perf_counter() - setup
    digest = identity(env, world)
    cal = context(env, world)
    cache = snapshot_safety(env, world)
    rows = recover_records(path)
    completed = {r["job_id"] for r in rows}
    effective = {r["effective_id"]: r for r in rows if not r.get("error")}
    with path.open("a", encoding="utf-8") as stream:
        for job in jobs:
            if job["snapshot_digest"] != digest:
                raise ValueError("observed snapshot changed")
            if job["job_id"] in completed:
                continue
            tick = perf_counter()
            options, details = resolve(job["algorithm"], job["profile"], cal)
            decision = perf_counter() - tick
            if options != job["options"]:
                raise ValueError("resolved profile differs from manifest")
            prior = job["reuse"] if not peak else None
            seed = 7 if job["seed"] is None else job["seed"]
            measurement = "new"
            parent = None
            if not peak and job["effective_id"] in effective:
                parent = effective[job["effective_id"]]
                row = parent.copy()
                measurement = "equivalent"
            elif prior is not None:
                row = read_historical(prior)
                measurement = "historical"
            else:
                try:
                    row = run_trial(env, job["algorithm"], seed=seed, options=options, ground_comparison=True,
                                    profile_memory=peak, observed_world=world, safety=cache)
                    row.update(mapping_s=map_s, cold_calibration_s=cal[-1] + decision,
                               cached_calibration_s=decision)
                except Exception as exc:
                    row = {"passed": False, "queries": [], "error": f"{type(exc).__name__}: {exc}"}
            if "error" not in row:
                verify_options(row, job)
                if tuple(q["name"] for q in row["queries"]) != tuple(q.name for q in env.queries):
                    raise ValueError("comparison query list changed")
                if (target := options.get("walk_target_positions")) is not None:
                    details.update(accepted_shortfall=max(0, target-row["physical_positions"]),
                                   planar_degree_at_realized_n=cal[1].expected_degree(
                                       row["physical_positions"], options["walk_neighbor_radius_m"]))
            row.update(job, split=env.split, family=env.family, measurement=measurement, calibration=details,
                       valid_area_m2=cal[0].valid_area_m2, peak_profile=peak,
                       equivalent_job_id=parent["job_id"] if parent else None)
            stream.write(json.dumps(row, allow_nan=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())
            if not row.get("error"):
                effective.setdefault(job["effective_id"], row)
    return path.name


def run(output, workers, peak=False):
    data = json.loads((output / "manifest.json").read_text())
    if (data["sources"] != source_hashes() or data["selected_sha256"] !=
            hashlib.sha256((HISTORY / "selected.json").read_bytes()).hexdigest()):
        raise ValueError("code or frozen recommendations have changed since planning")
    groups = defaultdict(list)
    for job in data["peak_jobs" if peak else "jobs"]:
        groups[job["environment"]].append(job)
    tasks = [(output / f"{'peak' if peak else 'trial'}_{name}.jsonl", jobs, peak) for name, jobs in groups.items()]
    if peak:
        for task in tasks:
            run_fixture(task)
    else:
        with ProcessPoolExecutor(max_workers=workers) as pool:
            list(pool.map(run_fixture, tasks))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("plan", "run", "peak"))
    parser.add_argument("--output", type=Path, default=Path("artifacts/mission_3c_1"))
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.phase == "plan":
        plan(args.output)
    elif args.phase == "run":
        run(args.output, args.workers)
    else:
        run(args.output, 1, peak=True)
