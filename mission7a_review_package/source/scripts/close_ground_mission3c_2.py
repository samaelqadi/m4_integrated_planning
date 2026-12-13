"""Small ground closure comparison with symmetric publication and memory scope."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from gc import get_referents
import hashlib
import json
from pathlib import Path
from sys import getsizeof
from time import perf_counter, process_time
import tracemalloc
from types import MappingProxyType

import numpy as np

from m4_planning_core.incremental_ground import GroundMaintainer, Update, UpdateWork
from m4_planning_core.mission1_environments import environments
from scripts.benchmark_incremental_ground import BASE, append, publication_matches, verify_ids, world_digest
from scripts.benchmark_mission1 import _build, _ground_settings, evaluate_trial
from scripts.optimize_ground_mission3b import context, recover_records, resolve, signature, write_json


CANDIDATES = (("heading_halton_radius", "adaptive"), ("heading_halton_backfill", "adaptive"), ("h4", "fixed"))
SEED = 43
OUTPUT = Path("artifacts/mission_3c_2/closure")


def retained_bytes(*roots):
    """CPython object graph estimate, visiting shared objects and buffers once."""
    visited = set()

    def size(obj):
        if obj is None or id(obj) in visited:
            return 0
        visited.add(id(obj))
        total = getsizeof(obj)
        if isinstance(obj, np.ndarray):
            # getsizeof includes data only for an owning ndarray.
            return total + size(obj.base)
        if isinstance(obj, MappingProxyType):
            return total + sum(size(v) for v in get_referents(obj))
        if isinstance(obj, dict):
            return total + sum(size(k) + size(v) for k, v in obj.items())
        if isinstance(obj, (list, tuple, set, frozenset)):
            return total + sum(map(size, obj))
        if hasattr(obj, "__dataclass_fields__"):
            return total + size(vars(obj))
        return total

    return sum(map(size, roots))


def retained(planner):
    # Both paths retain their current map, settings, native and published
    # graphs, and active ID registries. Include any persistent update caches.
    return retained_bytes(planner._world, planner._walk, planner._current, planner._state_ids,
                          planner._edge_ids, planner._next_state, planner._next_edge, planner._context,
                          planner._entries, planner._prefix, planner._candidate_index)


def frames():
    all_envs = list(environments(splits=("development",)))
    cases = [e for e in all_envs if e.replay == "blocked_reopened_development"]
    cases += [next(e for e in all_envs if e.name == "uneven_surface_development")]
    return [(e, e.observed_world()) for e in cases]


def update_full(planner, env, world, profile):
    """Full graph regeneration, preserving the same external ID contract."""
    opts, _ = resolve(planner.method, profile, context(env, world))
    graph, settings = _build(env, world, planner.method, planner.seed, opts)
    revision = planner.snapshot.revision + 1 if planner.snapshot else 1
    result, state_ids, edge_ids, next_state, next_edge = planner._publish(graph, revision)
    snap, state_changes, edge_changes = result
    work = UpdateWork(nodes_added=state_changes[0], nodes_removed=state_changes[1], nodes_updated=state_changes[2],
                      edges_added=edge_changes[0], edges_removed=edge_changes[1], edges_updated=edge_changes[2],
                      topology_reconciled=True)
    planner._world, planner._walk = world, env.config.walk
    planner._state_ids, planner._edge_ids = state_ids, edge_ids
    planner._next_state, planner._next_edge = next_state, next_edge
    planner._current = Update(snap, graph, settings, work)
    return planner._current


def make_planners(method, seed, profile, panel):
    step = 0

    def resolver(world, checker, prior):
        env, _ = panel[step]
        cal = context(env, world, checker=checker, previous=prior)
        options, _ = resolve(method, profile, cal)
        return _ground_settings(env, world, method, seed, options), cal

    def use_step(index):
        nonlocal step
        step = index

    return GroundMaintainer(method, seed, resolver), GroundMaintainer(method, seed, None), use_step


def profile_path(method, seed, profile, panel, incremental):
    measurements = {}
    # Start tracing before warm-up so the old revision and cache are
    # included. Both paths receive the same prebuilt, immutable inputs.
    tracemalloc.start()
    try:
        inc, full, use_step = make_planners(method, seed, profile, panel)
        planner = inc if incremental else full
        for step, (env, world) in enumerate(panel[:2]):
            use_step(step)
            baseline = tracemalloc.get_traced_memory()[0]
            tracemalloc.reset_peak()
            if incremental:
                planner.update(world, env.config.walk)
            else:
                update_full(planner, env, world, profile)
            current, peak = tracemalloc.get_traced_memory()
            if step:
                measurements[step] = {"baseline_bytes": baseline, "peak_bytes": peak,
                                      "peak_growth_bytes": peak - baseline, "end_bytes": current}
    finally:
        tracemalloc.stop()
    return measurements


def plan(output):
    selected = BASE / "selected.json"
    data = json.loads(selected.read_text())
    assignments = []
    for method, strategy in CANDIDATES:
        profile = next(r["recommended"]["profile"] for r in data
                       if (r["algorithm"], r["strategy"]) == (method, strategy))
        assignments.append({"method": method, "strategy": strategy, "seed": 7 if method == "h4" else SEED,
                            "profile": profile})
    panel = [{"fixture": env.name, "split": env.split, "world": world_digest(w), "oracle": signature(asdict(env))}
             for env, w in frames()]
    files = (Path(__file__), Path("m4_planning_core/incremental_ground.py"), Path("m4_planning_core/world.py"),
             Path("scripts/benchmark_mission1.py"), Path("scripts/optimize_ground_mission3b.py"))
    manifest = {"selected_sha256": hashlib.sha256(selected.read_bytes()).hexdigest(), "profiles": assignments,
                "snapshots": panel, "changed_pairs": 9, "timed_operations": 18,
                "sources": {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}}
    path = output / "manifest.json"
    if path.exists() and json.loads(path.read_text()) != manifest:
        raise ValueError("closure manifest changed")
    write_json(path, manifest)
    return manifest


def run_candidate(task):
    output, recipe, snapshots = task
    method, seed, profile = (recipe[k] for k in ("method", "seed", "profile"))
    panel = frames()
    assert all(world_digest(w) == s["world"] and signature(asdict(env)) == s["oracle"]
               for (env, w), s in zip(panel, snapshots, strict=True))
    path = output / (method + ".jsonl")
    completed = {r["step"]: r for r in recover_records(path)}
    if set(completed) == set(range(1, len(panel))) and (output / (method + "_peak.json")).exists():
        return
    inc, full, use_step = make_planners(method, seed, profile, panel)
    max_node = max_edge = -1
    old = None
    with path.open("a", encoding="utf-8") as log:
        for step, (env, world) in enumerate(panel):
            use_step(step)
            # Alternate order to reduce systematic first-run effects.
            actions = [("incremental", lambda: inc.update(world, env.config.walk), inc),
                       ("full", lambda: update_full(full, env, world, profile), full)]
            measures = {}
            for role, fn, planner in (actions if step % 2 else actions[::-1]):
                at, cpu = perf_counter(), process_time()
                result = fn()
                wall, cpu = perf_counter() - at, process_time() - cpu
                measures[role] = {"wall_s": wall, "cpu_s": cpu, "retained_bytes": retained(planner)}
                del result
            latest = inc._current
            assert latest.graph == full._current.graph
            assert latest.snapshot == full._current.snapshot and publication_matches(latest)
            verify_ids(old, latest.snapshot, max_node, max_edge)
            old = latest.snapshot
            max_node = max(max_node, max(old.states, default=-1))
            max_edge = max(max_edge, max(old.edges, default=-1))
            if not step or step in completed:
                continue
            audits = evaluate_trial(env, method, latest.graph, latest.settings, world, seed=seed)
            r = recipe | {"step": step, "fixture": env.name, "revision": old.revision,
                          "changed": asdict(latest.work), "measurements": measures,
                          "passed": audits["passed"], "findings": audits["findings"], "queries": audits["queries"]}
            append(log, r)
            assert r["passed"], r["findings"]
    mem_path = output / (method + "_peak.json")
    if not mem_path.exists():
        memory = {kind: profile_path(method, seed, profile, panel, kind == "incremental")
                  for kind in ("incremental", "full")}
        write_json(mem_path, memory)
    print(method, "passed closure comparison", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    parser.add_argument("--workers", type=int, default=3)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = plan(args.output)
    tasks = [(args.output, r, manifest["snapshots"]) for r in manifest["profiles"]]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        list(pool.map(run_candidate, tasks))
