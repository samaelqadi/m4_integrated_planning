"""Paired, bounded replay of frozen ground policies."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import hashlib
import json
import os
from pathlib import Path
from time import perf_counter, process_time
import tracemalloc

from m4_planning_core.heading_reference import snapshot_safety
from m4_planning_core.incremental_ground import GroundMaintainer
from m4_planning_core.mission1_environments import environments
from scripts.benchmark_mission1 import _build, _ground_settings, evaluate_trial, HEADING_PRM
from scripts.benchmark_stage8_knn import retained_graph_bytes
from scripts.optimize_ground_mission3b import context, recover_records, resolve, signature, write_json


BASE = Path("artifacts/mission_3b_ground")
SEEDS = (43, 59)
BUDGET = 500
ROOT = Path(__file__).resolve().parents[1]


def fixtures():
    envs = list(environments(splits=("development",)))
    selected = {name: [e for e in envs if e.replay == name + "_development"]
                for name in ("progressive_discovery", "blocked_reopened", "dynamic_obstacle")}
    uneven = next(e for e in envs if e.name == "uneven_surface_development")
    room = next(e for e in envs if e.name == "open_room_development")
    clear = replace(room, name="elevation_clear_development", family="elevation_replay",
                    queries=tuple(replace(q, expected="feasible") for q in uneven.queries))
    selected["elevation_noop"] = [clear, uneven, clear, clear]
    return selected


def world_digest(world):
    d = hashlib.sha256(repr((world.geometry, world.frame_id)).encode())
    d.update(world.occupancy.tobytes())
    d.update(world.elevation_m.tobytes())
    return d.hexdigest()


def corpus():
    return {kind: [(env, env.observed_world()) for env in frames] for kind, frames in fixtures().items()}


def source_digest():
    paths = sorted((ROOT / "m4_planning_core").glob("*.py")) + [ROOT / "scripts" / name for name in (
        "benchmark_incremental_ground.py", "benchmark_mission1.py", "optimize_ground_mission3b.py",
        "benchmark_stage8_knn.py", "benchmark_mission3a.py", "benchmark_stage6_analysis.py")]
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}


def plan(destination):
    source = BASE / "selected.json"
    profiles = json.loads(source.read_text())
    assert len(profiles) == 16 and len({(r["algorithm"], r["strategy"]) for r in profiles}) == 16
    panel = corpus()
    snapshots, cal, schedules = {}, {}, []
    full, cold = set(), set()
    for name, frames in panel.items():
        snapshots[name] = []
        for env, world in frames:
            d = world_digest(world)
            snapshots[name].append({"fixture": env.name, "world": d, "oracle": signature(asdict(env)), "split": env.split})
            key = d, env.config.walk
            if key not in cal:
                cal[key] = context(env, world)
        jobs = {}
        for r in profiles:
            method = r["algorithm"]
            policy = r["recommended"]["profile"]
            options = [resolve(method, policy, cal[world_digest(w), e.config.walk])[0] for e, w in frames]
            if method == "heading_uniform_radius" and r["strategy"] == "adaptive":
                assert policy["degree"] == 16
            for seed in SEEDS if method in HEADING_PRM else (7,):
                effective = signature((method, seed, options))
                if effective not in jobs:
                    jobs[effective] = {"id": effective, "method": method, "seed": seed, "policy": policy,
                                       "options": options, "strategies": []}
                jobs[effective]["strategies"].append({"strategy": r["strategy"], "profile": policy})
                keys = [full_key(method, seed, opt, ds["world"], env.config) for opt, ds, (env, _) in zip(
                    options, snapshots[name], frames, strict=True)]
                full.update(keys)
                cold.add(keys[0])
        schedules.extend(dict(job, sequence=name) for job in jobs.values())
    slots = sum(len(snapshots[j["sequence"]]) for j in schedules)
    actions = slots - len(schedules) + len(cold)
    operations = len(full) + actions
    if operations > BUDGET:
        raise ValueError(f"planned {operations} timed operations exceed {BUDGET}")
    manifest = {"sources": source_digest(), "selected": hashlib.sha256(source.read_bytes()).hexdigest(),
                "snapshots": snapshots, "jobs": schedules, "full_builds": len(full), "maintenance_operations": actions,
                "timed_ceiling": operations, "budget": BUDGET, "slots": slots}
    path = destination / "manifest.json"
    if path.exists() and signature(json.loads(path.read_text())) != signature(manifest):
        raise ValueError("replay plan changed")
    write_json(path, manifest)
    print(f"{actions} maintenance operations + {len(full)} full builds = {operations}", flush=True)


def full_key(method, seed, options, digest, config):
    return signature((method, seed, options, digest, asdict(config)))


def graph_digest(graph):
    state = lambda p: (p.x_m, p.y_m, p.z_m, p.yaw_rad, p.mode.value)
    edges = sorted((state(graph.states[i]), state(graph.states[e.target_id]), e.motion.value, e.length_m, e.turn_rad)
                   for i, arcs in graph.outgoing.items() for e in arcs)
    return signature((sorted(map(state, graph.states.values())), edges))


def publication_matches(update):
    graph, published = update.graph, update.snapshot
    poses = tuple(published.states.values())
    if len(set(poses)) != len(poses) or set(poses) != set(graph.states.values()):
        return False
    expected = {(graph.states[i], graph.states[e.target_id], e.motion, e.length_m, e.turn_rad)
                for i, arcs in graph.outgoing.items() for e in arcs}
    actual = {(published.states[a], published.states[b], m, d, turn)
              for a, b, m, d, turn in published.edges.values()}
    return expected == actual and len(actual) == len(published.edges)


def verify_ids(previous, current, max_state, max_edge):
    if previous is None:
        return

    def states_by_identity(snapshot):
        return {pose: i for i, pose in snapshot.states.items()}

    def edges_by_identity(snapshot):
        return {r[:3]: i for i, r in snapshot.edges.items()}

    for identify, high in ((states_by_identity, max_state), (edges_by_identity, max_edge)):
        a, b = identify(previous), identify(current)
        assert all(a[k] == b[k] for k in a.keys() & b.keys())
        assert all(b[k] > high for k in b.keys() - a.keys())


def append(stream, record):
    stream.write(json.dumps(record, allow_nan=False) + "\n")
    stream.flush()
    os.fsync(stream.fileno())


def retained(maintainer, result):
    # Measure the retained incremental objects once, including cache and index.
    cal = maintainer._context
    buffers = sum(x.nbytes for x in (cal[0].valid, cal[1].distances_m, cal[1].cumulative_probability))
    return buffers + retained_graph_bytes((
        result.graph, dict(result.snapshot.states), dict(result.snapshot.edges), maintainer._entries,
        maintainer._candidate_index, maintainer._prefix, maintainer._state_ids, maintainer._edge_ids),
        include_sequences=True)


def full_reference(env, world, method, seed, profile, options):
    tick, cpu = perf_counter(), process_time()
    calibration = context(env, world)
    resolved, _ = resolve(method, profile, calibration)
    if resolved != options:
        raise ValueError("full calibration differs from manifest")
    graph, settings = _build(env, world, method, seed, resolved)
    # Include full publication with fresh identities.
    publisher = GroundMaintainer(method, seed, None)
    publisher._publish(graph, 1)
    work = {"full_s": perf_counter() - tick, "full_cpu_s": process_time() - cpu}
    graph_bytes = retained_graph_bytes(graph, include_sequences=True)
    return graph, settings, work | {"graph_digest": graph_digest(graph), "full_retained_bytes": graph_bytes,
                                    "full_cold_calibration_s": calibration[-1]}


def run_method(task):
    destination, method, schedules, snapshots = task
    panel = corpus()
    file = destination / f"replay_{method}.jsonl"
    refs = destination / f"full_{method}.jsonl"
    history = {(r["chain"], r["step"]): r for r in recover_records(file)}
    reference = {r["key"]: r for r in recover_records(refs)}
    evaluations = {}
    cold = {}
    with file.open("a", encoding="utf-8") as journal, refs.open("a", encoding="utf-8") as baseline:
        for job in schedules:
            name, seed, profile = job["sequence"], job["seed"], job["policy"]
            if all((job["id"] + name, i) in history for i in range(len(panel[name]))):
                continue
            env = None

            def resolver(world, checker, prior):
                ctx = context(env, world, checker=checker, previous=prior)
                options, _ = resolve(method, profile, ctx)
                return _ground_settings(env, world, method, seed, options), ctx

            maintainer = GroundMaintainer(method, seed, resolver)
            previous = None
            max_state = max_edge = -1
            for step, (env, world) in enumerate(panel[name]):
                chain = job["id"] + name
                opts = job["options"][step]
                stamp = snapshots[name][step]
                assert env.split == "development" and world_digest(world) == stamp["world"]
                assert signature(asdict(env)) == stamp["oracle"]
                key = full_key(method, seed, opts, stamp["world"], env.config)
                reused_cold = step == 0 and key in cold
                if reused_cold:
                    checkpoint, updated, elapsed, cpu_elapsed = cold[key]
                    maintainer = checkpoint.fork(resolver)
                else:
                    tick, cpu = perf_counter(), process_time()
                    updated = maintainer.update(world, env.config.walk)
                    elapsed, cpu_elapsed = perf_counter() - tick, process_time() - cpu
                    if step == 0:
                        cold[key] = (maintainer.fork(resolver), updated, elapsed, cpu_elapsed)
                assert publication_matches(updated)
                verify_ids(previous, updated.snapshot, max_state, max_edge)
                if previous:
                    assert updated.snapshot.revision == previous.revision + int(updated.work.topology_reconciled)
                previous = updated.snapshot
                max_state = max(max_state, max(previous.states, default=-1))
                max_edge = max(max_edge, max(previous.edges, default=-1))
                digest = graph_digest(updated.graph)
                if (chain, step) in history:
                    old = history[chain, step]
                    assert old["digest"] == digest and old["revision"] == previous.revision
                    continue
                resolved = asdict(updated.settings)
                settings = resolved if method in HEADING_PRM else resolved["walk"]
                assert all(settings[k] == v for k, v in opts.items())
                full_graph = None
                if key not in reference:
                    full_graph, full_settings, measures = full_reference(env, world, method, seed, profile, opts)
                    assert full_settings == updated.settings
                    reference[key] = {"key": key, "fixture": env.name, "method": method, "seed": seed,
                                      "options": opts, "world": stamp["world"], **measures}
                    append(baseline, reference[key])
                matches = digest == reference[key]["graph_digest"]
                if full_graph is not None:
                    matches = matches and full_graph == updated.graph
                evidence_key = (key, stamp["oracle"])
                if evidence_key not in evaluations:
                    evaluations[evidence_key] = evaluate_trial(
                        env, method, updated.graph, updated.settings, world, seed=seed,
                        safety=snapshot_safety(env, world))
                evaluation = evaluations[evidence_key]
                # Native IDs and order also agree with full generation when first created.
                # Reused references retain the normalized content digest.
                queries = evaluation["queries"]
                ok = matches and evaluation["passed"]
                record = {"chain": chain, "sequence": name, "step": step, "strategy": job["strategies"],
                          "method": method, "seed": seed, "fixture": env.name, "split": env.split,
                          "world": stamp["world"], "options": opts, "full_key": key, "digest": digest,
                          "matches_full": matches, "revision": previous.revision,
                          "work": asdict(updated.work), "passed": ok,
                          "update_s": elapsed, "update_cpu_s": cpu_elapsed, "reused_cold": reused_cold,
                          "update_retained_bytes": retained(maintainer, updated), "queries": queries,
                          **{k: evaluation[k] for k in ("audit_s", "query_evaluation_s", "findings", "states",
                                                         "edges", "physical_positions", "sampling_attempts")}}
                append(journal, record)
                if not ok:
                    raise RuntimeError(f"replay verification failure {name}/{step}/{method}/{seed}")


def run(destination, workers):
    manifest = json.loads((destination / "manifest.json").read_text())
    assert manifest["sources"] == source_digest()
    assert manifest["selected"] == hashlib.sha256((BASE / "selected.json").read_bytes()).hexdigest()
    methods = defaultdict(list)
    for job in manifest["jobs"]:
        methods[job["method"]].append(job)
    tasks = [(destination, method, jobs, manifest["snapshots"]) for method, jobs in methods.items()]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        list(pool.map(run_method, tasks))
    print("Replay complete", flush=True)


def peak(destination):
    panel = corpus()
    chosen = [j for j in json.loads((destination/"manifest.json").read_text())["jobs"]
              if j["sequence"] == "blocked_reopened" and j["seed"] in (7, 43)
              and j["method"] in ("h4", "heading_halton_backfill", "heading_uniform_knn")]
    rows = []
    for job in chosen:
        method, seed, profile = job["method"], job["seed"], job["policy"]
        env = None

        def resolver(world, checker, prior):
            ctx = context(env, world, checker=checker, previous=prior)
            options, _ = resolve(method, profile, ctx)
            return _ground_settings(env, world, method, seed, options), ctx

        maintainer = GroundMaintainer(method, seed, resolver)
        env, world = panel[job["sequence"]][0]
        maintainer.update(world, env.config.walk)
        env, world = panel[job["sequence"]][1]
        tracemalloc.start()
        try:
            result = maintainer.update(world, env.config.walk)
            update_peak = tracemalloc.get_traced_memory()[1]
        finally:
            tracemalloc.stop()
        tracemalloc.start()
        try:
            graph, _, timing = full_reference(env, world, method, seed, profile, job["options"][1])
            full_peak = tracemalloc.get_traced_memory()[1]
        finally:
            tracemalloc.stop()
        assert graph == result.graph
        rows.append({"method": method, "strategy": job["strategies"], "seed": seed, "fixture": env.name,
                     "update_peak_bytes": update_peak, "full_peak_bytes": full_peak})
        write_json(destination / "peak.json", rows)
    print(f"{len(rows)} peak comparisons", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("plan", "run", "peak"))
    parser.add_argument("--output", type=Path, default=Path("artifacts/mission_3c_2"))
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.phase == "plan":
        plan(args.output)
    elif args.phase == "peak":
        peak(args.output)
    else:
        run(args.output, args.workers)
