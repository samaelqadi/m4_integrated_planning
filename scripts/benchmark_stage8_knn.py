"""Compare WALK connection policies on identical calibrated PRM samples."""

import argparse
import csv
from dataclasses import asdict, replace
from enum import Enum
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
from sys import getsizeof
from time import perf_counter

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Patch

from m4_planning_core.graph import NodeMode
from m4_planning_core.prm_calibration import build_sampled_ground_prm, original_radius, sample_walk_to_target, solve_shape_radius
from m4_planning_core.stage5_fixtures import prm_config
from scripts.audit_stage5_prm import audit_prm
from scripts.benchmark_stage6 import ATTACH_M, WALK_RADIUS, atomic_json, scenarios
from scripts.benchmark_stage6_analysis import attachments, evaluate
from scripts.benchmark_stage7_1_calibration import METHODS, RESULT_FIELDS, prepare_calibration, sampling_budget


CAP_M = 1.10
PILOT = (("empty", 0.50, (4,)), ("solid_wall", 0.50, (4,)),
         ("ground_only", 0.50, (4,)), ("narrow_corridor", 0.40, (4,)))
FOCUSED = (("empty", 0.50, (4, 6)), ("solid_wall", 0.50, (4, 6)),
           ("ground_only", 0.50, (4, 6)), ("narrow_corridor", 0.35, (2, 4)),
           ("narrow_corridor", 0.40, (2, 4)))
ROOM_LABELS = {"empty": "Open", "solid_wall": "Solid wall", "ground_only": "Doorway",
               "narrow_corridor": "Corridor"}
MEASUREMENTS = (*RESULT_FIELDS, "min_out_degree", "max_out_degree", "min_in_degree", "max_in_degree",
                "isolated_nodes", "weak_components", "strong_components", "largest_strong_fraction",
                "graph_retained_bytes", "attachment_sha256", "attachment_ms", "connect_ms",
                "graph_generation_ms", "evaluation_ms")
COUNT_TOLERANCE = 0.20


def fingerprint(value):
    return sha256(json.dumps(value, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def retained_graph_bytes(graph, *, include_sequences=False):
    """Estimate retained CPython graph memory, counting shared numeric objects once."""
    seen = set()

    def size(value):
        if value is None or isinstance(value, (Enum, str)) or id(value) in seen:
            return 0
        seen.add(id(value))
        own = getsizeof(value)
        if isinstance(value, dict):
            return own + sum(size(key) + size(item) for key, item in value.items())
        if isinstance(value, set) or (include_sequences and isinstance(value, (list, tuple))):
            return own + sum(map(size, value))
        if hasattr(value, "__dict__"):
            return own + size(vars(value))
        return own

    return size(graph)


def make_policies(ks, area, shape, n):
    policies = [("fixed_080", "fixed", None, WALK_RADIUS, "ok", None, None, 0),
                ("fixed_110", "fixed", None, CAP_M, "ok", None, None, 0)]
    for k in ks:
        full = original_radius(n, area.valid_area_m2, k, max_radius_m=CAP_M)
        tick = perf_counter()
        selected = solve_shape_radius(shape, n, k, max_radius_m=CAP_M)
        shape_ms = (perf_counter() - tick) * 1000
        policies.extend(((f"shape_k{k}", "shape", k, selected.radius_m, selected.status,
                          full, selected.max_expected_degree, shape_ms),
                         (f"knn_k{k}", "knn", k, CAP_M, "ok", full, None, 0)))
    return policies


def compare_pairs(rows):
    built = [row for row in rows if row["audit_passed"]]
    radii = [row for row in built if row["family"] != "knn"]
    for knn in (row for row in built if row["family"] == "knn"):
        comparisons = []
        for radius in radii:
            if radius["family"] == "shape" and radius["k_target"] != knn["k_target"]:
                continue
            delta_candidates = knn["candidate_directions"] - radius["candidate_directions"]
            delta_edges = knn["walk_edges"] - radius["walk_edges"]
            rel_checks = abs(delta_candidates) / max(knn["candidate_directions"], 1)
            rel_edges = abs(delta_edges) / max(knn["walk_edges"], 1)
            lengths = {}
            for query in ("ground_0", "ground_1"):
                a, b = knn[f"{query}_length_m"], radius[f"{query}_length_m"]
                lengths[f"{query}_knn_minus_radius_m"] = a - b if a is not None and b is not None else None
            comparisons.append({
                **{key: knn[key] for key in ("room", "spacing_m", "sampler", "seed", "k_target")},
                "radius_policy": radius["policy"], "radius_m": radius["distance_m"],
                "knn_candidates": knn["candidate_directions"], "radius_candidates": radius["candidate_directions"],
                "knn_edges": knn["walk_edges"], "radius_edges": radius["walk_edges"],
                "candidate_delta": delta_candidates, "edge_delta": delta_edges,
                "count_gap": rel_checks + rel_edges,
                "within_20pct_counts": max(rel_checks, rel_edges) <= COUNT_TOLERANCE,
                "knn_queries_reached": knn["queries_reached"], "radius_queries_reached": radius["queries_reached"],
                "jointly_reached": sum(length is not None for length in lengths.values()),
                **lengths,
                "knn_connect_ms": knn["connect_ms"], "radius_connect_ms": radius["connect_ms"],
                "knn_graph_bytes": knn["graph_retained_bytes"], "radius_graph_bytes": radius["graph_retained_bytes"],
            })
        best = min(comparisons, key=lambda row: (row["count_gap"], row["radius_policy"]), default=None)
        for comparison in sorted(comparisons, key=lambda row: row["radius_policy"]):
            yield comparison | {"closest_counts": comparison is best}


def measure_graph(case, world, build, points, anchors, query_links):
    tick = perf_counter()
    audit = audit_prm(case, build)
    stats = evaluate(case, world, build, points, anchors, query_attachments=query_links)
    evaluation_ms = (perf_counter() - tick) * 1000
    result = stats["queries"]
    graph = build.graph
    out = [len(values) for values in graph.out_edges.values()]
    incoming = [len(values) for values in graph.in_edges.values()]
    n, e, c = len(graph.nodes), len(graph.edges), len(build.walk_motions)
    data = {
        "candidate_directions": c, "walk_edges": e, "candidate_degree": c / max(n, 1),
        "valid_edge_degree": e / max(n, 1),
        "min_out_degree": min(out, default=0), "max_out_degree": max(out, default=0),
        "min_in_degree": min(incoming, default=0), "max_in_degree": max(incoming, default=0),
        "audit_passed": audit["passed"], "false_accepts": len(audit["false_accepts"]),
        "false_rejects": len(audit["false_rejects"]), "queries_total": len(result),
        "queries_reached": sum(q["walk_length_m"] is not None for q in result.values()),
        "graph_retained_bytes": retained_graph_bytes(graph), "evaluation_ms": evaluation_ms,
        **{key: stats[key] for key in ("isolated_nodes", "weak_components", "strong_components",
                                      "largest_strong_fraction")},
    }
    for name, query in result.items():
        data.update({f"{name}_{key}": query[key] for key in ("start_links", "goal_links")})
        data[f"{name}_length_m"] = query["walk_length_m"]
    return data, audit


def trials(case, context, spacing, ks, seed, sampler, offset, max_attempts):
    world, points, anchors, area, shape, area_ms, shape_ms = context
    tick = perf_counter()
    target, probability, estimated, attempt_cap = sampling_budget(area, spacing, max_attempts)
    budget_ms = (perf_counter() - tick) * 1000
    tick = perf_counter()
    sample = sample_walk_to_target(world, case.config.walk, sampler, seed, target=target, attempt_cap=attempt_cap)
    sampling_ms = (perf_counter() - tick) * 1000
    n = len(sample.nodes)
    common = {
        "room": case.name, "spacing_m": spacing, "sampler": sampler, "seed": seed,
        "valid_area_m2": area.valid_area_m2, "sampling_area_m2": area.sampling_area_m2,
        "acceptance_estimate": probability, "target_n": target, "accepted_n": n,
        "estimated_attempts": estimated, "actual_attempts": len(sample.samples), "attempt_cap": attempt_cap,
        "rejected_samples": sample.rejected, "duplicate_samples": sample.duplicates,
        "sampling_status": sample.status if target else "no_valid_area",
        "sample_sha256": fingerprint([(v.id, v.x_m, v.y_m, v.z_m) for v in sample.nodes]),
        "sampling_ms": sampling_ms, "area_setup_ms": area_ms, "budget_ms": budget_ms,
    }
    config = prm_config(case, walk_attempts=len(sample.samples), fly_attempts=0, seed=seed)
    query_links, links_hash, attachment_ms = None, None, None
    policies = make_policies(ks, area, shape, n)
    offset %= len(policies)
    for name, family, k, distance, status, full, max_degree, solve_ms in policies[offset:] + policies[:offset]:
        used_shape = shape_ms if family == "shape" else 0
        param_ms = budget_ms + solve_ms
        cached_ms = budget_ms + solve_ms + sampling_ms
        cold_setup_ms = area_ms + used_shape
        row = common | {
            "policy": name, "family": family, "k_target": k, "distance_m": distance, "status": status,
            "full_circle_reference_m": full.uncapped_radius_m if full else None,
            "full_circle_reference_status": full.status if full else None,
            "shape_degree_at_cap": max_degree,
            "shape_setup_ms": used_shape, "radius_calculation_ms": solve_ms,
            "cached_parameter_ms": param_ms, "cold_parameter_ms": param_ms + cold_setup_ms,
            "cached_total_ms": cached_ms, "cold_total_ms": cached_ms + cold_setup_ms,
            **dict.fromkeys(MEASUREMENTS),
        }
        if status != "ok":
            yield row, None
            continue

        settings = replace(config, walk_neighbor_radius_m=distance,
                           walk_max_candidate_neighbors=k if family == "knn" else None)
        tick = perf_counter()
        build = build_sampled_ground_prm(world, settings, sampler, sample)
        connect_ms = (perf_counter() - tick) * 1000
        if query_links is None:
            tick = perf_counter()
            query_links = {name: (attachments(case, world, build, start, start_mode, True),
                                  attachments(case, world, build, goal, goal_mode, False))
                           for name, start, goal, start_mode, goal_mode, _ in anchors}
            attachment_ms = (perf_counter() - tick) * 1000
            links_hash = fingerprint(query_links)
        metrics, audit = measure_graph(case, world, build, points, anchors, query_links)
        elapsed = connect_ms + attachment_ms + metrics["evaluation_ms"]
        row.update(metrics, connect_ms=connect_ms, graph_generation_ms=sampling_ms + connect_ms,
                   attachment_ms=attachment_ms, attachment_sha256=links_hash)
        row["cached_total_ms"] += elapsed
        row["cold_total_ms"] += elapsed
        yield row, audit


def plot_results(output, rows, cases):
    built = [r for r in rows if r["audit_passed"]]
    figure = Figure(figsize=(11, 7.5), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.subplots(2, 2, squeeze=False)
    handles = []
    for index, (policy, label) in enumerate((("fixed", "Fixed radius"), ("shape", "Shape radius"), ("knn", "K-nearest"))):
        handles.append(Patch(facecolor=f"C{index}", label=label))
        for axis, room in zip(axes.flat, dict.fromkeys(room for room, _, _ in cases)):
            for sampler, marker in zip(METHODS, ("o", "^")):
                for name in dict.fromkeys(r["policy"] for r in built if r["family"] == policy):
                    for s in {r["spacing_m"] for r in built if r["room"] == room}:
                        group = [r for r in built if r["room"] == room and r["sampler"] == sampler
                                 and r["policy"] == name and r["spacing_m"] == s]
                        if group:
                            axis.scatter(median(r["walk_edges"] for r in group),
                                         sum(r["queries_reached"] for r in group) / sum(r["queries_total"] for r in group),
                                         color=f"C{index}", marker=marker, alpha=0.75)
            axis.set(title=ROOM_LABELS[room], xlabel="Median valid directed edges", ylabel="Fraction of queries reached",
                     ylim=(-0.05, 1.05))
            axis.grid(alpha=0.22)
    figure.legend(handles=handles, loc="outside lower center", ncols=3,
                  title="Circles show Uniform Random. Triangles show scrambled Halton.")
    figure.savefig(output / "reachability_edges.png", dpi=140)

    figure = Figure(figsize=(11, 7.5), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.subplots(2, 2, squeeze=False)
    for axis, room in zip(axes.flat, dict.fromkeys(room for room, _, _ in cases)):
        for index, family in enumerate(("fixed", "shape", "knn")):
            for sampler, marker in zip(METHODS, ("o", "^")):
                subset = [r for r in built if r["room"] == room and r["family"] == family and r["sampler"] == sampler]
                axis.scatter([r["graph_retained_bytes"] / 1024 for r in subset],
                             [r["connect_ms"] for r in subset], marker=marker, color=f"C{index}", alpha=0.52)
        axis.set(title=ROOM_LABELS[room], xlabel="Retained graph memory (KiB)", ylabel="Graph connection time (ms)")
        axis.grid(alpha=0.22)
    figure.legend(handles=handles, loc="outside lower center", ncols=3,
                  title="Circles show Uniform Random. Triangles show scrambled Halton.")
    figure.savefig(output / "time_memory.png", dpi=140)


def run_benchmark(output, *, cases, seeds, area_spacing_m=0.01, max_attempts=1000):
    """Checkpoint graphs and paired comparisons after each sample prefix."""
    cases, seeds = tuple(cases), tuple(seeds)
    output.mkdir(parents=True)
    names = {room for room, _, _ in cases}
    rooms = {case.name: replace(case, air=None) for case in scenarios() if case.name in names}
    contexts = prepare_calibration(rooms, area_spacing_m)
    atomic_json(output / "settings.json", {
        "rooms": {room: asdict(case) for room, case in rooms.items()},
        "queries": {room: data[2] for room, data in contexts.items()},
        "configurations": cases, "seeds": seeds, "samplers": list(METHODS), "max_attempts": max_attempts,
        "area_spacing_m": area_spacing_m, "distance_cap_m": CAP_M, "fixed_radii_m": [WALK_RADIUS, CAP_M],
        "walk_attachment_radius_m": ATTACH_M[NodeMode.WALK], "count_match_tolerance": COUNT_TOLERANCE,
    })
    rows = []
    with (output / "runs.csv").open("x", newline="", encoding="utf-8") as raw, (
        output / "paired.csv"
    ).open("x", newline="", encoding="utf-8") as paired:
        writer, comparison_writer = None, None
        for room, spacing, ks in cases:
            for seed in seeds:
                for index, sampler in enumerate(METHODS):
                    cohort = []
                    for row, audit in trials(rooms[room], contexts[room], spacing, ks, seed, sampler,
                                             seed + index, max_attempts):
                        if writer is None:
                            writer = csv.DictWriter(raw, fieldnames=row.keys())
                            writer.writeheader()
                        writer.writerow(row)
                        raw.flush()
                        if audit is not None and not audit["passed"]:
                            atomic_json(output / "failed_audit.json", {"trial": row, "audit": audit})
                            raise RuntimeError("independent graph audit failed")
                        cohort.append(row)
                        rows.append(row)
                    for pair in compare_pairs(cohort):
                        if comparison_writer is None:
                            comparison_writer = csv.DictWriter(paired, fieldnames=pair.keys())
                            comparison_writer.writeheader()
                        comparison_writer.writerow(pair)
                    paired.flush()
    plot_results(output, rows, cases)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--seeds", type=int)
    args = parser.parse_args()
    n = args.seeds if args.seeds is not None else (1 if args.pilot else 5)
    if n < 1:
        parser.error("--seeds must be positive")
    run_benchmark(args.output_dir, cases=PILOT if args.pilot else FOCUSED, seeds=range(n))
    print(f"Saved Stage 8 results to {args.output_dir}")


if __name__ == "__main__":
    main()
