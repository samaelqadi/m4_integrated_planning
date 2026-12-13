"""Summarize Stage 6 checkpoints and render the synthetic comparison."""

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.collections import LineCollection
from mpl_toolkits.mplot3d.art3d import Line3DCollection
import numpy as np
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from m4_planning_core import multimodal, prm
from m4_planning_core.analytic_geometry import check_point, check_segment
from m4_planning_core.graph import MovementType, NodeMode
from scripts.audit_stage4_multimodal import _transition_reason, _xyz
from scripts.benchmark_stage6 import BUDGETS, DEFAULT_OUTPUT, METHODS, atomic_json, lattice_case, scenarios, snapshot_metrics
from scripts.benchmark_stage6_analysis import (
    checkpoint_rows, ground_height, ground_valid, probe_points, profile_build, queries, sparse_graph,
)

LABELS = dict(zip(METHODS, ("Lattice", "Uniform", "Halton")))
COLORS = dict(zip(METHODS, ("#506077", "#c97425", "#177b72")))
MODE_COLORS = {"WALK": "#376152", "FLY": "#3479ba", "TAKEOFF": "#bc7117", "LAND": "#a05289"}


def reference_lengths(case):
    """Build a denser approximate roadmap using only independent geometry."""
    ground_step, air_step = 0.20, 0.35
    walk_radius, fly_radius = 0.45, 0.65
    lo, hi = case.ground.space.bounds.lower, case.ground.space.bounds.upper
    ground = []
    for y in np.arange(lo[1] + ground_step / 2, hi[1], ground_step):
        for x in np.arange(lo[0] + ground_step / 2, hi[0], ground_step):
            point = (float(x), float(y), ground_height(case, x))
            if ground_valid(case, point, point):
                ground.append(point)
    air = []
    if case.air:
        bounds = case.air.space.bounds
        axes = [np.arange(a + air_step / 2, b, air_step) for a, b in zip(bounds.lower, bounds.upper)]
        air = [tuple(map(float, point)) for point in np.array(np.meshgrid(*axes)).reshape(3, -1).T
               if check_point(case.air.space, tuple(point), case.config.fly_clearance_m).valid]
    transitions = []
    for index, walk in enumerate(ground) if case.air else ():
        stage = (*walk[:2], walk[2] + case.config.staging_height_m)
        modes = [kind for kind in (MovementType.TAKEOFF, MovementType.LAND)
                 if _transition_reason(case, walk, stage, kind) is None]
        if modes:
            transitions.append((index, len(ground) + len(air), modes))
            air.append(stage)
    rows = []
    for group, radius, offset in ((ground, walk_radius, 0), (air, fly_radius, len(ground))):
        if not group:
            continue
        for left, right in sorted(cKDTree(group).query_pairs(radius)):
            a, b = group[left], group[right]
            valid = (check_segment(case.air.space, a, b, case.config.fly_clearance_m).valid
                     if offset else ground_valid(case, a, b))
            if valid:
                length = math.dist(a, b)
                rows.extend(((left + offset, right + offset, length),
                             (right + offset, left + offset, length)))
    for walk, stage, modes in transitions:
        for mode in modes:
            a, b = (walk, stage) if mode is MovementType.TAKEOFF else (stage, walk)
            rows.append((a, b, case.config.staging_height_m))
    size = len(ground) + len(air)
    results = {}
    for name, start, goal, start_mode, goal_mode, _ in queries(case, probe_points(case)):
        if start_mode != goal_mode or start_mode != NodeMode.WALK:
            continue
        # Match the benchmark's 0.80 m WALK attachment rule and exclude direct
        # endpoint-to-endpoint arcs.
        source = [(size, i, math.dist(start, p)) for i, p in enumerate(ground)
                  if math.dist(start, p) <= 0.80 and ground_valid(case, start, p)]
        target = [(i, size + 1, math.dist(p, goal)) for i, p in enumerate(ground)
                  if math.dist(p, goal) <= 0.80 and ground_valid(case, p, goal)]
        distance = float(dijkstra(sparse_graph(rows + source + target, size + 2),
                                  indices=size)[size + 1])
        results[name] = distance if math.isfinite(distance) else None
    return {"label": "APPROXIMATE analytic reference roadmap",
            "walk_spacing_m": ground_step, "fly_spacing_m": air_step,
            "walk_neighbor_m": walk_radius, "fly_neighbor_m": fly_radius,
            "nodes": size, "edges": len(rows), "lengths_m": results}


def wilson(success, n):
    if not n:
        return None
    p, z = success / n, 1.959963984540054
    center = (p + z*z / (2*n)) / (1 + z*z/n)
    half = z * math.sqrt(p*(1-p)/n + z*z/(4*n*n)) / (1 + z*z/n)
    return max(0, center - half), min(1, center + half)


def describe(values, *, independent=True):
    data = np.array([value for value in values if value is not None], dtype=float)
    if not len(data):
        return None
    result = {"n": len(data), "mean": float(data.mean()), "median": float(np.median(data)),
              "sd": float(data.std(ddof=1)) if len(data) > 1 else None, "mean_ci95": None}
    if independent and len(data) >= 3:
        samples = np.random.default_rng(6026).choice(data, (2000, len(data)))
        result["mean_ci95"] = np.quantile(samples.mean(axis=1), [0.025, 0.975]).tolist()
    return result


def positive(row):
    return [item for item in row["queries"].values() if item["category"] == "positive"]


def success(row):
    items = positive(row)
    return sum(item["multimodal_length_m"] is not None for item in items) / len(items)


def metric_values(row, refs):
    samples = row["sampling"]
    edges = row["edge_counts"]
    reference = refs.get(row["room"], {}).get("lengths_m", {})
    stretch = [entry["multimodal_length_m"] / reference[name]
               for name, entry in row["queries"].items()
               if reference.get(name) and entry["multimodal_length_m"] is not None]
    routes = [entry["multimodal_length_m"] for entry in positive(row)
              if entry["multimodal_length_m"] is not None]
    return {
        "walk_attempts": samples["walk_samples"]["attempts"],
        "fly_attempts": samples["fly_samples"]["attempts"],
        "walk_regular": samples["walk_samples"]["unique_valid_positions"],
        "fly_regular": samples["fly_samples"]["unique_valid_positions"],
        "walk_rejected": samples["walk_samples"]["rejected_attempts"],
        "fly_rejected": samples["fly_samples"]["rejected_attempts"],
        "staging_added": samples["additional_staging_nodes"],
        "usable_staging_positions": samples["usable_staging_positions"],
        "nodes": samples["final_nodes"], "edges": samples["final_directed_edges"],
        "walk_nodes": samples["final_walk_nodes"], "fly_nodes": samples["final_fly_nodes"],
        **{f"{kind.lower()}_edges": edges[kind] for kind in edges},
        "generation_ms": 1000 * row["generation_s"],
        "calibration_ms": 1000 * row["calibration_s"],
        "total_ms": 1000 * row["total_s"],
        "peak_rss_mib": row["peak_process_rss_bytes"] / 2**20,
        "incremental_rss_mib": row["peak_incremental_rss_bytes"] / 2**20,
        "python_peak_mib": row.get("python_allocation_peak_bytes", 0) / 2**20 or None,
        **{f"profile_{phase}_ms": (row["profile_attributed_s"][phase] * 1000
                                 if "profile_attributed_s" in row else None)
           for phase in ("sampling", "candidate_validation", "neighbor_discovery",
                         "edge_validation", "transition_validation", "other")},
        "snapshot_kib": row["snapshot"]["bytes"] / 1024,
        "out_degree": row["mean_out_degree"],
        "walk_coverage": row["coverage"]["WALK"]["fraction"],
        "fly_coverage": row["coverage"]["FLY"]["fraction"],
        "weak": row["weak_components"], "strong": row["strong_components"],
        "largest_weak": row["largest_weak_fraction"], "largest_strong": row["largest_strong_fraction"],
        "isolated": row["isolated_nodes"], "success": success(row),
        "walk_success": sum(item["walk_length_m"] is not None for item in positive(row)) / len(positive(row)),
        "fly_helped": sum(item["walk_length_m"] is None and item["multimodal_length_m"] is not None
                          for item in positive(row)),
        "length_m": float(np.mean(routes)) if routes else None,
        "stretch": float(np.mean(stretch)) if stretch else None,
    }


def summarize(rows, references):
    grouped = defaultdict(list)
    for row in rows:
        if "coverage" in row:
            key = row["room"], row["regime"], row["budget"]
            grouped[(*key, row["method"])].append(row)
            if row["method"] == METHODS[0] and row["regime"] == "attempt" and row["budget"] == "medium":
                grouped[(row["room"], "accepted", row["budget"], row["method"])].append(row)
    summary, paired = [], []
    for (room, regime, budget, method), trials in grouped.items():
        values = [metric_values(row, references) for row in trials]
        outcomes = {}
        for name, query in trials[0]["queries"].items():
            count = sum(row["queries"][name]["multimodal_length_m"] is not None for row in trials)
            outcomes[name] = {"category": query["category"], "successes": count,
                              "trials": len(trials), "rate": count / len(trials),
                              "wilson95": wilson(count, len(trials)) if method != METHODS[0] else None}
        summary.append({
            "room": room, "regime": regime, "budget": budget, "method": method,
            "runs": len(trials),
            "query_outcomes": outcomes,
            "positive_successes": sum(item["successes"] for item in outcomes.values()
                                      if item["category"] == "positive"),
            "positive_trials": sum(item["trials"] for item in outcomes.values()
                                   if item["category"] == "positive"),
            "metrics": {metric: describe([v[metric] for v in values], independent=method != METHODS[0])
                        for metric in values[0]},
            "lattice_timing_repeat_ms": describe(
                [time * 1000 for r in trials for time in r.get("lattice_timing_repeat_s", [])],
                independent=False,
            ),
        })
        if method != METHODS[2]:
            continue
        uniform = {row["seed"]: row for row in grouped.get((room, regime, budget, METHODS[1]), [])}
        pairs = [(metric_values(row, references), metric_values(uniform[row["seed"]], references))
                 for row in trials if row["seed"] in uniform]
        paired_metrics = {}
        for key in ("success", "walk_coverage", "fly_coverage", "total_ms", "nodes", "edges",
                    "incremental_rss_mib", "length_m"):
            changes = [a[key] - b[key] for a, b in pairs if a[key] is not None and b[key] is not None]
            paired_metrics[key] = describe(changes)
        common_routes = [
            row["queries"][name]["multimodal_length_m"]
            - uniform[row["seed"]]["queries"][name]["multimodal_length_m"]
            for row in trials if row["seed"] in uniform
            for name, item in row["queries"].items()
            if item["category"] == "positive" and item["multimodal_length_m"] is not None
            and uniform[row["seed"]]["queries"][name]["multimodal_length_m"] is not None
        ]
        paired.append({"room": room, "regime": regime, "budget": budget,
                       "contrast": "Halton minus Uniform (paired seed)", "metrics": paired_metrics,
                       "common_reachable_route_delta_m": describe(common_routes, independent=False)})
    return summary, paired


def csv_summary(path, summary):
    with path.open("w", newline="", encoding="utf-8") as stream:
        columns = ["room", "regime", "budget", "method", "runs", "positive_successes", "positive_trials"]
        writer = csv.writer(stream, lineterminator="\n")
        metrics = list(summary[0]["metrics"])
        writer.writerow(columns + [f"{metric}.{stat}" for metric in metrics
                                   for stat in ("mean", "median", "sd", "ci95_low", "ci95_high")])
        for row in summary:
            line = [row[key] for key in columns]
            for metric in metrics:
                stats = row["metrics"][metric] or {}
                line.extend([stats.get("mean"), stats.get("median"), stats.get("sd"),
                             *(stats.get("mean_ci95") or [None, None])])
            writer.writerow(line)


def plots(output, summary):
    rooms = list(dict.fromkeys(row["room"] for row in summary))
    chosen = {(row["room"], row["method"]): row for row in summary
              if row["regime"] == "attempt" and row["budget"] == "medium"}
    panels = [
        ("graph_size", ("nodes", "edges"), ("Final nodes", "Directed edges")),
        ("runtime", ("generation_ms",), ("Generation time (ms)",)),
        ("memory", ("python_peak_mib",), ("Peak traced Python allocations (MiB)",)),
        ("coverage", ("walk_coverage", "fly_coverage"), ("WALK coverage", "FLY coverage")),
        ("reachability", ("success", "walk_success"), ("Multimodal query success", "WALK-only query success")),
    ]
    labels = [name.replace("_", " ") if name != "ground_only" else "doorway" for name in rooms]
    for filename, metrics, titles in panels:
        fig = Figure(figsize=(11, 4 * len(metrics)), layout="constrained", facecolor="white")
        FigureCanvasAgg(fig)
        axes = fig.subplots(len(metrics), 1, squeeze=False)[:, 0]
        for axis, metric, title in zip(axes, metrics, titles):
            for index, method in enumerate(METHODS):
                xs, medians, spread = [], [], []
                for room_id, room in enumerate(rooms):
                    group = chosen.get((room, method)) or {}
                    stats = group.get("metrics", {}).get(metric)
                    if metric == "generation_ms" and method == METHODS[0]:
                        stats = group.get("lattice_timing_repeat_ms") or stats
                    if stats:
                        xs.append(room_id + (index - 1) * 0.23)
                        medians.append(stats["median"])
                        spread.append(stats["sd"] or 0)
                axis.bar(xs, medians, 0.22, color=COLORS[method], label=LABELS[method],
                         yerr=spread if metric == "generation_ms" else None, capsize=2)
            axis.set_xticks(range(len(rooms)), labels, rotation=25, ha="right")
            axis.set_title(title, loc="left")
            axis.grid(axis="y", alpha=0.2)
            axis.set_axisbelow(True)
            if metric in {"walk_coverage", "fly_coverage", "success", "walk_success"}:
                axis.set_ylim(0, 1.08)
        axes[0].legend(frameon=False, ncols=3, loc="best")
        fig.suptitle("Stage 6 · medium candidate-attempt budget")
        fig.savefig(output / f"{filename}.png", dpi=155)


def render_graphs(output, wall):
    world = wall.to_world()
    lattice = lattice_case(wall, world, BUDGETS["medium"])
    from m4_planning_core.stage5_fixtures import prm_config
    builds = [multimodal.build_multimodal_graph(world, lattice.config)]
    builds.extend(prm.build_prm_graph(world, prm_config(wall, seed=0), method) for method in METHODS[1:])
    for method, build in zip(METHODS, builds):
        build.snapshot(graph_revision=1, map_id=wall.name, map_revision=1).save(
            output / f"solid_wall_{LABELS[method].lower()}_graph.json",
        )
    for three_d in (False, True):
        fig = Figure(figsize=(13, 4.3), layout="constrained")
        FigureCanvasAgg(fig)
        axes = fig.subplots(1, 3, subplot_kw={"projection": "3d"} if three_d else {})
        for axis, method, build in zip(axes, METHODS, builds):
            for movement in MovementType:
                lines = [tuple(_xyz(build.graph.nodes[i]) for i in (edge.source_id, edge.target_id))
                         for edge in build.graph.edges.values() if edge.movement_type is movement]
                if not three_d:
                    lines = [[p[:2] for p in line] for line in lines if movement is MovementType.WALK]
                if lines:
                    collection = Line3DCollection if three_d else LineCollection
                    axis.add_collection(collection(lines, colors=MODE_COLORS[movement],
                                                   linewidths=0.48, alpha=0.35,
                                                   linestyles="dashed" if movement is MovementType.LAND else "solid"))
            for mode in NodeMode:
                points = [_xyz(node) for node in build.graph.nodes.values() if node.mode is mode]
                if points and (three_d or mode == NodeMode.WALK):
                    coordinates = np.array(points).T
                    if three_d:
                        axis.scatter(*coordinates, s=5, color=MODE_COLORS[mode.value], depthshade=False)
                    else:
                        axis.scatter(*coordinates[:2], s=5, color=MODE_COLORS[mode.value])
            if three_d:
                wall_box = wall.air.space.obstacles[0].box
                axis.bar3d(*wall_box.lower, *wall_box.size, color="#495267", alpha=0.33)
                axis.set(zlim=(0, 3), zlabel="z (m)", box_aspect=(4, 4, 3))
                axis.view_init(elev=24, azim=-62)
            else:
                axis.axvspan(1.75, 2.0, color="#495267", alpha=0.35)
                axis.set_aspect("equal")
            axis.set(xlim=(0, 4), ylim=(0, 4), xlabel="x (m)", ylabel="y (m)",
                     title=LABELS[method])
        fig.suptitle("Solid wall · medium budget · WALK / FLY / TAKEOFF / LAND" if three_d
                     else "Solid wall · medium budget · WALK plan")
        if three_d:
            fig.legend(handles=[Line2D([0], [0], color=color, label=mode,
                                       linestyle="--" if mode == "LAND" else "-")
                                for mode, color in MODE_COLORS.items()],
                       loc="outside lower center", ncols=4, frameon=False)
        fig.savefig(output / ("solid_wall_3d.png" if three_d else "solid_wall_plan.png"), dpi=155)


def measured_lattice_profiles(rows, cases, path):
    """Collect the equivalent instrumented repeats for each medium lattice."""
    profiles = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    for row in rows:
        if row["method"] != METHODS[0] or row["budget"] != "medium":
            continue
        if row["id"] not in profiles:
            case = cases[row["room"]]
            world = case.to_world()
            lattice = lattice_case(case, world, BUDGETS["medium"])
            build = multimodal.build_multimodal_graph(world, lattice.config)
            assert snapshot_metrics(build, case.name) == row["snapshot"]
            profiles[row["id"]] = profile_build(world, build)
            atomic_json(path, profiles)
        row.update(profiles[row["id"]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    rows = checkpoint_rows(args.output_dir / "runs.jsonl")
    sensitivity = [
        row | {"id": "corridor_sensitivity/" + row["id"], "regime": "accepted_stride_1"}
        for row in checkpoint_rows(args.output_dir / "corridor_sensitivity/runs.jsonl")
    ]
    failures = [row["id"] for row in rows + sensitivity if row["audit"] and not row["audit"]["passed"]]
    if failures:
        raise SystemExit(f"Independent correctness blocker: {failures}")
    cases = {case.name: case for case in scenarios()}
    measured_lattice_profiles(rows, cases, args.output_dir / "lattice_profiles.json")
    references = {name: reference_lengths(cases[name]) for name in ("empty", "solid_wall", "ground_only")}
    combined = rows + sensitivity
    pilot = [row | {"id": "pilot/" + row["id"]}
             for row in checkpoint_rows(args.output_dir / "pilot_runs.jsonl")]
    summary, paired = summarize(combined, references)
    atomic_json(args.output_dir / "summary.json", {"groups": summary, "paired": paired})
    atomic_json(args.output_dir / "route_references.json", references)
    audit_rows = [row for row in combined + pilot if row["audit"]]
    atomic_json(args.output_dir / "audit_summary.json", {
        "build_trials": len(combined) + len(pilot), "main_build_trials": len(rows),
        "corridor_sensitivity_trials": len(sensitivity), "pilot_trials": len(pilot),
        "audited_builds": len(audit_rows),
        "audits": [
            {"id": row["id"], "passed": row["audit"]["passed"],
             "false_accepts": len(row["audit"]["false_accepts"]),
             "false_rejects": (None if row["audit"]["false_rejects"] is None
                               else len(row["audit"]["false_rejects"])),
             "emitted_nodes": row["sampling"]["final_nodes"],
             "emitted_edges": row["sampling"]["final_directed_edges"]}
            for row in audit_rows
        ],
    })
    csv_summary(args.output_dir / "summary.csv", summary)
    plots(args.output_dir, summary)
    render_graphs(args.output_dir, cases["solid_wall"])


if __name__ == "__main__":
    main()
