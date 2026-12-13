"""Measure WALK PRM radius sensitivity with paired samples on two Stage 6 maps."""

import argparse
import csv
from dataclasses import asdict, replace
from pathlib import Path
from statistics import median
from time import perf_counter

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

from m4_planning_core.graph import NodeMode
from m4_planning_core.prm import PrmMethod, build_prm_graph
from m4_planning_core.stage5_fixtures import prm_config
from scripts.audit_stage5_prm import audit_prm, sampling_counts
from scripts.benchmark_stage6 import ATTACH_M, BUDGETS, WALK_RADIUS, atomic_json, scenarios
from scripts.benchmark_stage6_analysis import evaluate, probe_points, queries


ROOMS = {"ground_only": "Doorway", "narrow_corridor": "Narrow corridor"}
RADII_M = (0.45, WALK_RADIUS, 1.10)
WALK_ATTEMPTS = BUDGETS["medium"][0]
TRIAL_FIELDS = (
    "room", "method", "seed", "walk_radius_m", "walk_attempts", "walk_valid_attempts",
    "walk_rejected_attempts", "walk_nodes", "walk_motions_checked", "walk_edges",
    "strong_components", "isolated_nodes", "generation_ms", "queries_reached",
    "audit_passed", "false_accepts", "false_rejects",
)
QUERY_METRICS = ("start_links", "goal_links", "length_m")


def check_pair(previous, previous_metrics, build, metrics):
    """Check that widening the radius only adds arcs and preserves query endpoints."""
    if previous.walk_samples != build.walk_samples or previous.graph.nodes != build.graph.nodes:
        raise RuntimeError("WALK samples or nodes changed within a radius sweep")
    earlier_arcs = {(edge.source_id, edge.target_id) for edge in previous.graph.edges.values()}
    later_arcs = {(edge.source_id, edge.target_id) for edge in build.graph.edges.values()}
    if not earlier_arcs <= later_arcs:
        raise RuntimeError("Larger WALK radius removed a directed edge")
    for name, old in previous_metrics["queries"].items():
        new = metrics["queries"][name]
        if any(old[key] != new[key] for key in ("start_links", "goal_links")):
            raise RuntimeError(f"Endpoint attachments changed for {name}")
        old_length, new_length = old["walk_length_m"], new["walk_length_m"]
        if old_length is not None and (new_length is None or new_length > old_length + 1e-9):
            raise RuntimeError(f"Larger WALK radius worsened the shortest route for {name}")


def plot_study(path, rows):
    figure = Figure(figsize=(9, 6), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.subplots(2, 2, sharex=True)
    labels = {PrmMethod.UNIFORM: "Uniform Random", PrmMethod.HALTON: "Scrambled Halton"}
    for col, (room, title) in enumerate(ROOMS.items()):
        for method, label in labels.items():
            groups = [[row for row in rows if row["room"] == room and row["method"] == method
                       and row["walk_radius_m"] == radius] for radius in RADII_M]
            fraction = [sum(row["queries_reached"] for row in group)
                        / sum(row["queries_total"] for row in group) for group in groups]
            arcs = [median(row["walk_edges"] for row in group) for group in groups]
            axes[0, col].plot(RADII_M, fraction, marker="o", label=label)
            axes[1, col].plot(RADII_M, arcs, marker="o")
        axes[0, col].set(title=title, ylim=(-0.04, 1.04))
        axes[1, col].set(xlabel="WALK connection radius (m)", xticks=RADII_M, ylim=(0, None))
    axes[0, 0].set_ylabel("Fraction of queries reached")
    axes[1, 0].set_ylabel("Median directed WALK edges")
    for axis in axes.flat:
        axis.grid(alpha=0.22)
    figure.suptitle("Ground PRM radius sensitivity")
    figure.legend(*axes[0, 0].get_legend_handles_labels(), loc="outside lower center", ncols=2)
    figure.savefig(path, dpi=150)


def run_study(output, *, seeds):
    """Checkpoint one CSV row per completed build in a fresh output directory."""
    cases = {case.name: replace(case, air=None) for case in scenarios() if case.name in ROOMS}
    output.mkdir(parents=True)
    prepared = {}
    for room, case in cases.items():
        points = probe_points(case)
        prepared[room] = case.to_world(), points, queries(case, points)

    atomic_json(output / "settings.json", {
        "rooms": {room: asdict(case) for room, case in cases.items()},
        "queries": {room: prepared[room][2] for room in cases},
        "methods": list(PrmMethod), "seeds": list(seeds), "walk_radii_m": RADII_M,
        "walk_attempts": WALK_ATTEMPTS, "fly_attempts": 0,
        "walk_attachment_radius_m": ATTACH_M[NodeMode.WALK],
    })

    query_names = [query[0] for query in next(iter(prepared.values()))[2]]
    rows = []
    with (output / "runs.csv").open("x", newline="", encoding="utf-8") as stream:
        fields = (*TRIAL_FIELDS, "queries_total",
                  *(f"{name}_{metric}" for name in query_names for metric in QUERY_METRICS))
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        stream.flush()
        for room, case in cases.items():
            world, points, anchors = prepared[room]
            for seed in seeds:
                for method in PrmMethod:
                    config = prm_config(case, walk_attempts=WALK_ATTEMPTS, fly_attempts=0, seed=seed)
                    previous = previous_metrics = None
                    for radius in RADII_M:
                        settings = replace(config, walk_neighbor_radius_m=radius)
                        started = perf_counter()
                        build = build_prm_graph(world, settings, method)
                        generation_ms = (perf_counter() - started) * 1000
                        audit = audit_prm(case, build)
                        if not audit["passed"]:
                            atomic_json(output / "failed_audit.json", {
                                "room": room, "method": method, "seed": seed,
                                "walk_radius_m": radius, "audit": audit,
                            })
                            raise RuntimeError(f"Independent audit failed for {room}/{method}/{seed}/{radius}")

                        metrics = evaluate(case, world, build, points, anchors)
                        if previous is not None:
                            check_pair(previous, previous_metrics, build, metrics)
                        previous, previous_metrics = build, metrics
                        samples = sampling_counts(build)["walk_samples"]
                        row = {
                            "room": room, "method": method, "seed": seed, "walk_radius_m": radius,
                            "walk_attempts": samples["attempts"],
                            "walk_valid_attempts": samples["valid_attempts"],
                            "walk_rejected_attempts": samples["rejected_attempts"],
                            "walk_nodes": samples["unique_valid_positions"],
                            "walk_motions_checked": len(build.walk_motions),
                            "walk_edges": len(build.graph.edges),
                            "strong_components": metrics["strong_components"],
                            "isolated_nodes": metrics["isolated_nodes"],
                            "generation_ms": generation_ms, "audit_passed": audit["passed"],
                            "false_accepts": len(audit["false_accepts"]),
                            "false_rejects": len(audit["false_rejects"]),
                            "queries_total": len(anchors),
                            "queries_reached": sum(result["walk_length_m"] is not None
                                                   for result in metrics["queries"].values()),
                        }
                        for name, result in metrics["queries"].items():
                            for metric in QUERY_METRICS:
                                key = "walk_length_m" if metric == "length_m" else metric
                                row[f"{name}_{metric}"] = result[key]
                        writer.writerow(row)
                        stream.flush()
                        rows.append(row)
    plot_study(output / "connectivity.png", rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--seeds", type=int, default=2, help="Number of seeds starting from zero")
    args = parser.parse_args()
    if args.seeds < 1:
        parser.error("--seeds must be positive")
    run_study(args.output_dir, seeds=range(args.seeds))
    print(f"Saved {len(ROOMS) * args.seeds * len(PrmMethod) * len(RADII_M)} builds to {args.output_dir}")


if __name__ == "__main__":
    main()
