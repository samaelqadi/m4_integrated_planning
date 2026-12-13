"""Compare fixed and mathematically selected WALK PRM radii on paired samples."""

import argparse
import csv
from dataclasses import asdict, replace
import math
from pathlib import Path
from time import perf_counter

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Patch

from m4_planning_core.graph import NodeMode
from m4_planning_core.prm import PrmMethod
from m4_planning_core.prm_calibration import (
    RadiusChoice, build_sampled_ground_prm, estimate_ground_area, estimated_acceptance_probability,
    estimated_sampling_attempts, fit_shape_model, original_radius, sample_walk_to_target,
    solve_shape_radius, target_accepted_nodes,
)
from m4_planning_core.stage5_fixtures import prm_config
from scripts.audit_stage5_prm import audit_prm
from scripts.benchmark_stage6 import ATTACH_M, WALK_RADIUS, atomic_json, scenarios
from scripts.benchmark_stage6_analysis import evaluate, probe_points, queries


PILOT = (
    ("empty", 0.50, 6), ("solid_wall", 0.50, 6), ("ground_only", 0.50, 6),
    ("narrow_corridor", 0.50, 6), ("narrow_corridor", 0.40, 4), ("narrow_corridor", 0.60, 8),
)
FOCUSED = (
    ("empty", 0.50, 6), ("solid_wall", 0.50, 6), ("ground_only", 0.50, 6),
    ("narrow_corridor", 0.40, 4), ("narrow_corridor", 0.50, 4), ("narrow_corridor", 0.60, 4),
    ("narrow_corridor", 0.40, 6),
)
POLICIES = {"fixed": "Fixed 0.80 m", "original": "Full-circle radius", "shape": "Shape-adjusted radius"}
METHODS = {PrmMethod.UNIFORM: "Uniform Random", PrmMethod.HALTON: "Scrambled Halton"}
RESULT_FIELDS = (
    "candidate_directions", "walk_edges", "candidate_degree", "valid_edge_degree",
    "audit_passed", "false_accepts", "false_rejects", "queries_reached", "queries_total",
    "ground_0_start_links", "ground_0_goal_links", "ground_0_length_m",
    "ground_1_start_links", "ground_1_goal_links", "ground_1_length_m",
)
MAX_RADIUS_M = 1.10


def plot_results(output, rows, configurations):
    figure = Figure(figsize=(9, 4.5), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.subplots(1, 2, sharex=True, sharey=True)
    plotted = [row for row in rows if row.get("candidate_degree") is not None]
    limit = max((max(row["candidate_degree"], row["circle_expected_degree"], row["shape_expected_degree"])
                 for row in plotted), default=1)
    for axis, (method, label) in zip(axes, METHODS.items()):
        subset = [row for row in plotted if row["sampler"] == method]
        for key, description, marker in (("circle_expected_degree", "Full-circle prediction", "o"),
                                         ("shape_expected_degree", "Shape prediction", "^")):
            axis.scatter([row[key] for row in subset], [row["candidate_degree"] for row in subset],
                         label=description, alpha=0.6, s=28, marker=marker)
        axis.plot([0, limit], [0, limit], color="0.55", linestyle="--", linewidth=1)
        axis.set(title=label, xlabel="Predicted candidates per node")
        axis.grid(alpha=0.2)
    axes[0].set_ylabel("Observed candidates per node")
    figure.legend(*axes[0].get_legend_handles_labels(), loc="outside lower center", ncols=2)
    figure.savefig(output / "degree_calibration.png", dpi=150)

    figure = Figure(figsize=(10, 4.7), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.subplots(1, 2, sharey=True)
    corridor = [(s, k) for room, s, k in configurations if room == "narrow_corridor"]
    for axis, (method, label) in zip(axes, METHODS.items()):
        for index, policy in enumerate(POLICIES):
            for tick, (spacing, goal) in enumerate(corridor):
                subset = [row for row in rows if row["room"] == "narrow_corridor" and row["sampler"] == method
                          and row["spacing_m"] == spacing and row["target_degree"] == goal
                          and row["radius_policy"] == policy and row.get("queries_total")]
                xpos = tick + (index - 1) * 0.22
                if subset:
                    rate = sum(row["queries_reached"] for row in subset) / sum(row["queries_total"] for row in subset)
                    axis.bar(xpos, rate, width=0.22, color=f"C{index}")
                else:
                    axis.plot(xpos, 0, "x", color=f"C{index}")
        axis.set(title=label, ylim=(-0.05, 1.05), xticks=range(len(corridor)),
                 xticklabels=[f"{s:.2f} m / k={k}" for s, k in corridor])
        axis.tick_params(axis="x", labelrotation=20)
        axis.grid(axis="y", alpha=0.22)
    axes[0].set_ylabel("Fraction of corridor queries reached")
    legend = [Patch(facecolor=f"C{index}", label=description)
              for index, description in enumerate(POLICIES.values())]
    figure.legend(handles=legend, loc="outside lower center", ncols=3,
                  title="Candidate spacing and target degree. Crosses indicate no radius result.")
    figure.savefig(output / "corridor_queries.png", dpi=150)


def prepare_calibration(cases, area_spacing_m):
    """Calculate the area and shape once for each fixture in a benchmark run."""
    contexts = {}
    for room, case in cases.items():
        world = case.to_world()
        points = probe_points(case)
        tick = perf_counter()
        area = estimate_ground_area(world, case.config.walk, spacing_m=area_spacing_m)
        area_ms = (perf_counter() - tick) * 1000
        tick = perf_counter()
        shape = fit_shape_model(area)
        shape_ms = (perf_counter() - tick) * 1000
        anchors = queries(case, points)
        if room == "solid_wall":
            # The Stage 6 queries crossed the wall with flight. Both are
            # negative controls when this study removes the airspace layer.
            anchors = [(*query[:-1], "impossible") for query in anchors]
        contexts[room] = world, points, anchors, area, shape, area_ms, shape_ms

    return contexts


def sampling_budget(area, spacing, max_attempts):
    target = target_accepted_nodes(area.valid_area_m2, spacing)
    probability = estimated_acceptance_probability(area.valid_area_m2, area.sampling_area_m2)
    estimated = estimated_sampling_attempts(target, probability)
    cap = min(max_attempts, max(estimated + 10, 2 * estimated)) if estimated else 0
    return target, probability, estimated, cap


def run_study(output, *, configurations, seeds, area_spacing_m=0.01, max_attempts=1000,
              max_radius_m=MAX_RADIUS_M):
    """Flush each paired result, including rows with an infeasible radius."""
    configurations, seeds = tuple(configurations), tuple(seeds)
    if not configurations or not seeds or any(degree <= 0 for _, _, degree in configurations):
        raise ValueError("the study needs configurations with positive degrees and at least one seed")
    output.mkdir(parents=True)
    names = {room for room, _, _ in configurations}
    cases = {case.name: replace(case, air=None) for case in scenarios() if case.name in names}
    contexts = prepare_calibration(cases, area_spacing_m)

    atomic_json(output / "settings.json", {
        "rooms": {room: asdict(case) for room, case in cases.items()},
        "queries": {room: context[2] for room, context in contexts.items()},
        "configurations": configurations, "seeds": list(seeds), "samplers": list(METHODS),
        "area_probe_spacing_m": area_spacing_m, "max_attempts": max_attempts,
        "max_radius_m": max_radius_m, "fixed_radius_m": WALK_RADIUS,
        "walk_attachment_radius_m": ATTACH_M[NodeMode.WALK],
    })

    rows, writer = [], None
    with (output / "runs.csv").open("x", newline="", encoding="utf-8") as stream:
        for room, spacing, target_degree in configurations:
            case = cases[room]
            world, points, anchors, area, shape, area_ms, shape_ms = contexts[room]
            tick = perf_counter()
            target_n, probability, estimated, cap = sampling_budget(area, spacing, max_attempts)
            budget_ms = (perf_counter() - tick) * 1000
            for seed in seeds:
                for method in METHODS:
                    tick = perf_counter()
                    sample = sample_walk_to_target(world, case.config.walk, method, seed,
                                                   target=target_n, attempt_cap=cap)
                    sample_ms = (perf_counter() - tick) * 1000
                    n = len(sample.nodes)
                    sampling_status = sample.status if target_n else "no_valid_area"
                    base = {
                        "room": room, "spacing_m": spacing, "target_degree": target_degree,
                        "sampler": method, "seed": seed, "valid_area_m2": area.valid_area_m2,
                        "sampling_area_m2": area.sampling_area_m2, "acceptance_estimate": probability,
                        "target_n": target_n, "estimated_attempts": estimated, "attempt_cap": cap,
                        "actual_attempts": len(sample.samples), "accepted_n": n,
                        "rejected_samples": sample.rejected, "duplicate_samples": sample.duplicates,
                        "sampling_status": sampling_status, "sampling_ms": sample_ms,
                        "area_setup_ms": area_ms, "budget_calculation_ms": budget_ms,
                    }
                    config = prm_config(case, walk_attempts=len(sample.samples), fly_attempts=0, seed=seed)
                    endpoint_counts = None
                    for policy in POLICIES:
                        tick = perf_counter()
                        if policy == "fixed":
                            choice = (RadiusChoice("ok", radius_m=WALK_RADIUS) if WALK_RADIUS <= max_radius_m
                                      else RadiusChoice("max_radius_exceeded", uncapped_radius_m=WALK_RADIUS))
                        elif policy == "original":
                            choice = original_radius(n, area.valid_area_m2, target_degree,
                                                     max_radius_m=max_radius_m)
                        else:
                            choice = solve_shape_radius(shape, n, target_degree, max_radius_m=max_radius_m)
                        radius_ms = (perf_counter() - tick) * 1000
                        radius = choice.radius_m
                        used_shape_ms = shape_ms if policy == "shape" else 0
                        row = base | {
                            "radius_policy": policy, "radius_status": choice.status,
                            "radius_m": radius, "uncapped_radius_m": choice.uncapped_radius_m,
                            "max_expected_degree": choice.max_expected_degree,
                            "circle_expected_degree": None, "shape_expected_degree": None,
                            "shape_setup_ms": used_shape_ms, "radius_calculation_ms": radius_ms,
                            "parameter_calculation_ms": area_ms + budget_ms + used_shape_ms + radius_ms,
                            "connect_ms": None, "graph_generation_ms": None, "evaluation_ms": None,
                            "cached_total_ms": budget_ms + sample_ms + radius_ms,
                            "total_ms": area_ms + used_shape_ms + budget_ms + sample_ms + radius_ms,
                            **dict.fromkeys(RESULT_FIELDS),
                        }
                        if radius is not None:
                            tick = perf_counter()
                            build = build_sampled_ground_prm(
                                world, replace(config, walk_neighbor_radius_m=radius), method, sample,
                            )
                            connect_ms = (perf_counter() - tick) * 1000
                            tick = perf_counter()
                            audit = audit_prm(case, build)
                            if not audit["passed"]:
                                atomic_json(output / "failed_audit.json", {"trial": row, "audit": audit})
                                raise RuntimeError("independent graph audit failed")
                            result = evaluate(case, world, build, points, anchors)["queries"]
                            counts = [(q["start_links"], q["goal_links"]) for q in result.values()]
                            if endpoint_counts is not None and counts != endpoint_counts:
                                raise RuntimeError("paired radius policies changed query attachments")
                            endpoint_counts = counts
                            evaluation_ms = (perf_counter() - tick) * 1000
                            directions, edges = len(build.walk_motions), len(build.graph.edges)
                            row.update(
                                circle_expected_degree=(max(0, n - 1) * math.pi * radius ** 2
                                                        / area.valid_area_m2 if area.valid_area_m2 else 0),
                                shape_expected_degree=shape.expected_degree(n, radius),
                                candidate_directions=directions, walk_edges=edges,
                                candidate_degree=directions / n if n else 0,
                                valid_edge_degree=edges / n if n else 0,
                                audit_passed=True, false_accepts=len(audit["false_accepts"]),
                                false_rejects=len(audit["false_rejects"]),
                                queries_reached=sum(q["walk_length_m"] is not None for q in result.values()),
                                queries_total=len(result),
                                connect_ms=connect_ms, graph_generation_ms=sample_ms + connect_ms,
                                evaluation_ms=evaluation_ms,
                            )
                            for name, query in result.items():
                                for metric in ("start_links", "goal_links", "length_m"):
                                    key = "walk_length_m" if metric == "length_m" else metric
                                    row[f"{name}_{metric}"] = query[key]
                            row["total_ms"] += connect_ms + evaluation_ms
                            row["cached_total_ms"] += connect_ms + evaluation_ms
                        if writer is None:
                            writer = csv.DictWriter(stream, fieldnames=list(row))
                            writer.writeheader()
                        writer.writerow(row)
                        stream.flush()
                        rows.append(row)
    plot_results(output, rows, configurations)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--pilot", action="store_true")
    parser.add_argument("--seeds", type=int, default=None)
    parser.add_argument("--area-spacing-m", type=float, default=0.01)
    parser.add_argument("--max-radius-m", type=float, default=MAX_RADIUS_M)
    args = parser.parse_args()
    seed_count = args.seeds if args.seeds is not None else (1 if args.pilot else 5)
    if seed_count < 1:
        parser.error("--seeds must be positive")
    run_study(args.output_dir, configurations=PILOT if args.pilot else FOCUSED,
              seeds=range(seed_count), area_spacing_m=args.area_spacing_m,
              max_radius_m=args.max_radius_m)
    print(f"Saved Stage 7.1 results to {args.output_dir}")


if __name__ == "__main__":
    main()
