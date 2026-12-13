"""Reproduce the Stage 5 synthetic smoke comparison and independent audits."""

import argparse
from collections import Counter
from dataclasses import asdict, replace
from itertools import combinations
import json
import math
from pathlib import Path
from time import perf_counter

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
import numpy as np
import scipy

from m4_planning_core.analytic_geometry import check_point, check_segment
from m4_planning_core.graph import MovementType, NodeMode
from m4_planning_core.graph_snapshot import GraphSnapshot
from m4_planning_core.multimodal import MultimodalBuild, build_multimodal_graph
from m4_planning_core.prm import PrmBuild, PrmMethod, build_prm_graph
from m4_planning_core.room import load_room_config
from m4_planning_core.stage4_fixtures import MultimodalScenario
from m4_planning_core.stage5_fixtures import (
    FLY_ATTEMPTS, SMOKE_SEED, WALK_ATTEMPTS, make_prm_scenarios, prm_config,
)
from scripts.audit_stage4_multimodal import _route_plot, _xyz, audit_scenario, diagnostic_route


LATTICE = "deterministic_multimodal_lattice"
LABELS = {LATTICE: "Deterministic lattice", PrmMethod.UNIFORM: "Uniform Random", PrmMethod.HALTON: "Halton"}
ENDPOINT_RADIUS_M = 0.55


def audit_prm(case: MultimodalScenario, build: PrmBuild) -> dict:
    """Independently check room geometry and the configured WALK candidate policy."""
    assert case.ground.surface.flat, "the smoke oracle assumes flat ground"
    rejected = []
    graph = build.graph
    radius = build.config.walk.footprint_radius_m
    for sample in build.walk_samples:
        if not sample.check.valid and check_point(case.ground.space, sample.xy_m, radius).valid:
            rejected.append({"candidate": "WALK_sample", "xy_m": sample.xy_m,
                             "reason": sample.check.reason})
    walk = {node.id: _xyz(node) for node in graph.nodes.values() if node.mode is NodeMode.WALK}
    actual = {(edge.source_id, edge.target_id) for edge in graph.edges.values()
              if edge.movement_type is MovementType.WALK}
    for motion in build.walk_motions:
        if (motion.source_id, motion.target_id) not in actual:
            a, b = walk[motion.source_id], walk[motion.target_id]
            if check_segment(case.ground.space, a[:2], b[:2], radius).valid:
                rejected.append({"candidate": "WALK_motion", "start_xyz_m": a, "end_xyz_m": b,
                                 "source": motion.source_id, "target": motion.target_id})
    cap = build.config.walk_neighbor_radius_m
    k = build.config.walk_max_candidate_neighbors
    budget = build.config.walk_candidate_check_budget
    backfill = build.config.walk_backfill
    if k is None and budget is None:
        pairs = {(a, b) for a, b in combinations(walk, 2) if math.dist(walk[a], walk[b]) <= cap}
        expected = pairs | {(b, a) for a, b in pairs}
        policy_check = "all_walk_radius_neighbors_checked"
    else:
        expected = set()
        for source, point in walk.items():
            distances = sorted((math.dist(point, xyz), target)
                               for target, xyz in walk.items() if target != source)
            limit = budget if backfill or k is None else (k if budget is None else min(k, budget))
            accepted = 0
            for distance, target in distances[:limit]:
                if distance > cap:
                    break
                expected.add((source, target))
                if backfill and check_segment(case.ground.space, point[:2], walk[target][:2], radius).valid:
                    accepted += 1
                    if accepted == k:
                        break
        policy_check = ("all_walk_backfill_neighbors_checked" if backfill else
                        "all_walk_knn_neighbors_checked" if k is not None else "all_walk_radius_neighbors_checked")
    motions = {(motion.source_id, motion.target_id): motion.valid for motion in build.walk_motions}
    complete = (expected == set(motions) and len(motions) == len(build.walk_motions)
                and actual == {arc for arc, valid in motions.items() if valid})
    # The lattice's demonstrations look up its exact sample IDs. PRM uses
    # the common bounded endpoint regions in reachability_demo instead.
    geometry_case = replace(case, reachability_xyz=None, asymmetric_walk_xyz=None)
    result = audit_scenario(geometry_case, build, walk_false_rejects=rejected)
    result[policy_check] = complete
    result["passed"] &= complete and len(set(walk.values())) == len(walk)
    return result


def reachability_demo(case: MultimodalScenario, build: MultimodalBuild | PrmBuild) -> dict:
    if case.reachability_xyz is None:
        return {}
    graph = build.graph
    walkers = [node for node in graph.nodes.values() if node.mode is NodeMode.WALK]
    sites = []
    for nominal in case.reachability_xyz:
        candidates = [node for node in walkers if math.dist(_xyz(node), nominal) <= ENDPOINT_RADIUS_M]
        sites.append(min(candidates, key=lambda node: (math.dist(_xyz(node), nominal), node.id))
                     if candidates else None)
    start, goal = sites
    demo = {"anchor_xyz_m": case.reachability_xyz, "endpoint_region_radius_m": ENDPOINT_RADIUS_M,
            "start_id": start.id if start else None, "goal_id": goal.id if goal else None}
    if start is None or goal is None:
        return demo | {"walk_only_reachable": None, "multimodal_reachable": None,
                       "route_edge_ids": None, "route_modes": [], "status": "missing_endpoint_sample"}
    walk = diagnostic_route(graph, start.id, goal.id, walk_only=True)
    combined = diagnostic_route(graph, start.id, goal.id)
    modes = [graph.edges[key].movement_type.value for key in combined or ()]
    return demo | {
        "start_xyz_m": _xyz(start), "goal_xyz_m": _xyz(goal),
        "walk_only_reachable": walk is not None, "multimodal_reachable": combined is not None,
        "route_edge_ids": combined, "route_modes": modes,
        "status": "blocked" if combined is None else "reachable",
    }


def sampling_counts(build: MultimodalBuild | PrmBuild) -> dict:
    ground = build.walk_graph.candidates if isinstance(build, MultimodalBuild) else build.walk_samples
    walk_points = {(sample.x_m, sample.y_m) if isinstance(build, MultimodalBuild) else sample.xy_m
                   for sample in ground if sample.check.valid}
    fly_points = {sample.xyz_m for sample in build.fly_samples if sample.check.valid}
    stage_points = {pair.xyz_m for pair in build.staging_pairs if pair.usable}
    walk_count = sum(node.mode is NodeMode.WALK for node in build.graph.nodes.values())
    fly_count = sum(node.mode is NodeMode.FLY for node in build.graph.nodes.values())

    def samples(items, unique) -> dict:
        valid = sum(item.check.valid for item in items)
        return {"attempts": len(items), "valid_attempts": valid,
                "rejected_attempts": len(items) - valid, "unique_valid_positions": len(unique),
                "duplicate_valid_attempts": valid - len(unique),
                "reasons": dict(Counter(item.check.reason for item in items if not item.check.valid))}

    return {
        "walk_samples": samples(ground, walk_points), "fly_samples": samples(build.fly_samples, fly_points),
        "usable_staging_positions": len(stage_points), "additional_staging_nodes": fly_count - len(fly_points),
        "takeoff_only_pairs": sum(pair.usable and pair.takeoff.valid and not pair.land.valid
                                  for pair in build.staging_pairs),
        "land_only_pairs": sum(pair.usable and pair.land.valid and not pair.takeoff.valid
                               for pair in build.staging_pairs),
        "final_walk_nodes": walk_count, "final_fly_nodes": fly_count,
        "final_nodes": len(build.graph.nodes), "final_directed_edges": len(build.graph.edges),
    }


def _distribution(path: Path, case: MultimodalScenario, builds: dict) -> None:
    figure = Figure(figsize=(12.1, 7.6), layout="constrained", facecolor="white")
    FigureCanvasAgg(figure)
    axes = figure.subplots(2, 3)
    bounds = case.ground.space.bounds
    for col, (method, build) in enumerate(builds.items()):
        graph = build.graph
        for row, mode in enumerate(NodeMode):
            axis = axes[row, col]
            nodes = [node for node in graph.nodes.values() if node.mode is mode]
            color = "#317764" if mode is NodeMode.WALK else "#266ba7"
            axis.scatter([node.x_m for node in nodes], [node.y_m for node in nodes],
                         s=14, color=color, alpha=0.74)
            if mode is NodeMode.FLY:
                stages = sorted({pair.xyz_m for pair in build.staging_pairs if pair.usable})
                axis.scatter([point[0] for point in stages], [point[1] for point in stages],
                             s=16, facecolors="none", edgecolors="#ad5a22")
            for region in case.ground.space.obstacles:
                axis.axvspan(region.box.lower[0], region.box.upper[0], color="#354255",
                             alpha=0.24, zorder=0)
            axis.set(xlim=(bounds.lower[0], bounds.upper[0]), ylim=(bounds.lower[1], bounds.upper[1]),
                     xlabel="x [m]", ylabel="y [m]", aspect="equal",
                     title=f"{LABELS[method]}\n{len(nodes)} {mode.value} nodes")
            axis.grid(alpha=0.18)
            axis.set_axisbelow(True)
    figure.suptitle("Solid-wall room · node distributions projected onto XY",
                    fontsize=16, fontweight="bold")
    figure.legend(handles=[
        Line2D([], [], marker="o", color="#317764", linestyle="none", label="WALK"),
        Line2D([], [], marker="o", color="#266ba7", linestyle="none", label="FLY"),
        Line2D([], [], marker="o", markerfacecolor="none", markeredgecolor="#ad5a22",
               linestyle="none", label="Staging position"),
    ], loc="outside lower center", ncols=3, frameon=False)
    figure.savefig(path, dpi=135)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("artifacts/stage_5"))
    parser.add_argument("--config", type=Path, default=Path("config/room.yaml"))
    parser.add_argument("--walk-attempts", type=int, default=WALK_ATTEMPTS)
    parser.add_argument("--fly-attempts", type=int, default=FLY_ATTEMPTS)
    parser.add_argument("--seed", type=int, default=SMOKE_SEED)
    args = parser.parse_args()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    scenarios = make_prm_scenarios(load_room_config(args.config))
    reports, timing = {}, {}
    for case in scenarios:
        world = case.to_world()
        cfg = prm_config(case, walk_attempts=args.walk_attempts,
                         fly_attempts=args.fly_attempts, seed=args.seed)
        reports[case.name], timing[case.name] = {}, {}
        builds = {}
        for method in (LATTICE, *PrmMethod):
            start = perf_counter()
            if method == LATTICE:
                build = build_multimodal_graph(world, case.config)
            else:
                build = build_prm_graph(world, cfg, method)
            timing[case.name][method] = perf_counter() - start
            if isinstance(build, MultimodalBuild):
                audit = audit_scenario(case, build)
            else:
                audit = audit_prm(case, build)
            builds[method] = build
            audit["budget"] = sampling_counts(build)
            audit["reachability"] = reachability_demo(case, build)
            reports[case.name][method] = audit
            print(f"{case.name} / {method}: {audit['nodes']} {audit['edges']}, "
                  f"{len(audit['false_accepts'])} false accepts, {len(audit['false_rejects'])} false rejects",
                  flush=True)

            if case.name == "solid_wall" and isinstance(build, PrmBuild):
                short = "uniform_random" if method is PrmMethod.UNIFORM else "halton"
                snapshot = output / f"{short}_graph.json"
                build.snapshot(graph_revision=1, map_id=case.name, map_revision=1).save(snapshot)
                audit["snapshot_roundtrip"] = GraphSnapshot.load(snapshot).to_graph() == build.graph
                audit["passed"] &= audit["snapshot_roundtrip"]
                demo = audit["reachability"]
                if demo["start_id"] is not None and demo["goal_id"] is not None:
                    _route_plot(output / f"{short}_plan.png", case, build.graph, demo, three_d=False)
                    _route_plot(output / f"{short}_3d.png", case, build.graph, demo, three_d=True)
        if case.name == "solid_wall":
            _distribution(output / "node_distribution.png", case, builds)

    passed = all(audit["passed"] for methods in reports.values() for audit in methods.values())
    payload = {
        "passed": passed, "scope": "synthetic smoke comparison",
        "numpy_version": np.__version__, "scipy_version": scipy.__version__,
        "fixtures": {case.name: asdict(case) for case in scenarios},
        "prm_settings": {case.name: prm_config(case, walk_attempts=args.walk_attempts,
                                              fly_attempts=args.fly_attempts, seed=args.seed).settings()
                         for case in scenarios},
        "results": reports,
    }
    (output / "multimodal_audit.json").write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8",
    )
    (output / "smoke_timings.json").write_text(
        json.dumps({"unit": "seconds", "scope": "one graph build per case and method; excludes audit, "
                    "snapshot export and rendering", "build_times": timing},
                   indent=2, allow_nan=False) + "\n", encoding="utf-8",
    )
    print(f"Saved Stage 5 snapshots, figures and audit to {output}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
