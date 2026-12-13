"""Run independent Stage 4 geometry checks and synthetic reachability demos."""

import argparse
from collections import Counter, deque
from collections.abc import Iterable
from dataclasses import asdict
from itertools import combinations
import json
import math
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
from mpl_toolkits.mplot3d.art3d import Line3DCollection

from m4_planning_core.analytic_geometry import check_point, check_segment
from m4_planning_core.graph import DirectedGraph, MovementType, Node, NodeMode, validate_graph
from m4_planning_core.graph_snapshot import GraphSnapshot
from m4_planning_core.multimodal import MultimodalBuild, build_multimodal_graph
from m4_planning_core.room import load_room_config
from m4_planning_core.stage4_fixtures import MultimodalScenario, make_multimodal_scenarios
from m4_planning_core.transition_fixtures import TransitionCase, analytic_transition_reason
from m4_planning_core.walk_geometry_audit import audit_walk


def _xyz(node: Node) -> tuple[float, float, float]:
    return node.x_m, node.y_m, node.z_m


def diagnostic_route(graph: DirectedGraph, start: int, goal: int, *, walk_only: bool = False):
    """Unweighted reachability witness for this synthetic audit."""
    parent = {start: None}
    pending = deque([start])
    while pending:
        node_id = pending.popleft()
        if node_id == goal:
            route = []
            while parent[node_id] is not None:
                edge = graph.edges[parent[node_id]]
                route.append(edge.id)
                node_id = edge.source_id
            return list(reversed(route))
        for edge_id in sorted(graph.out_edges[node_id]):
            edge = graph.edges[edge_id]
            if walk_only and edge.movement_type is not MovementType.WALK:
                continue
            if edge.target_id not in parent:
                parent[edge.target_id] = edge_id
                pending.append(edge.target_id)
    return None


def _weak_components(graph: DirectedGraph, mode: NodeMode) -> int:
    remaining = {node.id for node in graph.nodes.values() if node.mode is mode}
    count = 0
    while remaining:
        count += 1
        pending = [remaining.pop()]
        while pending:
            node_id = pending.pop()
            for edge_id in graph.out_edges[node_id] | graph.in_edges[node_id]:
                edge = graph.edges[edge_id]
                other = edge.target_id if edge.source_id == node_id else edge.source_id
                if other in remaining:
                    remaining.remove(other)
                    pending.append(other)
    return count


def _transition_reason(case: MultimodalScenario, walk, fly, movement: MovementType):
    if walk[:2] != fly[:2] or fly[2] != walk[2] + case.config.staging_height_m:
        return "not_the_configured_vertical_path"
    limits = case.config.takeoff if movement is MovementType.TAKEOFF else case.config.land
    return analytic_transition_reason(TransitionCase(
        case.name, movement.value, case.ground, case.air, walk, fly, limits,
    ))


def audit_scenario(
    case: MultimodalScenario, build: MultimodalBuild,
    *, walk_false_rejects: Iterable[dict] | None = None,
) -> dict:
    """Score actual accepted records against the original analytic geometry."""
    graph = build.graph
    validate_graph(graph)
    bad_accepts, bad_rejects, metric_errors = [], [], []
    config = case.config
    fly_nodes = {node.id: _xyz(node) for node in graph.nodes.values() if node.mode is NodeMode.FLY}
    fly_by_position = {point: node_id for node_id, point in fly_nodes.items()}
    edge_keys = {(edge.movement_type, edge.source_id, edge.target_id) for edge in graph.edges.values()}

    for node in graph.nodes.values():
        point = _xyz(node)
        if node.mode is NodeMode.WALK:
            result = check_point(case.ground.space, point[:2], config.walk.footprint_radius_m)
            height_ok = point[2] == case.ground.surface.base_z_m  # Stage 4 rooms have flat ground.
        elif case.air is not None:
            result = check_point(case.air.space, point, config.fly_clearance_m)
            height_ok = True
        else:
            bad_accepts.append({"node": node.id, "mode": node.mode.value, "reason": "no_airspace"})
            continue
        if not result.valid or not height_ok:
            bad_accepts.append({"node": node.id, "mode": node.mode.value,
                                "reason": result.reason or "ground_height"})

    for edge in graph.edges.values():
        start, end = _xyz(graph.nodes[edge.source_id]), _xyz(graph.nodes[edge.target_id])
        mode = edge.movement_type
        horizontal = math.dist(start[:2], end[:2])
        delta_z = end[2] - start[2]
        expected = (math.dist(start, end), horizontal, delta_z, math.atan2(delta_z, horizontal))
        actual = (edge.length_m, edge.horizontal_length_m, edge.delta_z_m, edge.slope_rad)
        if any(value is None or not math.isclose(value, want, rel_tol=1e-12, abs_tol=1e-12)
               for value, want in zip(actual, expected)):
            metric_errors.append(edge.id)

        if mode is MovementType.WALK:
            reason = check_segment(case.ground.space, start[:2], end[:2],
                                   config.walk.footprint_radius_m).reason
        elif case.air is None:
            reason = "no_airspace"
        elif mode is MovementType.FLY:
            reason = check_segment(case.air.space, start, end, config.fly_clearance_m).reason
            if expected[0] > config.fly_neighbor_radius_m:
                reason = "outside_neighbor_radius"
        else:
            walk, fly = (start, end) if mode is MovementType.TAKEOFF else (end, start)
            reason = _transition_reason(case, walk, fly, mode)
        if reason is not None:
            bad_accepts.append({"edge": edge.id, "mode": mode.value, "reason": reason})

    # Each sampler supplies the rejects for its own candidate and neighbor policy.
    legacy_metric_errors = ()
    if walk_false_rejects is None:
        _, walk_audit = audit_walk(case.ground)
        legacy_metric_errors = walk_audit.metric_mismatches
        bad_rejects.extend({"candidate": "WALK", **asdict(finding)}
                           for finding in walk_audit.false_rejects or ())
    else:
        bad_rejects.extend(walk_false_rejects)
    for sample in build.fly_samples:
        if not sample.check.valid and check_point(case.air.space, sample.xyz_m,
                                                  config.fly_clearance_m).valid:
            bad_rejects.append({"candidate": "FLY_sample", "xyz_m": sample.xyz_m,
                                "reason": sample.check.reason})

    for motion in build.fly_motions:
        if (MovementType.FLY, motion.source_id, motion.target_id) not in edge_keys:
            a, b = fly_nodes[motion.source_id], fly_nodes[motion.target_id]
            if check_segment(case.air.space, a, b, config.fly_clearance_m).valid:
                bad_rejects.append({"candidate": "FLY_motion", "source": motion.source_id,
                                    "target": motion.target_id, "reason": motion.check.reason})

    stage_directions_complete = True
    for pair in build.staging_pairs:
        walk = _xyz(graph.nodes[pair.walk_id])
        if not pair.position.valid and check_point(case.air.space, pair.xyz_m,
                                                   config.fly_clearance_m).valid:
            bad_rejects.append({"candidate": "staging_position", "walk_id": pair.walk_id,
                                "reason": pair.position.reason})
        stage_id = fly_by_position.get(pair.xyz_m)
        for direction, start, end, production in (
            (MovementType.TAKEOFF, pair.walk_id, stage_id, pair.takeoff),
            (MovementType.LAND, stage_id, pair.walk_id, pair.land),
        ):
            emitted = (direction, start, end) in edge_keys
            stage_directions_complete &= emitted == production.valid
            if not emitted and _transition_reason(case, walk, pair.xyz_m, direction) is None:
                bad_rejects.append({"candidate": direction.value, "walk_id": pair.walk_id,
                                    "phase": production.phase, "reason": production.reason})

    # This deliberately uses a brute-force radius check, independent of the spatial hash.
    expected_pairs = {(a, b) for a, b in combinations(fly_nodes, 2)
                      if math.dist(fly_nodes[a], fly_nodes[b]) <= config.fly_neighbor_radius_m}
    expected_directions = expected_pairs | {(b, a) for a, b in expected_pairs}
    motions = {(motion.source_id, motion.target_id): motion.check.valid
               for motion in build.fly_motions}
    actual_fly_arcs = {(edge.source_id, edge.target_id) for edge in graph.edges.values()
                       if edge.movement_type is MovementType.FLY}
    no_fly_neighbors = []
    for point in sorted({pair.xyz_m for pair in build.staging_pairs if pair.usable}):
        node_id = fly_by_position[point]
        if not any(graph.edges[edge_id].movement_type is MovementType.FLY
                   for edge_id in graph.out_edges[node_id] | graph.in_edges[node_id]):
            no_fly_neighbors.append(node_id)

    walk_positions = {_xyz(node): node.id for node in graph.nodes.values()
                      if node.mode is NodeMode.WALK}
    components = {mode.value: _weak_components(graph, mode) for mode in NodeMode}
    demo = {}
    if case.reachability_xyz:
        start, goal = (walk_positions[point] for point in case.reachability_xyz)
        walk = diagnostic_route(graph, start, goal, walk_only=True)
        combined = diagnostic_route(graph, start, goal)
        witness = [graph.edges[edge_id].movement_type.value for edge_id in combined or ()]
        demo = {"start_id": start, "goal_id": goal, "walk_only_reachable": walk is not None,
                "multimodal_reachable": combined is not None, "route_edge_ids": combined,
                "route_modes": witness,
                "passes": walk is None and {"TAKEOFF", "FLY", "LAND"} <= set(witness)}
    if case.asymmetric_walk_xyz:
        walk_id = walk_positions[case.asymmetric_walk_xyz]
        pair = next(pair for pair in build.staging_pairs if pair.walk_id == walk_id)
        stage_id = fly_by_position.get(pair.xyz_m)
        demo = {
            "walk_id": walk_id, "staging_id": stage_id,
            "takeoff": asdict(pair.takeoff), "land": asdict(pair.land),
            "takeoff_arc": (MovementType.TAKEOFF, walk_id, stage_id) in edge_keys,
            "land_arc": (MovementType.LAND, stage_id, walk_id) in edge_keys,
        }
    node_counts = Counter(node.mode.value for node in graph.nodes.values())
    edge_counts = Counter(edge.movement_type.value for edge in graph.edges.values())
    consistent = (
        set(motions) == expected_directions and len(motions) == len(build.fly_motions)
        and actual_fly_arcs == {arc for arc, valid in motions.items() if valid}
        and stage_directions_complete and len(fly_by_position) == len(fly_nodes)
        and len(edge_keys) == len(graph.edges)
        and not legacy_metric_errors
    )
    return {
        "fly_available": build.fly_available,
        "nodes": {mode.value: node_counts[mode.value] for mode in NodeMode},
        "edges": {mode.value: edge_counts[mode.value] for mode in MovementType},
        "weak_components_by_mode": components, "staging_without_fly_neighbor": no_fly_neighbors,
        "fly_sample_rejections": dict(Counter(sample.check.reason for sample in build.fly_samples
                                              if not sample.check.valid)),
        "fly_motion_rejections": dict(Counter(motion.check.reason for motion in build.fly_motions
                                              if not motion.check.valid)),
        "false_accepts": bad_accepts, "false_rejects": bad_rejects, "metric_errors": metric_errors,
        "all_radius_neighbors_checked": set(motions) == expected_directions,
        "demo": demo,
        "passed": consistent and not bad_accepts and not metric_errors and demo.get("passes", True),
    }


_MOVEMENT_COLORS = {"WALK": "#386c5e", "FLY": "#226caa", "TAKEOFF": "#b05b15", "LAND": "#960b60"}


def _route_plot(path: Path, case: MultimodalScenario, graph: DirectedGraph,
                demo: dict, *, three_d: bool) -> None:
    figure = Figure(figsize=(8.5, 6.7), layout="constrained", facecolor="white")
    FigureCanvasAgg(figure)
    axis = figure.add_subplot(projection="3d") if three_d else figure.add_subplot()
    room = case.ground.space.bounds
    for region in case.ground.space.obstacles:
        if not three_d:
            axis.add_patch(Rectangle(region.box.lower, *region.box.size, facecolor="#3a4757"))
    if three_d:
        for region in case.air.space.obstacles:
            axis.bar3d(*region.box.lower, *region.box.size, color="#3a4757", alpha=0.45,
                       shade=False)

    def points(edge):
        a, b = (graph.nodes[key] for key in (edge.source_id, edge.target_id))
        return (_xyz(a), _xyz(b)) if three_d else (_xyz(a)[:2], _xyz(b)[:2])

    collection = Line3DCollection if three_d else LineCollection
    for movement in (MovementType.WALK, MovementType.FLY):
        if not three_d and movement is MovementType.FLY:
            continue
        segments = [points(edge) for edge in graph.edges.values() if edge.movement_type is movement]
        if segments:
            axis.add_collection(collection(segments, colors=_MOVEMENT_COLORS[movement],
                                           alpha=0.18 if three_d else 0.50, linewidths=0.75))
    for node in graph.nodes.values():
        if not three_d and node.mode is NodeMode.WALK:
            axis.scatter(node.x_m, node.y_m, s=10, color=_MOVEMENT_COLORS["WALK"], zorder=3)

    for edge_id in demo["route_edge_ids"] or ():
        edge = graph.edges[edge_id]
        a, b = points(edge)
        color = _MOVEMENT_COLORS[edge.movement_type]
        if a == b:
            axis.scatter(*a, marker="^" if edge.movement_type is MovementType.TAKEOFF else "v",
                         s=100, color=color, edgecolors="white", zorder=8)
        else:
            axis.plot(*zip(a, b), color=color, linewidth=2.8, zorder=5)

    for label, node_id in (("Start", demo["start_id"]), ("Goal", demo["goal_id"])):
        xyz = _xyz(graph.nodes[node_id])
        if three_d:
            axis.scatter(*xyz, color="#132e43", s=36)
            axis.text(xyz[0], xyz[1], xyz[2] + 0.08, label, color="#132e43")
        else:
            axis.scatter(*xyz[:2], color="#132e43", s=60, marker="o", edgecolors="white", zorder=7)
            axis.annotate(label, xyz[:2], xytext=(8, -14), textcoords="offset points",
                          fontweight="bold", color="#132e43")

    axis.set(xlim=(room.lower[0], room.upper[0]), ylim=(room.lower[1], room.upper[1]),
             xlabel="x [m]", ylabel="y [m]")
    if three_d:
        axis.set(zlim=(0, case.air.space.bounds.upper[2]), zlabel="z [m]")
        axis.set_box_aspect(case.air.space.bounds.size)
        axis.view_init(elev=27, azim=-64)
    else:
        axis.set_aspect("equal")
    axis.grid(alpha=0.22)
    figure.suptitle("Flying over a ground partition", fontsize=16, fontweight="bold")
    status = f"WALK only {'reachable' if demo['walk_only_reachable'] else 'blocked'}"
    status += f"   ·   Multimodal {'reachable' if demo['multimodal_reachable'] else 'blocked'}"
    axis.set_title(status, fontsize=11)
    handles = [Line2D([], [], color=color, label=mode,
                      marker=("^" if mode == "TAKEOFF" else "v" if mode == "LAND" else None))
               for mode, color in _MOVEMENT_COLORS.items()]
    handles.append(Patch(facecolor="#3a4757", label="Partition"))
    figure.legend(handles=handles, loc="outside lower center", ncols=5, frameon=False, fontsize=9)
    figure.savefig(path, dpi=150)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/room.yaml"))
    parser.add_argument("--output-dir", type=Path, default=Path("artifacts/stage_4"))
    args = parser.parse_args()
    scenarios = make_multimodal_scenarios(load_room_config(args.config))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    reports = {}
    for case in scenarios:
        build = build_multimodal_graph(case.to_world(), case.config)
        report = audit_scenario(case, build)
        reports[case.name] = report
        print(f"{case.name}: {report['nodes']} {report['edges']}, "
              f"{len(report['false_accepts'])} false accepts, "
              f"{len(report['false_rejects'])} false rejects")
        if case.reachability_xyz:
            path = args.output_dir / "solid_wall_graph.json"
            snapshot = build.snapshot(graph_revision=1, map_id=case.name, map_revision=1)
            snapshot.save(path)
            report["snapshot_roundtrip"] = GraphSnapshot.load(path).to_graph() == build.graph
            report["passed"] &= report["snapshot_roundtrip"]
            _route_plot(args.output_dir / "solid_wall_plan.png", case, build.graph, report["demo"],
                        three_d=False)
            _route_plot(args.output_dir / "solid_wall_3d.png", case, build.graph, report["demo"],
                        three_d=True)

    passed = all(report["passed"] for report in reports.values())
    output = args.output_dir / "multimodal_audit.json"
    output.write_text(json.dumps({
        "passed": passed, "assumptions": "synthetic settings",
        "fixtures": {case.name: asdict(case) for case in scenarios}, "results": reports,
    }, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Saved audit, snapshot and figures to {args.output_dir}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
