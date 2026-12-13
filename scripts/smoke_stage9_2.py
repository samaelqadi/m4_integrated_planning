"""Run a bounded H=4/H=8 smoke check and independent geometric audit."""

import argparse
from collections import deque
import csv
from dataclasses import replace
import math
from pathlib import Path
from time import perf_counter

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle

from m4_planning_core.analytic_geometry import check_point, check_segment
from m4_planning_core.heading_lattice import HeadingMotion, build_heading_lattice, heading_attachments
from m4_planning_core.heading_validation import HeadingGroundState
from scripts.benchmark_stage6 import scenarios


CASES = {
    "empty": (2, (0.35, 0.625, 0.0), (3.125, 3.45, math.pi / 2)),
    "ground_only": (5, (1.10, 2.55, 0.0), (3.90, 2.55, 0.0)),
    "narrow_corridor": (1, (1.875, 0.65, math.pi / 2), (1.875, 3.35, math.pi / 2)),
}
ATTACH_DISTANCE_M = 0.55


def pose_motion_valid(space, radius, source, target, motion):
    """Independent flat-fixture check using dot/cross products and analytic boxes."""
    a, b = (source.x_m, source.y_m), (target.x_m, target.y_m)
    ux, uy = math.cos(source.yaw_rad), math.sin(source.yaw_rad)
    vx, vy = math.cos(target.yaw_rad), math.sin(target.yaw_rad)
    yaw_matches = math.hypot(ux - vx, uy - vy) <= 1e-9
    if motion is None:
        return a == b and source.z_m == target.z_m and yaw_matches
    if motion is HeadingMotion.ROTATE:
        return (a == b and source.z_m == target.z_m and not yaw_matches
                and check_point(space, a, radius).valid)
    dx, dy = b[0] - a[0], b[1] - a[1]
    distance = math.hypot(dx, dy)
    return (motion is HeadingMotion.FORWARD and yaw_matches and dx * ux + dy * uy > 0
            and abs(dx * uy - dy * ux) <= 1e-9 * distance
            and check_segment(space, a, b, radius).valid)


def audit_lattice(lattice, space, *, elevation_m=0):
    violations = []
    radius = lattice.config.footprint_radius_m
    for node_id, source in lattice.states.items():
        if source.z_m != elevation_m or not check_point(space, (source.x_m, source.y_m), radius).valid:
            violations.append((node_id, "invalid state"))
        for edge in lattice.outgoing[node_id]:
            target = lattice.states[edge.target_id]
            if not pose_motion_valid(space, radius, source, target, edge.motion):
                violations.append((node_id, edge.target_id, "invalid motion"))
            if edge.motion is HeadingMotion.ROTATE:
                turn = math.atan2(math.sin(target.yaw_rad - source.yaw_rad),
                                  math.cos(target.yaw_rad - source.yaw_rad))
                if (not math.isclose(turn, edge.turn_rad, abs_tol=1e-9)
                        or not math.isclose(abs(turn), math.tau / lattice.headings, abs_tol=1e-9)
                        or edge.length_m != 0):
                    violations.append((node_id, edge.target_id, "invalid turn feature"))
            elif edge.turn_rad != 0 or not math.isclose(edge.length_m, math.dist(
                    (source.x_m, source.y_m, source.z_m), (target.x_m, target.y_m, target.z_m))):
                violations.append((node_id, edge.target_id, "invalid translation feature"))
    return violations


def audit_links(lattice, space, endpoint, links, *, outgoing):
    violations = []
    radius = lattice.config.footprint_radius_m
    for link in links:
        state = lattice.states[link.node_id]
        source, target = (endpoint, state) if outgoing else (state, endpoint)
        steps = link.directed_steps(source, target)
        if steps:
            valid = all(pose_motion_valid(space, radius, step.source, step.target, step.motion)
                        for step in steps)
        else:
            valid = pose_motion_valid(space, radius, source, target, None)
        if not valid:
            violations.append((link.node_id, "invalid attachment"))
    return violations


def find_route(lattice, start_links, goal_links):
    """Directed BFS for a smoke witness. Each lattice action counts as one step."""
    reached = {link.node_id: None for link in start_links}
    goals = {link.node_id for link in goal_links}
    queue = deque(reached)
    while queue:
        node_id = queue.popleft()
        if node_id in goals:
            route = []
            while reached[node_id] is not None:
                source, edge = reached[node_id]
                route.append((source, edge))
                node_id = source
            return tuple(reversed(route))
        for edge in lattice.outgoing[node_id]:
            if edge.target_id not in reached:
                reached[edge.target_id] = (node_id, edge)
                queue.append(edge.target_id)
    return None


def draw(axis, space, lattice, route, start, goal, room):
    for region in space.obstacles:
        x, y = region.box.lower
        width, height = region.box.size
        axis.add_patch(Rectangle((x, y), width, height, facecolor="#e3e7ea", edgecolor="#65727a"))
    xy = sorted({(s.x_m, s.y_m) for s in lattice.states.values()})
    if xy:
        axis.scatter(*zip(*xy), s=10, color="#557278", label="Lattice position")
    for source_id, edge in route or ():
        a, b = lattice.states[source_id], lattice.states[edge.target_id]
        if edge.motion is HeadingMotion.ROTATE:
            axis.scatter(a.x_m, a.y_m, facecolors="none", edgecolors="#be4b18", s=75, zorder=4)
        else:
            axis.annotate("", xy=(b.x_m, b.y_m), xytext=(a.x_m, a.y_m),
                          arrowprops={"arrowstyle": "->", "color": "#145c88", "lw": 1.6})
    for pose, label in ((start, "S"), (goal, "G")):
        axis.quiver(pose.x_m, pose.y_m, math.cos(pose.yaw_rad), math.sin(pose.yaw_rad),
                    angles="xy", scale_units="xy", scale=4, color="#26303b", zorder=5)
        axis.annotate(label, (pose.x_m, pose.y_m), xytext=(1, 5), textcoords="offset points")
    (x0, y0), (x1, y1) = space.bounds.lower, space.bounds.upper
    axis.set(xlim=(x0, x1), ylim=(y0, y1), aspect="equal", xlabel="X (m)", ylabel="Y (m)",
             title=f"{room.replace('_', ' ').title()} · H={lattice.headings}")


def run(output):
    output.mkdir(parents=True)
    figure = Figure(figsize=(8, 10), layout="constrained")
    FigureCanvasAgg(figure)
    axes = figure.subplots(3, 2)
    figure.suptitle("Heading lattice route witnesses")
    figure.supxlabel("Blue arrows show lattice translations. Orange circles mark explicit turns.")
    fixtures = {case.name: case for case in scenarios()}
    rows = []
    for index, (room, (stride, a, b)) in enumerate(CASES.items()):
        case = fixtures[room]
        world = case.ground.to_world()
        space = case.ground.space
        z = case.ground.surface.base_z_m
        start, goal = (HeadingGroundState(x, y, z, yaw) for x, y, yaw in (a, b))
        config = replace(case.config.walk, node_stride_cells=stride)
        for column, headings in enumerate((4, 8)):
            tick = perf_counter()
            lattice = build_heading_lattice(world, config, headings=headings)
            generation_ms = 1000 * (perf_counter() - tick)
            starts = heading_attachments(world, lattice, start, outgoing=True, max_distance_m=ATTACH_DISTANCE_M)
            goals = heading_attachments(world, lattice, goal, outgoing=False, max_distance_m=ATTACH_DISTANCE_M)
            violations = audit_lattice(lattice, space, elevation_m=z)
            violations.extend(audit_links(lattice, space, start, starts, outgoing=True))
            violations.extend(audit_links(lattice, space, goal, goals, outgoing=False))
            route = find_route(lattice, starts, goals)
            counts = {m: sum(e.motion is m for arcs in lattice.outgoing.values() for e in arcs)
                      for m in HeadingMotion}
            rows.append({"room": room, "headings": headings, "stride_cells": stride,
                         "physical_positions": lattice.physical_positions, "heading_states": len(lattice.states),
                         "translation_edges": counts[HeadingMotion.FORWARD], "rotation_edges": counts[HeadingMotion.ROTATE],
                         "start_pose_xyz_yaw": (start.x_m, start.y_m, start.z_m, start.yaw_rad),
                         "goal_pose_xyz_yaw": (goal.x_m, goal.y_m, goal.z_m, goal.yaw_rad),
                         "start_attachments": len(starts), "goal_attachments": len(goals),
                         "reachable": route is not None,
                         "route_lattice_translations": sum(e.motion is HeadingMotion.FORWARD for _, e in route) if route is not None else None,
                         "route_lattice_rotations": sum(e.motion is HeadingMotion.ROTATE for _, e in route) if route is not None else None,
                         "generation_ms": generation_ms, "feasibility_violations": len(violations),
                         "violation_details": violations})
            draw(axes[index, column], space, lattice, route, start, goal, room)
    with (output / "summary.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    figure.savefig(output / "heading_routes.png", dpi=145)
    return 1 if any(row["feasibility_violations"] for row in rows) else 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    raise SystemExit(run(parser.parse_args().output_dir))
