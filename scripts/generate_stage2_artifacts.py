"""Render the Stage 2 fixtures and save the current independent safety audit."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle

from m4_planning_core.analytic_geometry import Box
from m4_planning_core.room import load_room_config
from m4_planning_core.test_rooms import AirRoom, GroundRoom, check_probe, make_air_rooms, make_ground_rooms
from m4_planning_core.walk_geometry_audit import WalkAudit, audit_walk
from m4_planning_core.walk_graph import WalkGraph


FREE = "#eaf5f2"
OBSTACLE = "#384b5d"
UNKNOWN = "#a87536"
NODE = "#17618b"
EDGE = "#558f9d"
FAIL = "#b51e41"
REJECT = "#bd6929"


def _rectangle(box: Box, **styles) -> Rectangle:
    return Rectangle(box.lower, *box.size, **styles)


def plot_ground(room: GroundRoom, graph: WalkGraph, audit: WalkAudit) -> Figure:
    figure = Figure(figsize=(7.2, 7.2), layout="constrained", facecolor="white")
    FigureCanvasAgg(figure)
    axis = figure.subplots()
    axis.set_facecolor(FREE)
    (x_min, y_min), (x_max, y_max) = room.space.bounds.lower, room.space.bounds.upper
    world_extent = (x_min, x_max, y_min, y_max)
    legends = [Patch(facecolor=FREE, edgecolor="#c2d8d2", label="Known free ground")]

    if room.surface.rise_per_m_x:
        elevation = axis.imshow(room.to_world().elevation_m, extent=world_extent,
                                origin="lower", cmap="Blues", alpha=0.5)
        figure.colorbar(elevation, ax=axis, label="Ground z [m]", shrink=0.78)
    if room.surface.platform is not None:
        axis.add_patch(_rectangle(room.surface.platform.box, facecolor="#c3dce8",
                                  edgecolor=NODE, linestyle="--", zorder=1))
        legends.append(Patch(facecolor="#c3dce8", edgecolor=NODE,
                             label=f"Platform +{room.surface.platform_rise_m:g} m"))
    for region in room.space.obstacles:
        axis.add_patch(_rectangle(region.box, facecolor=OBSTACLE, zorder=2))
    if room.space.obstacles:
        legends.append(Patch(facecolor=OBSTACLE, label="Analytic obstacle"))
    for region in room.space.unknown:
        axis.add_patch(_rectangle(region.box, facecolor="#f8e6c8", edgecolor=UNKNOWN,
                                  hatch="///", zorder=2))
    if room.space.unknown:
        legends.append(Patch(facecolor="#f8e6c8", edgecolor=UNKNOWN, hatch="///",
                             label="Unknown ground"))

    blocked_edges = {item.edge_index for item in audit.false_accepts if item.kind == "edge"}
    blocked_nodes = {item.node_ids[0] for item in audit.false_accepts if item.kind == "node"}
    xy = {node.id: (node.x_m, node.y_m) for node in graph.nodes}
    edges = [(xy[edge.source_id], xy[edge.target_id]) for edge in graph.edges]
    if edges:
        axis.add_collection(LineCollection(
            [line for index, line in enumerate(edges) if index not in blocked_edges],
            colors=EDGE, linewidths=0.65, alpha=0.58, zorder=3,
        ))
        legends.append(Line2D([], [], color=EDGE, label="WALK edge"))
    if xy:
        xs, ys = zip(*xy.values())
        axis.scatter(xs, ys, color=NODE, s=8, zorder=4)
        legends.append(Line2D([], [], color=NODE, marker="o", markersize=4,
                              linestyle="none", label="WALK node"))
    if blocked_edges:
        axis.add_collection(LineCollection(
            [edges[index] for index in sorted(blocked_edges)],
            colors=FAIL, linewidths=2.6, zorder=5,
        ))
    if blocked_nodes:
        xs, ys = zip(*(xy[node_id] for node_id in sorted(blocked_nodes)))
        axis.scatter(xs, ys, color=FAIL, marker="x", s=35, zorder=6)
    if blocked_edges or blocked_nodes:
        legends.append(Line2D([], [], color=FAIL, linewidth=2.5, label="Unsafe acceptance"))
    missed = [item.points_m[0] for item in audit.false_rejects or () if item.kind == "node"]
    if missed:
        xs, ys = zip(*missed)
        axis.scatter(xs, ys, edgecolors=REJECT, facecolors="none", s=18, zorder=5)
        legends.append(Line2D([], [], markerfacecolor="none", markeredgecolor=REJECT,
                              marker="o", linestyle="none", label="Geometric false reject"))

    axis.set(xlim=(x_min, x_max), ylim=(y_min, y_max), xlabel="x [m]", ylabel="y [m]",
             aspect="equal")
    axis.grid(color="#a8b8bf", alpha=0.28, linewidth=0.6)
    axis.set_axisbelow(True)
    figure.suptitle(room.name.replace("_", " ").capitalize(), fontsize=16, fontweight="bold")
    title = (f"{audit.nodes:,} WALK nodes   /   {audit.edges:,} edges   /   "
             f"{len(audit.false_accepts)} unsafe accepts")
    axis.set_title(title, color=FAIL if audit.false_accepts else OBSTACLE, fontsize=10)
    axis.legend(handles=legends, loc="upper center", bbox_to_anchor=(0.5, -0.12),
                frameon=False, ncols=3, fontsize=8)
    return figure


def plot_air(room: AirRoom, results: list[dict]) -> Figure:
    figure = Figure(figsize=(9.4, 5.9), layout="constrained", facecolor="white")
    FigureCanvasAgg(figure)
    grid = figure.add_gridspec(1, 2, width_ratios=(1.65, 1))
    axis = figure.add_subplot(grid[0], projection="3d", computed_zorder=False)
    notes = figure.add_subplot(grid[1])
    notes.set_axis_off()
    for regions, color, alpha in ((room.space.obstacles, OBSTACLE, 0.28),
                                  (room.space.unknown, UNKNOWN, 0.20)):
        for region in regions:
            axis.bar3d(*region.box.lower, *region.box.size, color=color, alpha=alpha,
                       edgecolor=color, linewidth=0.8, shade=False, zorder=1)
    for index, (probe, result) in enumerate(zip(room.probes, results), start=1):
        reason = result["result"]["reason"]
        color = NODE if reason is None else UNKNOWN if reason == "unknown" else FAIL
        axis.plot(*zip(probe.start, probe.end), color=color, linewidth=2.3, zorder=5)
        axis.scatter(*probe.end, color=color, s=17, depthshade=False, zorder=6)
        axis.text(*probe.end, f" {index}", color=color, fontsize=9, fontweight="bold", zorder=7)
        y = 0.84 - (index - 1) * 0.105
        notes.text(0.02, y, f"{index}   {probe.name}", color=color, fontsize=10,
                   fontweight="bold", transform=notes.transAxes)
        status = "Geometrically clear" if reason is None else reason.replace("_", " ").capitalize()
        notes.text(0.09, y - 0.043, status, color=OBSTACLE, fontsize=8, transform=notes.transAxes)

    limits = tuple(zip(room.space.bounds.lower, room.space.bounds.upper))
    axis.set(xlim=limits[0], ylim=limits[1], zlim=limits[2],
             xlabel="x [m]", ylabel="y [m]", zlabel="z [m]")
    axis.set_box_aspect(room.space.bounds.size)
    axis.view_init(elev=25, azim=-63)
    handles = [Patch(facecolor=OBSTACLE, alpha=0.28, label="Obstacle")]
    if room.space.unknown:
        handles.append(Patch(facecolor=UNKNOWN, alpha=0.28, label="Unknown volume"))
    notes.legend(handles=handles, loc="lower left", frameon=False, fontsize=9)
    notes.text(0.02, 0.95, f"Test clearance radius {room.clearance_m:g} m", fontsize=10,
               transform=notes.transAxes)
    figure.suptitle(room.name.replace("_", " ").capitalize(), fontsize=16, fontweight="bold")
    return figure


def _probe_records(room: GroundRoom | AirRoom) -> list[dict]:
    records = []
    for probe in room.probes:
        result = check_probe(room, probe)
        records.append({"probe": asdict(probe), "result": asdict(result),
                        "matches_expectation": result.reason == probe.expected})
    return records


def generate(output_dir: Path, ground_rooms: tuple[GroundRoom, ...],
             air_rooms: tuple[AirRoom, ...], graph_rooms: frozenset[str] = frozenset()) -> bool:
    output_dir.mkdir(parents=True, exist_ok=True)
    report = {"ground_rooms": {}, "air_rooms": {}}
    passed = True
    for room in ground_rooms:
        graph, audit = audit_walk(room)
        probes = _probe_records(room)
        report["ground_rooms"][room.name] = {
            "fixture": asdict(room), "audit": asdict(audit), "probes": probes,
            "false_accept_count": len(audit.false_accepts),
            "false_reject_count": None if audit.false_rejects is None else len(audit.false_rejects),
            "passed": audit.passed and all(probe["matches_expectation"] for probe in probes),
        }
        print(f"{room.name}: {audit.nodes} nodes, {audit.edges} edges, "
              f"{len(audit.false_accepts)} false accepts", flush=True)
        for item in audit.false_accepts:
            print(f"  BLOCKER {item.kind} {item.node_ids} at {item.points_m}: "
                  f"{item.rule} ({item.region})", flush=True)
        plot_ground(room, graph, audit).savefig(output_dir / f"{room.name}.png", dpi=145)
        if room.name in graph_rooms:
            graph_path = output_dir / f"{room.name}_walk_graph.json"
            graph_path.write_text(json.dumps(asdict(graph), indent=2, allow_nan=False) + "\n",
                                  encoding="utf-8")
        passed &= report["ground_rooms"][room.name]["passed"]

    for room in air_rooms:
        probes = _probe_records(room)
        ok = all(probe["matches_expectation"] for probe in probes)
        report["air_rooms"][room.name] = {"fixture": asdict(room), "probes": probes, "passed": ok}
        print(f"{room.name}: {sum(probe['matches_expectation'] for probe in probes)}/"
              f"{len(probes)} analytic probes matched", flush=True)
        plot_air(room, probes).savefig(output_dir / f"{room.name}.png", dpi=145)
        passed &= ok

    report["passed"] = passed
    report_path = output_dir / "geometry_audit.json"
    report_path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Saved audit to {report_path}")
    return passed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("config/room.yaml"))
    parser.add_argument("--output-dir", type=Path, default=Path("artifacts/stage_2_1"))
    parser.add_argument("--graph-room", action="append", default=[], metavar="NAME",
                        help="Also save the complete WALK graph for this ground room")
    parser.add_argument("--room", help="Generate artifacts for just one room")
    args = parser.parse_args()
    ground_rooms = make_ground_rooms(load_room_config(args.config))
    air_rooms = make_air_rooms()
    if args.room:
        ground_rooms = tuple(room for room in ground_rooms if room.name == args.room)
        air_rooms = tuple(room for room in air_rooms if room.name == args.room)
        if not (ground_rooms or air_rooms):
            parser.error(f"unknown room {args.room!r}")
    graph_rooms = frozenset(args.graph_room)
    if not graph_rooms <= {room.name for room in ground_rooms}:
        parser.error("--graph-room must name a ground room included in the audit")
    return 0 if generate(args.output_dir, ground_rooms, air_rooms, graph_rooms) else 1


if __name__ == "__main__":
    raise SystemExit(main())
