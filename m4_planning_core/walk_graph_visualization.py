"""Save a metric visualization of the real deterministic WALK graph."""

from __future__ import annotations

import argparse
from collections import Counter
import math
from pathlib import Path

from matplotlib import colors
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

from .adapter import SyntheticMapAdapter
from .room import RoomConfig, load_room_config, make_room_mapping_output
from .walk_graph import DeterministicWalkBuilder, WalkBuildConfig, WalkGraph
from .world import WorldModel


def plot_walk_graph(world: WorldModel, graph: WalkGraph,
                    room: RoomConfig | None = None) -> Figure:
    """Show environment, state filtering, and accepted WALK graph separately."""
    grid = world.geometry
    extent = (grid.origin_x_m,
              grid.origin_x_m + grid.cols * grid.resolution_m,
              grid.origin_y_m,
              grid.origin_y_m + grid.rows * grid.resolution_m)
    figure = Figure(figsize=(17.2, 6.9), facecolor='white', layout='constrained')
    FigureCanvasAgg(figure)
    axes = figure.subplots(1, 3)
    cmap = colors.ListedColormap(['#d4dce2', '#fbfcfd', '#536577'])
    norm = colors.BoundaryNorm([-1.5, -0.5, 0.5, 1.5], cmap.N)
    for axis in axes:
        axis.imshow(world.occupancy, origin='lower', extent=extent,
                    interpolation='nearest', cmap=cmap, norm=norm)
        axis.set_xlim(extent[:2])
        axis.set_ylim(extent[2:])
        axis.set_aspect('equal')
        axis.set_xlabel('x [m]')
        axis.set_ylabel('y [m]')
        axis.set_xticks(np.arange(math.ceil(extent[0]), extent[1] + 0.01))
        axis.set_yticks(np.arange(math.ceil(extent[2]), extent[3] + 0.01))
        axis.grid(color='#b8c5d0', alpha=0.35, linewidth=0.5)
    axes[0].set_title('1  Known environment', loc='left', fontweight='semibold')
    axes[1].set_title(f'2  Candidate → valid node\n'
                      f'{len(graph.candidates)} candidates · '
                      f'{len(graph.nodes)} valid nodes', loc='left',
                      fontweight='semibold')
    axes[2].set_title(f'3  Valid motion → metric edge\n'
                      f'{len(graph.nodes)} nodes · {len(graph.edges)} edges',
                      loc='left',
                      fontweight='semibold')
    if room:
        wall_x = (room.wall_x_min_m + room.wall_x_max_m) / 2
        door_y = (room.doorway_y_min_m + room.doorway_y_max_m) / 2
        axes[0].annotate('Doorway', xy=(wall_x, door_y),
                         xytext=(wall_x + 0.65, door_y + 0.4),
                         color='#173a58', fontsize=9,
                         arrowprops={'arrowstyle': '->', 'color': '#173a58'},
                         bbox={'facecolor': 'white', 'edgecolor': 'none',
                               'alpha': 0.85})
    accepted = np.array([(node.x_m, node.y_m) for node in graph.nodes],
                        dtype=float).reshape(-1, 2)
    rejected = np.array([(candidate.x_m, candidate.y_m)
                         for candidate in graph.candidates
                         if not candidate.check.valid],
                        dtype=float).reshape(-1, 2)
    for axis in axes[1:]:
        if len(rejected):
            axis.scatter(rejected[:, 0], rejected[:, 1], marker='x',
                         color='#ba4d48', s=13, linewidths=0.8, zorder=4)
        if len(accepted):
            axis.scatter(accepted[:, 0], accepted[:, 1], color='#155b9b',
                         s=8, edgecolors='white', linewidths=0.15, zorder=3)
    by_id = {node.id: node for node in graph.nodes}
    segments = [((by_id[edge.source_id].x_m, by_id[edge.source_id].y_m),
                 (by_id[edge.target_id].x_m, by_id[edge.target_id].y_m))
                for edge in graph.edges]
    if segments:
        edge_lines = LineCollection(segments, colors='#1d88a2',
                                    linewidths=0.55, alpha=0.32, zorder=2)
        axes[2].add_collection(edge_lines)
    figure.legend(handles=[
        Patch(facecolor='#fbfcfd', edgecolor='#b8c5d0', label='Known free'),
        Patch(facecolor='#536577', label='Occupied'),
        Line2D([], [], marker='o', linestyle='none', color='#155b9b',
               label='Valid WALK node'),
        Line2D([], [], marker='x', linestyle='none', color='#ba4d48',
               label='Rejected candidate'),
        Line2D([], [], color='#1d88a2', label='Validated WALK edge'),
    ], loc='upper center', bbox_to_anchor=(0.5, -0.015),
        ncol=5, frameon=False, fontsize=9)
    figure.suptitle('Deterministic WALK graph from the active WorldModel',
                    fontsize=15, fontweight='bold')
    config = graph.config
    figure.text(0.5, -0.085,
                f'Map cell {grid.resolution_m:g} m · node stride '
                f'{config.node_stride_cells} cells · footprint radius '
                f'{config.footprint_radius_m:g} m · max support variation '
                f'{config.max_support_variation_m:g} m · max step '
                f'{config.max_step_height_m:g} m',
                ha='center', fontsize=8.5, color='#425466')
    return figure


def main() -> None:
    """Build and render the WALK graph with explicitly supplied robot limits."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--footprint-radius', type=float, required=True,
                        metavar='METRES')
    parser.add_argument('--max-support-variation', type=float, required=True,
                        metavar='METRES')
    parser.add_argument('--max-step-height', type=float, required=True,
                        metavar='METRES')
    parser.add_argument('--node-stride-cells', type=int, required=True)
    args = parser.parse_args()
    limits = WalkBuildConfig(
        footprint_radius_m=args.footprint_radius,
        max_support_variation_m=args.max_support_variation,
        max_step_height_m=args.max_step_height,
        node_stride_cells=args.node_stride_cells,
    )
    room = load_room_config(args.config)
    world = SyntheticMapAdapter().to_world(make_room_mapping_output(room))
    graph = DeterministicWalkBuilder(limits).build(world)
    figure = plot_walk_graph(world, graph, room)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(args.output, dpi=180, bbox_inches='tight')
    counts = Counter(candidate.check.reason for candidate in graph.candidates
                     if not candidate.check.valid)
    print(f'Saved WALK graph: {args.output.resolve()}')
    print(f'Candidates: {len(graph.candidates)}; nodes: {len(graph.nodes)}; '
          f'edges: {len(graph.edges)}')
    print(f'Rejected candidate reasons: {dict(sorted(counts.items()))}')
    print('Robot limits are explicit inputs; validate them against M4 hardware.')


if __name__ == '__main__':
    main()
