"""
Educational WALK-layer lattice versus MM-PRM sampling on the existing room.

This module demonstrates graph generation, not robot feasibility or path search.
Its point-occupancy and straight-line checks are deliberately simple demo rules.
No FLY clearance can be inferred from the current 2.5D WorldModel.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
from time import perf_counter

from matplotlib import colors
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

from .adapter import SyntheticMapAdapter
from .room import RoomConfig, load_room_config, make_room_mapping_output
from .world import Occupancy, WorldModel


DEFAULT_LEVELS = (35, 70, 130, 220)


@dataclass(frozen=True, eq=False)
class DemoGraph:
    """Candidate positions, accepted graph nodes, and valid undirected edges."""

    method: str
    candidates_xy: np.ndarray
    accepted_xy: np.ndarray
    rejected_xy: np.ndarray
    edges: tuple[tuple[int, int], ...]

    @property
    def attempted(self) -> int:
        """Return the number of candidate states evaluated."""
        return len(self.candidates_xy)


def demo_state_valid(world: WorldModel, x_m: float, y_m: float) -> bool:
    """
    Apply the demo rule: containing cell is FREE with known elevation.

    This is intentionally not the final WALK validity rule: footprint, support,
    steps, slope, and clearance need separate robot-specific definitions.
    """
    try:
        row, col = world.geometry.xy_to_cell(x_m, y_m)
    except (IndexError, ValueError):
        return False
    return bool(
        world.occupancy[row, col] == Occupancy.FREE
        and np.isfinite(world.elevation_m[row, col])
    )


def demo_edge_valid(world: WorldModel, start: np.ndarray, end: np.ndarray) -> bool:
    """Demo rule: sample the entire straight segment through known free cells."""
    distance_m = float(np.linalg.norm(end - start))
    intervals = max(1, math.ceil(distance_m / (world.geometry.resolution_m / 2)))
    for fraction in np.linspace(0.0, 1.0, intervals + 1):
        x_m, y_m = start + fraction * (end - start)
        if not demo_state_valid(world, float(x_m), float(y_m)):
            return False
    return True


def _split_candidates(
    world: WorldModel, positions: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    accepted = []
    rejected = []
    candidate_to_node = np.full(len(positions), -1, dtype=int)
    for index, (x_m, y_m) in enumerate(positions):
        if demo_state_valid(world, float(x_m), float(y_m)):
            candidate_to_node[index] = len(accepted)
            accepted.append((x_m, y_m))
        else:
            rejected.append((x_m, y_m))
    accepted_array = np.asarray(accepted, dtype=float).reshape(-1, 2)
    rejected_array = np.asarray(rejected, dtype=float).reshape(-1, 2)
    return accepted_array, rejected_array, candidate_to_node


def deterministic_lattice(world: WorldModel, spacing_m: float = 0.20) -> DemoGraph:
    """Evaluate fixed cell-like positions; connect four adjacent valid states."""
    if not math.isfinite(spacing_m) or spacing_m <= 0:
        raise ValueError('spacing_m must be finite and positive')
    grid = world.geometry
    nx = math.floor(grid.cols * grid.resolution_m / spacing_m + 1e-10)
    ny = math.floor(grid.rows * grid.resolution_m / spacing_m + 1e-10)
    if nx < 1 or ny < 1:
        raise ValueError('spacing_m is larger than the map extent')
    xs = grid.origin_x_m + (np.arange(nx) + 0.5) * spacing_m
    ys = grid.origin_y_m + (np.arange(ny) + 0.5) * spacing_m
    positions = np.asarray([(x, y) for y in ys for x in xs], dtype=float)
    accepted, rejected, lookup = _split_candidates(world, positions)
    edges = []
    for row in range(ny):
        for col in range(nx):
            first_candidate = row * nx + col
            first_node = lookup[first_candidate]
            if first_node < 0:
                continue
            for next_row, next_col in ((row, col + 1), (row + 1, col)):
                if next_row >= ny or next_col >= nx:
                    continue
                second_node = lookup[next_row * nx + next_col]
                if second_node >= 0 and demo_edge_valid(
                    world, accepted[first_node], accepted[second_node]
                ):
                    edges.append((int(first_node), int(second_node)))
    return DemoGraph('deterministic lattice', positions, accepted, rejected, tuple(edges))


def sampled_roadmap(world: WorldModel, sample_count: int, radius_m: float, seed: int) -> DemoGraph:
    """Sample WALK candidates; connect valid neighbours within radius R."""
    if isinstance(sample_count, bool) or not isinstance(sample_count, int) or sample_count < 1:
        raise ValueError('sample_count must be a positive integer')
    if not math.isfinite(radius_m) or radius_m <= 0:
        raise ValueError('radius_m must be finite and positive')
    grid = world.geometry
    lower = np.array([grid.origin_x_m, grid.origin_y_m])
    size = np.array([grid.cols * grid.resolution_m, grid.rows * grid.resolution_m])
    # With the same seed, LOW is an exact prefix of HIGH before filtering.
    positions = lower + np.random.default_rng(seed).random((sample_count, 2)) * size
    accepted, rejected, _ = _split_candidates(world, positions)
    edges = []
    for first in range(len(accepted)):
        distances = np.linalg.norm(accepted[first + 1:] - accepted[first], axis=1)
        for offset in np.flatnonzero(distances <= radius_m + 1e-12):
            second = first + 1 + int(offset)
            if demo_edge_valid(world, accepted[first], accepted[second]):
                edges.append((first, second))
    return DemoGraph('MM-PRM WALK samples', positions, accepted, rejected, tuple(edges))


def component_sizes(graph: DemoGraph) -> list[int]:
    """Validate graph connectivity; this does not search for a robot path."""
    neighbors = [[] for _ in range(len(graph.accepted_xy))]
    for first, second in graph.edges:
        neighbors[first].append(second)
        neighbors[second].append(first)
    seen = set()
    sizes = []
    for start in range(len(neighbors)):
        if start in seen:
            continue
        stack = [start]
        seen.add(start)
        size = 0
        while stack:
            current = stack.pop()
            size += 1
            for other in neighbors[current]:
                if other not in seen:
                    seen.add(other)
                    stack.append(other)
        sizes.append(size)
    return sorted(sizes, reverse=True)


def graph_metrics(graph: DemoGraph, elapsed_s: float) -> dict[str, float | int]:
    """Summarize generation and connectivity for a single illustrative run."""
    sizes = component_sizes(graph)
    count = len(graph.accepted_xy)
    return {
        'attempted': graph.attempted,
        'valid_nodes': count,
        'rejected': len(graph.rejected_xy),
        'edges': len(graph.edges),
        'components': len(sizes),
        'largest_component': sizes[0] if sizes else 0,
        'largest_fraction': sizes[0] / count if count else 0.0,
        'time_ms': elapsed_s * 1000,
    }


def _world_axes(axis, world: WorldModel, config: RoomConfig) -> None:
    grid = world.geometry
    extent = (
        grid.origin_x_m, grid.origin_x_m + grid.cols * grid.resolution_m,
        grid.origin_y_m, grid.origin_y_m + grid.rows * grid.resolution_m,
    )
    cmap = colors.ListedColormap(['#d5dbe0', '#fafbfd', '#536577'])
    norm = colors.BoundaryNorm([-1.5, -0.5, 0.5, 1.5], cmap.N)
    axis.imshow(world.occupancy, origin='lower', extent=extent,
                interpolation='nearest', cmap=cmap, norm=norm, zorder=0)
    axis.set_xlim(extent[:2])
    axis.set_ylim(extent[2:])
    axis.set_aspect('equal')
    axis.set_xlabel('x [m]')
    axis.set_ylabel('y [m]')
    axis.set_xticks(np.arange(math.ceil(extent[0]), extent[1] + 0.01, 1))
    axis.set_yticks(np.arange(math.ceil(extent[2]), extent[3] + 0.01, 1))
    axis.tick_params(labelsize=8)
    axis.grid(color='#a6b3bf', linewidth=0.45, alpha=0.35, zorder=1)


def _graph_marks(axis, graph: DemoGraph, *, sparse: bool = False) -> None:
    if graph.edges:
        segments = [(graph.accepted_xy[a], graph.accepted_xy[b]) for a, b in graph.edges]
        axis.add_collection(LineCollection(segments, colors='#1d88a2', linewidths=0.65,
                                           alpha=0.40 if sparse else 0.28, zorder=2))
    if len(graph.rejected_xy):
        axis.scatter(graph.rejected_xy[:, 0], graph.rejected_xy[:, 1],
                     marker='x', c='#b84c47', s=20, linewidths=0.9, zorder=4)
    if len(graph.accepted_xy):
        axis.scatter(graph.accepted_xy[:, 0], graph.accepted_xy[:, 1],
                     c='#155b9b', s=19 if sparse else 10, edgecolors='white',
                     linewidths=0.3, zorder=3)


def save_comparison(path: Path, world: WorldModel, config: RoomConfig,
                    lattice: DemoGraph, low: DemoGraph, high: DemoGraph,
                    radius_m: float) -> None:
    """Save one meeting-ready four-panel comparison in metric coordinates."""
    figure = Figure(figsize=(13.4, 11.5), facecolor='white', layout='constrained')
    FigureCanvasAgg(figure)
    axes = figure.subplots(2, 2)

    def graph_title(label: str, graph: DemoGraph) -> str:
        sizes = component_sizes(graph)
        component_word = 'component' if len(sizes) == 1 else 'components'
        return (f'{label}\n{len(graph.accepted_xy)} nodes · {len(graph.edges)} edges · '
                f'{len(sizes)} {component_word}')
    panels = [
        ('A  Environment only', None),
        (graph_title('B  Deterministic lattice', lattice), lattice),
        (graph_title(f'C  MM-PRM WALK · LOW, N={low.attempted}', low), low),
        (graph_title(f'D  MM-PRM WALK · HIGHER, N={high.attempted}', high), high),
    ]
    for axis, (title, graph) in zip(axes.flat, panels):
        _world_axes(axis, world, config)
        axis.set_title(title, loc='left', fontsize=12, fontweight='semibold', pad=9)
        if graph is not None:
            _graph_marks(axis, graph, sparse=graph is low)
    first = axes[0, 0]
    wall_x = (config.wall_x_min_m + config.wall_x_max_m) / 2
    door_y = (config.doorway_y_min_m + config.doorway_y_max_m) / 2
    first.annotate('Doorway', xy=(wall_x, door_y), xytext=(3.15, door_y + 0.45),
                   fontsize=10, color='#173a58',
                   arrowprops={'arrowstyle': '->', 'color': '#173a58', 'lw': 1.3},
                   bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': 0.85})
    first.annotate('Wall', xy=(wall_x, 3.85), xytext=(3.2, 4.15),
                   fontsize=10, color='#173a58',
                   arrowprops={'arrowstyle': '->', 'color': '#173a58', 'lw': 1.3},
                   bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': 0.85})
    legend = [
        Patch(facecolor='#fafbfd', edgecolor='#a6b3bf', label='Free / known'),
        Patch(facecolor='#536577', label='Occupied wall'),
        Line2D([], [], marker='o', linestyle='none', color='#155b9b', markersize=6,
               label='Accepted node'),
        Line2D([], [], marker='x', linestyle='none', color='#b84c47', markersize=7,
               label='Rejected candidate'),
        Line2D([], [], color='#1d88a2', linewidth=2, label='Valid edge'),
    ]
    figure.legend(handles=legend, loc='upper center', bbox_to_anchor=(0.5, 0.015), ncol=5,
                  frameon=False, fontsize=9)
    figure.suptitle('Planning graph generation: fixed lattice vs sampled roadmap',
                    fontsize=17, fontweight='bold')
    footer = (f'Same 5 × 5 m WorldModel · map resolution '
              f'{world.geometry.resolution_m:g} m · PRM radius R={radius_m:g} m · '
              'WALK-only teaching rules; no FLY clearance or path search')
    figure.text(0.5, -0.035, footer, ha='center', fontsize=9, color='#425466')
    figure.savefig(path, dpi=185, bbox_inches='tight', facecolor='white')


def save_sweep(path: Path, metrics: list[dict[str, float | int]], radius_m: float) -> None:
    """Save four direct metrics against attempted MM-PRM samples."""
    attempted = [int(item['attempted']) for item in metrics]
    panels = [
        ('Valid nodes', 'valid_nodes', '#155b9b', 'nodes'),
        ('Valid edges', 'edges', '#1d88a2', 'edges'),
        ('Connected components', 'components', '#a75e30', 'components'),
        ('Largest component coverage', 'largest_fraction', '#6d53a0', 'fraction of valid nodes'),
    ]
    figure = Figure(figsize=(11.3, 8.2), facecolor='white', layout='constrained')
    FigureCanvasAgg(figure)
    axes = figure.subplots(2, 2)
    for axis, (title, field, color, ylabel) in zip(axes.flat, panels):
        values = [float(item[field]) for item in metrics]
        axis.plot(attempted, values, marker='o', linewidth=2.2, markersize=6, color=color)
        axis.set_title(title, loc='left', fontsize=11, fontweight='semibold')
        axis.set_xlabel('Attempted samples N')
        axis.set_ylabel(ylabel)
        axis.set_xticks(attempted)
        axis.grid(color='#d5dfe6', linewidth=0.7)
        axis.margins(x=0.08, y=0.20)
        for x, value in zip(attempted, values):
            label = f'{value:.0%}' if field == 'largest_fraction' else f'{value:.0f}'
            axis.annotate(label, (x, value), xytext=(0, 8), textcoords='offset points',
                          ha='center', fontsize=8.5)
        if field == 'largest_fraction':
            axis.set_ylim(-0.03, 1.08)
    figure.suptitle('MM-PRM WALK sampling sweep · one fixed seed',
                    fontsize=16, fontweight='bold')
    footer = (f'R={radius_m:g} m is fixed. More samples add graph work and may '
              'improve connectivity; a single seeded run does not establish an optimal N.')
    figure.text(0.5, -0.025, footer, ha='center', fontsize=9, color='#425466')
    figure.savefig(path, dpi=185, bbox_inches='tight', facecolor='white')


def save_metrics(path: Path, world: WorldModel, seed: int, spacing_m: float,
                 radius_m: float, lattice: DemoGraph,
                 rows: list[dict[str, float | int]]) -> None:
    """Write exact demo parameters, caveats, and a readable metric table."""
    lattice_metrics = graph_metrics(lattice, 0.0)
    lines = [
        'M4 planning-graph generation: educational WALK-layer comparison',
        '==============================================================',
        f'Map resolution: {world.geometry.resolution_m:g} m (input-map cell size)',
        f'Deterministic lattice spacing: {spacing_m:g} m (fixed candidate spacing)',
        f'MM-PRM sample counts: {", ".join(str(int(r["attempted"])) for r in rows)}',
        f'MM-PRM connection radius R: {radius_m:g} m (edge-neighbour distance)',
        f'Random seed: {seed}; each larger sample set includes the smaller set as a prefix.',
        '',
        'DEMO RULES, NOT FINAL ROBOT PHYSICS:',
        'State: containing map cell is FREE and has finite ground elevation.',
        'Edge: sampled straight segment remains in known FREE cells.',
        'No robot footprint, steps, slope, clearance, FLY, transitions, costs, or path search.',
        'Unknown is not treated as free. Current WorldModel has no 3D flight-clearance evidence.',
        '',
        f'Deterministic: {lattice_metrics["attempted"]} candidates, '
        f'{lattice_metrics["valid_nodes"]} valid nodes, {lattice_metrics["edges"]} edges, '
        f'{lattice_metrics["components"]} '
        f'{"component" if lattice_metrics["components"] == 1 else "components"}.',
        '',
        'MM-PRM sampling sweep (one seeded run):',
        ('N_attempted  valid_nodes  rejected  valid_edges  components  '
         'largest_nodes  largest_fraction  time_ms'),
    ]
    for row in rows:
        lines.append(f'{row["attempted"]:11d}  {row["valid_nodes"]:11d}  '
                     f'{row["rejected"]:8d}  {row["edges"]:11d}  '
                     f'{row["components"]:10d}  {row["largest_component"]:13d}  '
                     f'{row["largest_fraction"]:16.3f}  {row["time_ms"]:7.2f}')
    lines.extend([
        '',
        'Connected components are a graph-validation measure, not a planned route.',
        'Time is one local measurement per level: illustrative, not a benchmark.',
        'More samples tend to improve coverage opportunities but need more checks.',
        'No single run proves monotonic quality or an optimal N / R.',
    ])
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def run_demo(config_path: Path, seed: int, output_dir: Path,
             spacing_m: float = 0.20, radius_m: float = 0.55,
             levels: tuple[int, ...] = DEFAULT_LEVELS) -> tuple[Path, Path, Path]:
    """Reuse the room adapter and save all three requested presentation artifacts."""
    if not levels or tuple(sorted(set(levels))) != levels:
        raise ValueError('levels must be strictly increasing positive sample counts')
    if any(isinstance(n, bool) or not isinstance(n, int) or n < 1 for n in levels):
        raise ValueError('levels must contain positive integers')
    config = load_room_config(config_path)
    world = SyntheticMapAdapter().to_world(make_room_mapping_output(config))
    lattice = deterministic_lattice(world, spacing_m)
    graphs = []
    rows = []
    for count in levels:
        start = perf_counter()
        graph = sampled_roadmap(world, count, radius_m, seed)
        elapsed = perf_counter() - start
        graphs.append(graph)
        rows.append(graph_metrics(graph, elapsed))
    output_dir.mkdir(parents=True, exist_ok=True)
    comparison = output_dir / '01_graph_methods_comparison.png'
    sweep = output_dir / '02_mmprm_sampling_sweep.png'
    metrics = output_dir / '03_mmprm_metrics.txt'
    save_comparison(comparison, world, config, lattice, graphs[0], graphs[-1], radius_m)
    save_sweep(sweep, rows, radius_m)
    save_metrics(metrics, world, seed, spacing_m, radius_m, lattice, rows)
    return comparison, sweep, metrics


def main() -> None:
    """CLI entry point: one command creates both figures and metric report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path('config/room.yaml'))
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--output-dir', type=Path, default=Path('../../artifacts/graph_demo'))
    parser.add_argument('--lattice-spacing', type=float, default=0.20, metavar='METRES')
    parser.add_argument('--radius', type=float, default=0.55, metavar='METRES')
    args = parser.parse_args()
    for path in run_demo(args.config, args.seed, args.output_dir,
                         args.lattice_spacing, args.radius):
        print(f'Saved: {path.resolve()}')


if __name__ == '__main__':
    main()
