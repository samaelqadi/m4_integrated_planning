"""Plot raw world observations in physical coordinates."""

import argparse
from pathlib import Path

from matplotlib import colors
from matplotlib.figure import Figure
import matplotlib.pyplot as plt
import numpy as np

from .adapter import SyntheticMapAdapter
from .room import load_room_config, make_room_mapping_output
from .synthetic import make_tiny_mapping_output
from .world import WorldModel


def plot_world(world: WorldModel) -> Figure:
    """Return elevation/occupancy plots without showing or saving them."""
    grid = world.geometry
    extent = (
        grid.origin_x_m,
        grid.origin_x_m + grid.cols * grid.resolution_m,
        grid.origin_y_m,
        grid.origin_y_m + grid.rows * grid.resolution_m,
    )
    figure, axes = plt.subplots(1, 2, figsize=(10, 4), constrained_layout=True)

    elevation_cmap = plt.get_cmap('viridis').copy()
    observed = world.elevation_m[np.isfinite(world.elevation_m)]
    constant = observed.size > 0 and np.all(observed == observed[0])
    if constant:
        elevation_cmap = colors.ListedColormap([elevation_cmap(0.5)])
    elevation_cmap.set_bad('lightgray')
    elevation = axes[0].imshow(
        np.ma.masked_invalid(world.elevation_m), origin='lower', extent=extent,
        interpolation='nearest', cmap=elevation_cmap, aspect='equal',
    )
    axes[0].set_title('Observed surface elevation (gray = unknown)')
    elevation_bar = figure.colorbar(elevation, ax=axes[0], label='Surface elevation [m]')
    if constant:
        elevation_bar.set_ticks([float(observed[0])])
        elevation_bar.set_label('Surface elevation [m] (constant)')
    elif observed.size == 0:
        elevation_bar.set_ticks([])
        elevation_bar.set_label('Surface elevation unknown')

    occupancy_cmap = colors.ListedColormap(['lightgray', 'white', 'firebrick'])
    occupancy_norm = colors.BoundaryNorm([-1.5, -0.5, 0.5, 1.5], 3)
    occupancy = axes[1].imshow(
        world.occupancy, origin='lower', extent=extent, interpolation='nearest',
        cmap=occupancy_cmap, norm=occupancy_norm, aspect='equal',
    )
    axes[1].set_title('Observed occupancy')
    legend = figure.colorbar(occupancy, ax=axes[1], ticks=[-1, 0, 1])
    legend.ax.set_yticklabels(['Unknown', 'Free', 'Occupied'])

    for axis in axes:
        axis.set_xlabel('x [m]')
        axis.set_ylabel('y [m]')
    return figure


def main() -> None:
    """Save a synthetic world; optionally display an interactive window."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('tiny_world.png'))
    parser.add_argument('--config', type=Path, help='Room YAML; omit for the tiny example')
    parser.add_argument('--show', action='store_true', help='Also open a plot window')
    arguments = parser.parse_args()

    config = load_room_config(arguments.config) if arguments.config else None
    source = make_room_mapping_output(config) if config else make_tiny_mapping_output()
    world = SyntheticMapAdapter().to_world(source)
    figure = plot_world(world)
    if config:
        wall_x = (config.wall_x_min_m + config.wall_x_max_m) / 2
        wall_y = (config.doorway_y_max_m + config.origin_y_m + config.height_m) / 2
        door_y = (config.doorway_y_min_m + config.doorway_y_max_m) / 2
        for axis in figure.axes[:2]:
            for label, y in [('Wall', wall_y), ('Doorway', door_y)]:
                axis.annotate(label, xy=(wall_x, y), xytext=(20, 0),
                              textcoords='offset points', va='center', fontsize=9,
                              arrowprops={'arrowstyle': '->'},
                              bbox={'facecolor': 'white', 'edgecolor': 'none', 'alpha': 0.9})
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(arguments.output, dpi=150)
    print(f'Saved world plot: {arguments.output.resolve()}')
    if arguments.show:
        plt.show()
    plt.close(figure)


if __name__ == '__main__':
    main()
