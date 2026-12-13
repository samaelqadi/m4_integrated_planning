"""Verify metric placement and unknown-data rendering without a GUI."""

from dataclasses import replace

import matplotlib
matplotlib.use('Agg')
from matplotlib import colors  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from m4_planning_core.adapter import SyntheticMapAdapter  # noqa: E402
from m4_planning_core.synthetic import make_tiny_mapping_output  # noqa: E402
from m4_planning_core.visualization import plot_world  # noqa: E402
import numpy as np  # noqa: E402
import pytest  # noqa: E402


def test_observations_are_placed_in_metric_coordinates(tmp_path):
    source = replace(make_tiny_mapping_output(), origin_x_m=-2.0, origin_y_m=3.0)
    world = SyntheticMapAdapter().to_world(source)
    figure = plot_world(world)
    try:
        map_axes = [axis for axis in figure.axes if axis.images]
        assert len(map_axes) == 2
        for axis in map_axes:
            assert axis.images[0].origin == 'lower'
            assert axis.images[0].get_extent() == pytest.approx((-2, -0.5, 3, 4))
            assert axis.get_xlabel() == 'x [m]'
            assert axis.get_ylabel() == 'y [m]'
        shown = map_axes[0].images[0].get_array()
        assert shown[0, 1] == pytest.approx(0.15)
        assert np.ma.getmaskarray(shown)[1, 2]
        occupancy = map_axes[1].images[0]
        np.testing.assert_array_equal(occupancy.get_array(), world.occupancy)
        for value, color in [(-1, 'lightgray'), (0, 'white'), (1, 'firebrick')]:
            assert occupancy.cmap(occupancy.norm(value)) == colors.to_rgba(color)
        output = tmp_path / 'world.png'
        figure.savefig(output)
        assert output.read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
        assert np.isnan(world.elevation_m[1, 2])
        assert not world.elevation_m.flags.writeable
    finally:
        plt.close(figure)


def test_all_unknown_elevation_can_be_plotted():
    source = make_tiny_mapping_output()
    source.height_cm[:] = np.nan
    figure = plot_world(SyntheticMapAdapter().to_world(source))
    try:
        figure.canvas.draw()
        assert np.ma.getmaskarray(figure.axes[0].images[0].get_array()).all()
    finally:
        plt.close(figure)


def test_constant_elevation_legend_shows_only_observed_value():
    source = make_tiny_mapping_output()
    source.height_cm[:] = 25.0
    figure = plot_world(SyntheticMapAdapter().to_world(source))
    try:
        figure.canvas.draw()
        elevation = figure.axes[0].images[0]
        np.testing.assert_array_equal(elevation.colorbar.get_ticks(), [0.25])
        assert elevation.cmap.N == 1
        assert len(figure.axes[0].images) == 1
    finally:
        plt.close(figure)
