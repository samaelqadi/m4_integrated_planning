"""Plot development ground truth, hidden regions and hand-authored witnesses."""

import math

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Patch, Rectangle
from matplotlib.lines import Line2D


def _box(ax, region, axes, color, alpha=1):
    lo, size = region.box.lower, region.box.size
    x, y = axes
    ax.add_patch(Rectangle((lo[x], lo[y]), size[x], size[y], facecolor=color,
                           alpha=alpha, edgecolor="none"))


def _panel(ax, env, aerial):
    axes = (0, 2) if aerial else (0, 1)
    space = env.air_truth if aerial else env.ground_truth
    masks = env.air_hidden if aerial else env.ground_hidden
    for region in space.obstacles:
        _box(ax, region, axes, "#374851")
    for region in masks:
        _box(ax, region, axes, "#df983c", .48)
    if not aerial:
        for box, height in env.relief.patches:
            ax.add_patch(Rectangle(box.lower, *box.size, facecolor="#82a9c0",
                                   edgecolor="#537287", alpha=.55))
            ax.text(box.lower[0], box.upper[1]-.13, f"{height:.2f} m", fontsize=6)
        if env.relief.slope_x:
            ax.text(.15, space.bounds.upper[1]-.25, f"rise {env.relief.slope_x:.3f} m/m", fontsize=8)
    for query in env.queries:
        coordinates = list(zip(*[(point[axes[0]], point[axes[1]]) for point in query.waypoints]))
        color = {"feasible":"#078559", "unobserved":"#b96d12",
                 "physical_infeasible":"#9b444d", "blocked_motion":"#9b444d"}[query.expected]
        ax.plot(*coordinates, color=color, marker=".", ms=4, lw=1.3, zorder=4)
    i,j = axes
    ax.set(xlim=(space.bounds.lower[i],space.bounds.upper[i]),
           ylim=(space.bounds.lower[j],space.bounds.upper[j]), aspect="equal")
    ax.set_title(env.name.removesuffix("_development").replace("_"," "), fontsize=9)
    ax.tick_params(labelsize=7, length=2)


def render(output, environments):
    ground = [env for env in environments if env.air_truth is None]
    air = [env for env in environments if env.air_truth is not None]
    groups = [("ground_baseline_atlas", [env for env in ground if not env.replay], False),
              ("observation_replay_atlas", [env for env in ground if env.replay], False),
              ("aerial_atlas", air, True)]
    for name, cases, aerial in groups:
        columns = 4
        rows = math.ceil(len(cases)/columns)
        figure = Figure(figsize=(12, max(rows*2.05,3)), layout="constrained")
        FigureCanvasAgg(figure)
        axes = list(figure.subplots(rows, columns, squeeze=False).flat)
        for axis, env in zip(axes, cases):
            _panel(axis, env, aerial)
        for axis in axes[len(cases):]:
            axis.set_visible(False)
        legend = [Patch(facecolor="#374851", label="Physical solid"),
                  Patch(facecolor="#df983c", alpha=.48, label="Unobserved"),
                  Line2D([], [], color="#078559", label="Feasible witness"),
                  Line2D([], [], color="#9b444d", label="Blocked witness")]
        figure.legend(handles=legend, loc="outside lower center", ncols=4)
        figure.suptitle(f"{name.replace('_', ' ').title()} · {'XZ projection' if aerial else 'XY plan'} (m)")
        figure.savefig(output/f"{name}.png", dpi=145)
