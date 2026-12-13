"""Audit Stage 3B transitions and render labelled synthetic examples."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Rectangle

from m4_planning_core.transition_fixtures import (
    TransitionCase, analytic_transition_reason, make_transition_cases,
)
from m4_planning_core.transition_validation import check_land, check_takeoff


RESOLUTIONS_M = (0.05, 0.50)
PASS = "#177764"
FAIL = "#b02a45"
SOLID = "#394b61"
UNKNOWN = "#b97932"
AIRBORNE = "#215a90"
CONTACT = "#d5a359"


def _audit(case: TransitionCase, resolution: float) -> dict:
    world = case.to_world(resolution)
    options = {
        "walk_config": case.ground.settings,
        "limits": case.limits,
        "airborne_waypoints": case.airborne_waypoints,
    }
    if case.direction == "TAKEOFF":
        actual = check_takeoff(world, case.walk_xyz, case.fly_xyz, **options)
    else:
        actual = check_land(world, case.fly_xyz, case.walk_xyz, **options)

    oracle = analytic_transition_reason(case)
    return {
        "case": case.name,
        "direction": case.direction,
        "oracle_reason": oracle,
        "oracle_matches_fixture": oracle == case.expected_reason,
        "production": asdict(actual),
        "accepted": actual.valid,
        "false_accept": actual.valid and oracle is not None,
        "false_reject": not actual.valid and oracle is None,
    }


def _draw_plan(axis, case: TransitionCase) -> None:
    x, y = case.walk_xyz[:2]
    for regions, color, hatch in ((case.ground.space.obstacles, SOLID, None),
                                  (case.ground.space.unknown, UNKNOWN, "///")):
        for region in regions:
            axis.add_patch(Rectangle(region.box.lower, *region.box.size, color=color,
                                     hatch=hatch, alpha=0.75))
    axis.add_patch(Circle((x, y), case.limits.support_radius_m, fill=False,
                          linestyle="--", edgecolor=CONTACT, linewidth=2))
    axis.add_patch(Circle((x, y), case.limits.contact_radius_m, fill=False, edgecolor=CONTACT))
    axis.scatter([x], [y], color=SOLID, s=14, zorder=4)
    axis.set(xlim=(x - 0.65, x + 0.65), ylim=(y - 0.65, y + 0.65),
             aspect="equal", xlabel="x [m]", ylabel="y [m]", title="Ground support")
    axis.grid(alpha=0.16)
    axis.set_axisbelow(True)


def _draw_elevation(axis, case: TransitionCase) -> None:
    x, y, base = case.walk_xyz
    fly_x, _, fly_z = case.fly_xyz
    limits = case.limits
    radius = limits.contact_radius_m
    join = base + limits.clearance_m + limits.lift_gap_m
    for regions, color, hatch in ((case.air.space.obstacles, SOLID, None),
                                  (case.air.space.unknown, UNKNOWN, "///")):
        for region in regions:
            lo, hi = region.box.lower, region.box.upper
            if not lo[1] - radius <= y <= hi[1] + radius:
                continue
            axis.add_patch(Rectangle((lo[0], lo[2]), hi[0] - lo[0], hi[2] - lo[2],
                                     facecolor=color, edgecolor=color, hatch=hatch, alpha=0.42))

    axis.add_patch(Rectangle((x - radius, base), 2 * radius,
                             limits.contact_body_height_m + limits.lift_gap_m,
                             facecolor=CONTACT, edgecolor=CONTACT, alpha=0.32))
    for centre in ((x, join), (fly_x, fly_z)):
        axis.add_patch(Circle(centre, limits.clearance_m, fill=False, edgecolor=AIRBORNE,
                              linewidth=1.15))
    bottom, top = (x, join), (fly_x, fly_z)
    start, end = (bottom, top) if case.direction == "TAKEOFF" else (top, bottom)
    axis.annotate("", xy=end, xytext=start,
                  arrowprops={"arrowstyle": "->", "color": AIRBORNE, "linewidth": 1.9})
    axis.axhline(base, color=SOLID, linewidth=1.1)
    axis.set(xlim=(x - 0.65, x + 0.65), ylim=(base - 0.03, fly_z + limits.clearance_m + 0.15),
             aspect="equal", xlabel="x [m]", ylabel="z [m]", title="Elevation near the site")
    axis.grid(alpha=0.16)
    axis.set_axisbelow(True)


def _plot_examples(path: Path, cases: list[TransitionCase], records: dict[str, dict]) -> None:
    figure = Figure(figsize=(9.0, 9.0), layout="constrained", facecolor="white")
    FigureCanvasAgg(figure)
    panels = figure.subfigures(len(cases), 1, hspace=0.03)
    for panel, case in zip(panels, cases):
        plan, elevation = panel.subplots(1, 2)
        _draw_plan(plan, case)
        _draw_elevation(elevation, case)
        record = records[case.name]
        actual = record["production"]
        status = "Accepted" if record["accepted"] else actual["reason"].replace("_", " ").capitalize()
        panel.suptitle(f"{case.name.replace('_', ' ').capitalize()}  ·  {status}",
                       color=PASS if record["accepted"] else FAIL, fontsize=12, fontweight="bold")
    title = cases[0].direction
    figure.suptitle(f"{title} geometric checks · 0.05 m test voxels", fontsize=15, fontweight="bold")
    handles = [
        Line2D([], [], color=CONTACT, linestyle="--", label="Required ground support"),
        Patch(facecolor=CONTACT, alpha=0.32, label="Contact-phase envelope"),
        Line2D([], [], color=AIRBORNE, label="Airborne sphere centreline"),
        Patch(facecolor=SOLID, alpha=0.5, label="Obstacle"),
        Patch(facecolor=UNKNOWN, alpha=0.5, label="Unknown"),
    ]
    figure.legend(handles=handles, loc="outside lower center", ncols=3, frameon=False, fontsize=9)
    figure.savefig(path, dpi=145)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("artifacts/stage_3b"))
    args = parser.parse_args()
    cases = make_transition_cases()
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    reports = []
    for resolution in RESOLUTIONS_M:
        records = [_audit(case, resolution) for case in cases]
        summary = {
            "checked": len(records),
            "accepted": sum(record["accepted"] for record in records),
            "false_accepts": sum(record["false_accept"] for record in records),
            "false_rejects": sum(record["false_reject"] for record in records),
            "oracle_mismatches": sum(not record["oracle_matches_fixture"] for record in records),
        }
        reports.append({"voxel_resolution_m": resolution, "summary": summary, "cases": records})
        print(f"{resolution:g} m voxels — {summary['checked']} checked, {summary['accepted']} accepted, "
              f"{summary['false_accepts']} false accepts, {summary['false_rejects']} false rejects, "
              f"{summary['oracle_mismatches']} oracle mismatches")
        for record in records:
            if record["false_accept"] or record["false_reject"] or not record["oracle_matches_fixture"]:
                print(f"  {record['case']} — {record['oracle_reason']} / {record['production']}")

    passed = all(not report["summary"]["false_accepts"] and not report["summary"]["oracle_mismatches"]
                 for report in reports)
    document = {"passed": passed, "assumptions": "synthetic transition geometry",
                "fixtures": {case.name: asdict(case) for case in cases}, "audits": reports}
    path = output / "transition_audit.json"
    path.write_text(json.dumps(document, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    lookup = {case.name: case for case in cases}
    fine = {record["case"]: record for record in reports[0]["cases"]}
    for name, examples in (
        ("takeoff_examples.png", ("clear_takeoff", "blocked_takeoff_column", "contact_envelope_blocked")),
        ("landing_examples.png", ("clear_landing", "too_small_landing_pad", "contact_envelope_unknown")),
    ):
        _plot_examples(output / name, [lookup[key] for key in examples], fine)
    print(f"Saved audit and diagrams to {output}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
