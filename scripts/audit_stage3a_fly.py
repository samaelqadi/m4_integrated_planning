"""Compare voxel FLY validation with the unchanged Stage 2 analytic rooms."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from m4_planning_core.airspace import VoxelOccupancy
from m4_planning_core.analytic_geometry import check_point, check_segment
from m4_planning_core.fly_validation import check_fly_motion, check_fly_position
from m4_planning_core.test_rooms import AirRoom, make_air_rooms


RESOLUTIONS_M = (0.05, 0.5)


def _comparison(analytic, production) -> dict:
    return {
        "analytic": asdict(analytic),
        "production": asdict(production),
        "false_accept": production.valid and not analytic.valid,
        "false_reject": analytic.valid and not production.valid,
    }


def _audit_room(room: AirRoom, resolution: float) -> dict:
    world = room.to_world(resolution)
    airspace = world.airspace
    motions = []
    positions = []
    checked_positions = set()
    for probe in room.probes:
        radius = room.clearance_m if probe.clearance_m is None else probe.clearance_m
        for name, start, end in (("forward", probe.start, probe.end),
                                 ("reverse", probe.end, probe.start)):
            analytic = check_segment(room.space, start, end, radius)
            production = check_fly_motion(world, start, end, radius)
            motions.append({
                "probe": probe.name, "direction": name, "start_xyz_m": start, "end_xyz_m": end,
                "clearance_m": radius, "fixture_expectation_matches": analytic.reason == probe.expected,
                **_comparison(analytic, production),
            })

        for point in (probe.start, probe.end):
            if (point, radius) in checked_positions:
                continue
            checked_positions.add((point, radius))
            analytic = check_point(room.space, point, radius)
            production = check_fly_position(world, point, radius)
            positions.append({"xyz_m": point, "clearance_m": radius,
                              **_comparison(analytic, production)})

    counts = {}
    for label, records in (("position", positions), ("motion", motions)):
        counts[label] = {
            "checked": len(records),
            "false_accepts": sum(item["false_accept"] for item in records),
            "false_rejects": sum(item["false_reject"] for item in records),
        }
    return {
        "room": room.name,
        "fixture": asdict(room),
        "voxel_geometry": asdict(airspace.geometry),
        "voxel_counts": {code.name: int(np.count_nonzero(airspace.occupancy == code))
                         for code in VoxelOccupancy},
        "summary": counts,
        "positions": positions,
        "motions": motions,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=Path("artifacts/stage_3a/fly_clearance_audit.json"))
    args = parser.parse_args()
    rooms = make_air_rooms()
    reports = [_audit_room(room, resolution) for resolution in RESOLUTIONS_M for room in rooms]
    passed = True
    for report in reports:
        resolution = report["voxel_geometry"]["resolution_m"]
        print(f"{report['room']} ({resolution:g} m voxels)")
        for kind, result in report["summary"].items():
            print(f"  {kind}: {result['checked']} checked, "
                  f"{result['false_accepts']} false accepts, "
                  f"{result['false_rejects']} false rejects")
            passed &= result["false_accepts"] == 0
        violations = [motion for motion in report["motions"]
                      if not motion["fixture_expectation_matches"]]
        for motion in violations:
            print(f"  Oracle disagreed with fixture: {motion['probe']} ({motion['direction']})")
        passed &= not violations

    args.output.parent.mkdir(parents=True, exist_ok=True)
    document = {"passed": passed, "envelope": "synthetic test sphere", "audits": reports}
    args.output.write_text(json.dumps(document, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Saved {args.output}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
