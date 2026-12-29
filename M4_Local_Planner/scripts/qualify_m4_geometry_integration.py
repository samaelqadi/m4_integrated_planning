"""Exercise drawing-based clearance and a moving obstacle with the actual v2 Stack."""
from __future__ import annotations

import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path

from local_planner.contracts import DynamicTrack
from local_planner.scenarios import M4_DRAWING_GEOMETRY
from scripts import integrated_mission_smoke
from scripts.run_campaign import source_hash


def run(output, *, aligned_ground_graph=False, method="deterministic_trajectory_sampling",
        compare_local_wait=False):
    output.mkdir(parents=True, exist_ok=True)
    track = DynamicTrack("simulated_mover", (2.3, 1.8, .08),
                         (0., -.04, 0.), .12, .03, 0, 80)

    def observe(_pose, tick):
        if tick >= 52:
            return ()
        center = tuple(p+v*tick for p, v in zip(track.position, track.velocity_mps))
        return (replace(track, position=center, observed_at_tick=tick,
                        valid_through_tick=min(80, tick+12)),)

    # The mover exits the test observation domain at tick 52. Keep its true
    # motion available to the oracle until that same boundary.
    body_truth = (replace(track, valid_through_tick=52),)
    configurations = (
        ("forward_sensor_control", True, False, False, ()),
        ("clear_rotation_on", True, True, False, ()),
        ("clear_rotation_off", False, True, False, ()),
        ("moving_without_wait_events", True, True, True, ()),
        ("moving_with_wait_events", True, True, True, tuple(range(1, 65))),
        ("moving_rotation_off_with_wait_events", False, True, True, tuple(range(1, 65))),
    )
    if compare_local_wait:
        configurations = configurations[-2:]
    summaries = []
    for name, rotation, panoramic, movers, ticks in configurations:
        wait_options = (False, True) if rotation else (True, False)
        for local_wait in wait_options if compare_local_wait else (False,):
            case_name = f"{name}_local_wait_{int(local_wait)}" if compare_local_wait else name
            params = {"reuse_segment_checks": True, "longest_prefix_first": True,
                      "dynamic_wait_enabled": local_wait} if compare_local_wait else None
            result = integrated_mission_smoke.run_full_mission(
                "open_room", method, rotation_enabled=rotation,
                can_stop=True, max_decisions=96, robot_geometry=M4_DRAWING_GEOMETRY,
                panoramic_observation=panoramic, dynamic_truth=body_truth if movers else (),
                dynamic_observer=observe if movers else None, dynamic_observation_ticks=ticks,
                aligned_ground_graph=aligned_ground_graph, planner_params=params)
            (output / f"{case_name}.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
            summaries.append({"case": case_name, "reason": result.get("reason"),
                "local_observation_waits": sum(step["local_kind"] == "LOCAL_OBSERVATION_WAIT"
                                               for step in result.get("steps", ())),
                **{key: result.get(key) for key in (
                   "outcome", "moves", "global_replans", "dynamic_observation_refreshes",
                   "unsafe_approvals", "execution_collisions", "execution_unverified",
                   "mission_completion_verified", "body_oracle_operations")}})
            print(json.dumps(summaries[-1], sort_keys=True), flush=True)
    manifest = {
        "local_source_sha256": source_hash(),
        "integration_runner_sha256": hashlib.sha256(
            Path(integrated_mission_smoke.__file__).read_bytes()).hexdigest(),
        "fixture_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "robot_geometry": M4_DRAWING_GEOMETRY.reference_id,
        "aligned_ground_graph_fixture": aligned_ground_graph,
        "method": method,
        "compare_local_wait": compare_local_wait,
        "actual_stack_source": str(integrated_mission_smoke._integrated_root),
        "timers_used": False,
        "cases": summaries,
    }
    (output / "summary.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--aligned-ground-graph", action="store_true")
    parser.add_argument("--compare-local-wait", action="store_true")
    parser.add_argument("--method", choices=integrated_mission_smoke.LocalPlanner.METHODS,
                        default="deterministic_trajectory_sampling")
    args=parser.parse_args()
    run(args.output, aligned_ground_graph=args.aligned_ground_graph, method=args.method,
        compare_local_wait=args.compare_local_wait)
