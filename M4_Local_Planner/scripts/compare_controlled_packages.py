"""Paired, dimension-aware local-route diagnostics with fully observed fixtures.

Use a simulated mapping provider with complete static observations and bounded
measurement errors. Dynamic tracks are separate from static free-space evidence.
The independent mission oracle retains true obstacle geometry and trajectories.
This isolates local maneuver generation from incomplete observation and global
route selection; partially observed and integrated missions are separate gates.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import hashlib
import json
import math
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.campaign import run_mission
from local_planner.contracts import Box, DynamicTrack, Mode, ObservationEvidence, Pose, Outcome
from local_planner.providers import FaultPlan
from local_planner.scenarios import (M4_SIMULATION_GEOMETRY, Scenario, SensorConfig,
                                     _consistent_known_free, _inflate_box, rng_for)
from scripts.local_ticket_pilot import _caps
from scripts.run_campaign import source_hash


FAMILIES = ("clear", "static_walk", "dynamic_walk", "mixed_walk", "static_flight",
            "dynamic_flight", "mixed_flight", "transition")
PROFILES = {
    "baseline": {},
    "wider_search": {"sample_offsets": (.10, .25, .45, .70),
                     "continuous_sample_count": 48, "continuous_spread_m": .85,
                     "primitive_max_detour_m": 1.65, "primitive_max_expansions": 2200,
                     "teb_iterations": 24, "orca_horizon_s": 3., "dwa_horizon_s": 1.2,
                     "dwa_steps": 12, "mpc_horizon_steps": 8, "mpc_beam_width": 24},
    "reuse_segments": {"reuse_segment_checks": True},
    "efficient_prefixes": {"reuse_segment_checks": True, "longest_prefix_first": True},
    "efficient_dynamic_wait": dict(LocalPlanner.M4_PARAMETERS),
}
PROFILES["wider_search_reuse_segments"] = dict(PROFILES["wider_search"], reuse_segment_checks=True)
PROFILES["wider_efficient_dynamic_wait"] = dict(PROFILES["wider_search"], reuse_segment_checks=True,
                                                longest_prefix_first=True, dynamic_wait_enabled=True)


class FullyObservedScenario(Scenario):
    """Interchangeable simulated observation provider for a diagnostic cohort."""

    def observe(self, pose, tick, *, map_revision, obstacle_revision,
                localization_revision, force_stale=False):
        rng = rng_for(self.split, self.index, self.family, f"controlled_measurement_{tick}")
        boxes = []
        for i, truth in enumerate(self.obstacles_truth):
            displacement = tuple(rng.uniform(-.008, .008) for _ in range(3))
            boxes.append(Box(tuple(x+d for x, d in zip(truth.low, displacement)),
                             tuple(x+d for x, d in zip(truth.high, displacement)),
                             f"observed_{i}"))
        tracks = []
        for i, truth in enumerate(self.dynamic_truth):
            if tick > truth.valid_through_tick:
                continue
            center = tuple(x+v*(tick-truth.observed_at_tick)
                           for x, v in zip(truth.position, truth.velocity_mps))
            displacement = tuple(rng.uniform(-.008, .008) for _ in range(3))
            tracks.append(DynamicTrack(f"track_{i}",
                tuple(x+d for x, d in zip(center, displacement)), truth.velocity_mps,
                truth.radius_m, .015, tick, truth.valid_through_tick, .005, 0.))
        free = _consistent_known_free((self.workspace,), (), tuple(_inflate_box(box, .012) for box in boxes))
        return ObservationEvidence(self.case_id, "map", map_revision, obstacle_revision,
            localization_revision, tick, free, tuple(boxes), (), tuple(tracks),
            (.012, .012, .012), .012, stale=force_stale)


def make_case(family, index, split):
    geometry = rng_for(split, index, family, "geometry")
    flight = family.endswith("flight")
    transition = family == "transition"
    mode = Mode.FLY if flight else Mode.WALK
    z = 1.4 if flight else 0.
    start = Pose(.65, 2., z, 0., mode)
    target = Pose(4.35, 2., z, 0., mode)
    workspace = Box((0., 0., -.8), (5., 4., 3.), "workspace")
    center = geometry.uniform(2.1, 2.65)
    width = geometry.uniform(.25, .38)
    half_y = geometry.uniform(.36, .49)
    obstacles = []
    tracks = []
    if family.startswith(("static", "mixed")):
        obstacles.append(Box((center-width, 2.-half_y, -.5),
                             (center+width, 2.+half_y, 2.6), "center_block"))
    if family.startswith("mixed"):
        # A second offset obstacle constrains one of the side routes.
        obstacles.append(Box((3.02, .72, -.5), (3.36, 1.32, 2.5), "side_clutter"))
    if family.startswith(("dynamic", "mixed")):
        y = geometry.uniform(1.30, 1.50)
        tracks.append(DynamicTrack("true_mover", (center, y, z+.10),
            (0., geometry.uniform(.14, .19), 0.), .16, 0., 0, 100))
    if transition:
        # A local authorized TAKEOFF/LAND ticket sequence. Global two-case
        # flight authorization is tested independently by the flight policy
        # suite; this fixture supplies the already-authorized motion.
        target = Pose(.65, 2., 1.4, 0., Mode.FLY)
        targets = (target, Pose(4.35, 2., 1.4, 0., Mode.FLY),
                   Pose(4.35, 2., 0., 0., Mode.WALK))
        modes = {Mode.WALK, Mode.FLY}
        transition_ids = {10, 12}
    else:
        targets = (target,)
        modes = {mode}
        transition_ids = set()
    caps = replace(_caps(modes, can_stop=True, can_hover=flight or transition,
                         transition_ids=transition_ids), robot_geometry=M4_SIMULATION_GEOMETRY)
    faults = (FaultPlan(execute_outcomes=((1, Outcome.REJECTED), (2, Outcome.PARTIAL)),
                        duplicate_feedback_calls=frozenset({3}))
              if family.startswith("mixed") and index % 2 == 1 else FaultPlan())
    sensor = SensorConfig(12., math.tau, .1, .04, 1., .012, 100)
    return FullyObservedScenario(f"{split}-{family}-{index:03d}", split, family, index, mode,
        workspace, tuple(obstacles), tuple(tracks), start, targets, sensor, caps, faults,
        transition_case=transition)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--split", choices=("package_development_v1", "package_validation_v1"),
                        default="package_development_v1")
    parser.add_argument("--replicates", type=int, default=1)
    parser.add_argument("--families", nargs="+", choices=FAMILIES, default=FAMILIES)
    parser.add_argument("--methods", nargs="+", choices=LocalPlanner.METHODS, default=LocalPlanner.METHODS)
    parser.add_argument("--profiles", nargs="+", choices=PROFILES, default=("baseline",))
    parser.add_argument("--rotation-cost", type=float, default=.5,
                        help="V5 runtime rotation-price setting for sensitivity analysis")
    args = parser.parse_args()
    if args.replicates < 1:
        parser.error("replicates must be positive")
    if not math.isfinite(args.rotation_cost) or args.rotation_cost<=0:
        parser.error("rotation cost must be positive and finite")
    if args.output.exists():
        parser.error("choose a new output path to preserve previous evidence")
    cases = [make_case(family, index, args.split) for family in args.families
             for index in range(args.replicates)]
    run_count = len(cases)*len(args.methods)*2*len(args.profiles)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    manifest = {"study": "fully_observed_local_route_package_diagnostic",
        "split": args.split, "source_sha256": source_hash(),
        "runner_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "master_seed": 433455, "cases": [asdict(case) for case in cases],
        "rotation_cost_per_rad": args.rotation_cost,
        "methods": list(args.methods), "profiles": {name: PROFILES[name] for name in args.profiles},
        "planned_run_count": run_count, "actual_run_count": 0,
        "robot_geometry": asdict(M4_SIMULATION_GEOMETRY),
        "timers_used": False, "cpu_cycles": "N/A"}
    manifest_path = args.output.with_suffix(args.output.suffix+".manifest.json")
    def save_manifest():
        manifest_path.write_text(json.dumps(manifest, default=lambda value: sorted(value),
                                            indent=2, sort_keys=True)+"\n", encoding="utf-8")
    save_manifest()
    with args.output.open("x", encoding="utf-8") as stream:
        for case in cases:
            arms = [(method, rotation, profile) for method in args.methods
                    for rotation in (True, False) for profile in args.profiles]
            rng_for(args.split, case.index, case.family, "arm_order").shuffle(arms)
            for method, rotation, profile in arms:
                record = run_mission(case, method, rotation, params=PROFILES[profile],
                                     rotation_cost_per_rad=args.rotation_cost)
                record["parameter_profile"] = profile
                record["source_sha256"] = manifest["source_sha256"]
                stream.write(json.dumps(record, separators=(",", ":"), sort_keys=True)+"\n")
                stream.flush()
                manifest["actual_run_count"] += 1
            save_manifest()
            print(case.case_id, manifest["actual_run_count"], "/", run_count, flush=True)


if __name__ == "__main__":
    main()
