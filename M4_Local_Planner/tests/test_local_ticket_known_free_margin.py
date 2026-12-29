"""Regression against applying localization uncertainty twice to free-space evidence."""
from dataclasses import replace

from local_planner.algorithms import trajectory_from_path
from local_planner.contracts import Box, Pose
from local_planner.geometry import segment_covered, trajectory_evidence_safe
from local_planner.oracle import MissionOracle
from local_planner.providers import SimMotionControl
from scripts.local_ticket_pilot import _build_cases, _ticket


def test_confirmed_side_pose_remains_covered_after_one_localization_margin():
    item = next(case for case in _build_cases("development") if case.level == 2)
    scenario = item.case
    pose = Pose(2.3934942266423342, 1.2150065584903815, 0.0,
                -1.3661687879575513, scenario.start.mode)
    evidence = scenario.observe(pose, 10, map_revision=4,
        obstacle_revision=4, localization_revision=4)
    radius = scenario.base_capabilities.radius(pose.mode)
    margin = tuple(radius + sigma for sigma in evidence.localization_sigma_m)

    assert segment_covered(pose.xyz(), pose.xyz(), evidence.known_free_regions, margin)


def test_sensor_partition_fix_preserves_exact_obstacle_and_unknown_sweeps():
    item = next(case for case in _build_cases("development") if case.level == 2)
    scenario = item.case
    pose = Pose(2.4866335545964833, 3.150972318431672, 0.0,
                1.2717712625220419, scenario.start.mode)
    evidence = scenario.observe(pose, 10, map_revision=4,
        obstacle_revision=4, localization_revision=4)
    capabilities = scenario.capabilities(True)
    base = replace(_ticket(scenario), source=pose, map_revision=4,
                   graph_revision=5)

    # The independent oracle and both software validators accept this direct
    # continuation: its exact swept clearance exceeds obstacle and unknown margins.
    direct = trajectory_from_path((pose.xyz(), scenario.targets[0].xyz()),
                                  base, capabilities, {})
    assert any(move.value == "ROTATE" for move in direct.movements)
    assert not MissionOracle(scenario.obstacles_truth, (), capabilities).audit(
        direct.poses, durations=direct.durations_s, start_tick=10)
    assert trajectory_evidence_safe(direct, evidence, capabilities, {})
    assert SimMotionControl(capabilities)._provider_swept_safe(
        direct, evidence, capabilities)[0]

    # A centerline outside an observed box still fails when the robot footprint
    # would overlap it.
    obstacle_target = Pose(3.5, 2.5, 0.0, 0.0, scenario.start.mode)
    obstacle_ticket = replace(base, target=obstacle_target)
    near_obstacle = trajectory_from_path(
        (pose.xyz(), (2.8, 2.5, 0.0), (3.2, 2.5, 0.0), obstacle_target.xyz()),
        obstacle_ticket, capabilities, {})
    assert not trajectory_evidence_safe(near_obstacle, evidence, capabilities, {})
    assert not SimMotionControl(capabilities)._provider_swept_safe(
        near_obstacle, evidence, capabilities)[0]

    # The same remains true for an unknown box, with its swept-volume margin.
    unknown_target = Pose(4.5, 1.6, 0.0, 0.0, scenario.start.mode)
    unknown_ticket = replace(base, target=unknown_target)
    near_unknown = trajectory_from_path((pose.xyz(), unknown_target.xyz()),
                                        unknown_ticket, capabilities, {})
    assert not trajectory_evidence_safe(near_unknown, evidence, capabilities, {})
    assert not SimMotionControl(capabilities)._provider_swept_safe(
        near_unknown, evidence, capabilities)[0]


def test_transition_ticket_keeps_obstacle_and_unknown_swept_checks():
    item = next(case for case in _build_cases("development")
                if case.level == 8 and case.name.startswith("authorized_takeoff"))
    scenario = item.case
    ticket = _ticket(scenario)
    evidence = scenario.observe(scenario.start, 0, map_revision=1,
        obstacle_revision=1, localization_revision=1)
    capabilities = scenario.capabilities(True)
    trajectory = trajectory_from_path((ticket.source.xyz(), ticket.target.xyz()),
        ticket, capabilities, {})
    blocker = Box((0.30, 4.80, 0.70), (0.70, 5.20, 1.05), "transition_blocker")

    blocked = replace(evidence, observed_obstacles=(blocker,))
    assert not trajectory_evidence_safe(trajectory, blocked, capabilities, {})
    assert not SimMotionControl(capabilities)._provider_swept_safe(
        trajectory, blocked, capabilities)[0]

    occluded = replace(evidence, unknown_regions=(blocker,))
    assert not trajectory_evidence_safe(trajectory, occluded, capabilities, {})
    assert not SimMotionControl(capabilities)._provider_swept_safe(
        trajectory, occluded, capabilities)[0]
