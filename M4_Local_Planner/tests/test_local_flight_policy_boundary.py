"""A WALK ticket must stay WALK when the provider also supports authorized flight."""
import math

from local_planner.algorithms import LocalPlanner
from local_planner.contracts import (Box, Capabilities, GlobalEdgeTicket, Mode,
                                     Movement, Pose)
from local_planner.oracle import MissionOracle
from local_planner.providers import FaultPlan, IntegratedV5QuoteAdapter, SimMotionControl
from local_planner.scenarios import Scenario, SensorConfig


def test_obstructed_walk_ticket_never_changes_to_flight_with_fly_capability_present():
    modes = frozenset({Mode.WALK, Mode.FLY})
    capabilities = Capabilities(
        provider_revision=7,
        modes=modes,
        movement_types=frozenset({Movement.FORWARD, Movement.FLY,
                                  Movement.ROTATE, Movement.TAKEOFF,
                                  Movement.LAND}),
        max_speed_mps=((Mode.WALK, .9), (Mode.FLY, 1.4)),
        max_acceleration_mps2=((Mode.WALK, .7), (Mode.FLY, .9)),
        max_yaw_rate_radps=((Mode.WALK, .8), (Mode.FLY, 1.2)),
        max_slope_rad=((Mode.WALK, .2), (Mode.FLY, math.pi/2)),
        footprint_radius_m=((Mode.WALK, .16), (Mode.FLY, .22)),
        can_stop=True, can_rotate=True, can_hover=True, can_reverse=False,
        modified_trajectory_authorized=True,
        authorized_transition_edge_ids=frozenset({10, 11}))
    start = Pose(.6, 2.0, 0.0, 0.0, Mode.WALK)
    target = Pose(5.4, 2.0, 0.0, 0.0, Mode.WALK)
    workspace = Box((0, 0, -1), (6, 4, 3.5), "workspace")
    obstacle = Box((2.75, 1.55, -.4), (3.25, 2.45, 1.5), "hidden_blocker")
    sensor = SensorConfig(range_m=8.0, fov_rad=math.tau,
        resolution_m=.1, min_range_m=.05, detection_probability=1.0,
        measurement_sigma_m=0.0, max_track_age_ticks=24,
        untracked_motion_speed_bound_mps=.8,
        untracked_motion_acceleration_bound_mps2=.2)
    case = Scenario("walk-flight-boundary", "local_ticket_regression",
        "walk_with_flight_capability", 0, Mode.WALK, workspace, (obstacle,), (),
        start, (target,), sensor, capabilities, FaultPlan(),
        transition_case=False, authorized_transition=True)
    ticket = GlobalEdgeTicket(case.case_id, "map", 2, 1, 1, 1, 2, 0, 1,
                              Movement.FORWARD, start, target)
    evidence = case.observe(start, 0, map_revision=1, obstacle_revision=1,
                            localization_revision=1)
    provider = SimMotionControl(capabilities)
    quote = IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5,
                                     graph_prefix="walk-flight-boundary-regression")
    planner = LocalPlanner("deterministic_trajectory_sampling", provider, quote)

    decision = planner.plan(ticket, evidence, start)

    assert capabilities.speed(Mode.FLY) is not None
    assert Movement.FLY in capabilities.movement_types
    assert Movement.TAKEOFF in capabilities.movement_types
    assert decision["kind"] == "EXECUTE"
    trajectory = decision["trajectory"]
    assert trajectory.parent_ticket == ticket
    assert all(pose.mode is Mode.WALK for pose in trajectory.poses)
    assert all(movement in (Movement.FORWARD, Movement.ROTATE)
               for movement in trajectory.movements)
    assert Movement.FLY not in trajectory.movements
    assert Movement.TAKEOFF not in trajectory.movements
    assert Movement.LAND not in trajectory.movements
    assert not MissionOracle((obstacle,), (), capabilities).audit(
        trajectory.poses, durations=trajectory.durations_s)
