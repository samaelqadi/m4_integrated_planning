from dataclasses import replace
import math
import random

import pytest

from local_planner.contracts import (BodyEnvelope, Box, DynamicTrack, GlobalEdgeTicket,
                                     Mode, Movement, ObservationEvidence, Pose, Trajectory)
from local_planner.geometry import trajectory_evidence_safe
from local_planner.oracle import MissionOracle
from local_planner.providers import SimMotionControl
from local_planner.scenarios import M4_DRAWING_GEOMETRY, M4_SIMULATION_GEOMETRY
from scripts.local_ticket_pilot import _caps


def setup_motion(a, b, movement, *, geometry=M4_DRAWING_GEOMETRY, duration=3.,
                 obstacles=(), tracks=(), free=None):
    caps = replace(_caps({Mode.WALK, Mode.FLY}, transition_ids={10}), robot_geometry=geometry)
    ticket = GlobalEdgeTicket("body-test", "map", 1, 1, 1, 10, 1, 1, 2, movement, a, b)
    motion = Trajectory((a, b), (duration,), (movement,), ticket)
    known = free if free is not None else (Box((-3., -3., -2.), (4., 4., 4.)),)
    evidence = ObservationEvidence("body-test", "map", 1, 1, 1, 0, known,
                                   tuple(obstacles), (), tuple(tracks))
    return motion, caps, evidence


def evaluate(motion, caps, evidence, *, start=0):
    query = replace(evidence, sensor_tick=start)
    planner = trajectory_evidence_safe(motion, query, caps, {})
    provider = SimMotionControl(caps).authorize(motion.parent_ticket, motion, query, motion.poses[0])
    oracle = MissionOracle(evidence.observed_obstacles, evidence.dynamic_tracks, caps)
    faults = oracle.audit(motion.poses, start_tick=start, durations=motion.durations_s,
                          movements=motion.movements)
    return planner, provider.accepted, faults


def test_drawing_dimensions_and_pose_references():
    rolling = M4_DRAWING_GEOMETRY.rolling
    flying = M4_DRAWING_GEOMETRY.flying
    assert tuple(b-a for a, b in zip(rolling.low_m, rolling.high_m)) == pytest.approx((.468, .390, .334))
    assert tuple(b-a for a, b in zip(flying.low_m, flying.high_m)) == pytest.approx((.468, .537, .282))
    assert rolling.low_m[2] == 0.
    assert flying.low_m[2] == -flying.high_m[2]
    with pytest.raises(ValueError, match="both endpoint boxes"):
        replace(M4_DRAWING_GEOMETRY, takeoff=BodyEnvelope((-.235, -.196, 0.), (.235, .196, .334)))


def test_same_corridor_fits_rolling_width_and_blocks_flying_width():
    walls = (Box((-1., -.31, -.5), (2., -.225, 2.), "left"),
             Box((-1., .225, -.5), (2., .31, 2.), "right"))
    crawl = setup_motion(Pose(0., 0., 0., 0., Mode.WALK), Pose(1., 0., 0., 0., Mode.WALK),
                         Movement.FORWARD, obstacles=walls)
    flight = setup_motion(Pose(0., 0., 1., 0., Mode.FLY), Pose(1., 0., 1., 0., Mode.FLY),
                          Movement.FLY, obstacles=walls)
    assert evaluate(*crawl) == (True, True, [])
    assert evaluate(*flight) == (False, False, [("STATIC", "left"), ("STATIC", "right")])


def test_rolling_clearance_uses_height_above_support_and_requires_full_evidence():
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(1., 0., 0., 0., Mode.WALK)
    overhead = Box((.3, -.1, .32), (.7, .1, .40), "low_overhead")
    assert evaluate(*setup_motion(a, b, Movement.FORWARD, obstacles=(overhead,))) == (
        False, False, [("STATIC", "low_overhead")])
    narrow_evidence = (Box((-.3, -.16, -.02), (1.3, .16, .5)),)
    assert evaluate(*setup_motion(a, b, Movement.FORWARD, free=narrow_evidence)) == (False, False, [])


def test_full_envelope_can_cross_a_partition_seam_but_cannot_cross_a_gap():
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(1., 0., 0., 0., Mode.WALK)
    left = Box((-.5, -.4, -.1), (.5, .4, .5))
    right = Box((.5, -.4, -.1), (1.5, .4, .5))
    assert evaluate(*setup_motion(a, b, Movement.FORWARD, free=(left, right))) == (True, True, [])
    right = replace(right, low=(.501, -.4, -.1))
    assert evaluate(*setup_motion(a, b, Movement.FORWARD, free=(left, right))) == (False, False, [])


def test_observed_free_partition_around_blocker_preserves_clear_detour():
    from local_planner.algorithms import trajectory_from_path
    from scripts.compare_controlled_packages import make_case
    from local_planner.campaign import _ticket
    case = make_case("static_walk", 0, "package_development_v1")
    ticket = _ticket(case, 0, case.start, case.targets[0], 1, 1, 1)
    caps = case.capabilities(True)
    evidence = case.observe(case.start, 0, map_revision=1, obstacle_revision=1,
                            localization_revision=1)
    route = (case.start.xyz(), (1.5,3.,0.), (3.3,3.,0.), case.targets[0].xyz())
    trajectory = trajectory_from_path(route, ticket, caps, {})
    oracle = MissionOracle(case.obstacles_truth, (), caps)
    assert not oracle.audit(trajectory.poses, durations=trajectory.durations_s,
                            movements=trajectory.movements)
    assert trajectory_evidence_safe(trajectory, evidence, caps, {})


def test_segment_cache_reuses_only_same_evidence_and_capability_snapshot():
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(1., 0., 0., 0., Mode.WALK)
    motion, caps, evidence = setup_motion(a, b, Movement.FORWARD)
    cache, counters = {}, {}
    assert trajectory_evidence_safe(motion, evidence, caps, counters, segment_cache=cache)
    assert trajectory_evidence_safe(motion, evidence, caps, counters, segment_cache=cache)
    assert counters["segment_cache_hits"] == 1
    assert counters["geometry_segments"] == 1
    blocked = replace(evidence, obstacle_revision=2,
                      observed_obstacles=(Box((.4,-.1,0.),(.5,.1,.2)),))
    assert not trajectory_evidence_safe(motion, blocked, caps, counters, segment_cache=cache)
    assert counters["geometry_segments"] == 2


def test_rotation_does_not_fill_the_corners_of_its_bounding_square():
    a = Pose(0., 0., 0., 0., Mode.WALK)
    b = Pose(0., 0., 0., math.pi/2, Mode.WALK)
    corner = Box((.27, .27, .09), (.30, .30, .2), "outside_body_circle")
    motion, caps, evidence = setup_motion(a, b, Movement.ROTATE, obstacles=(corner,))

    assert evaluate(motion, caps, evidence) == (True, True, [])
    unknown = replace(evidence, observed_obstacles=(), unknown_regions=(corner,))
    assert trajectory_evidence_safe(motion, unknown, caps, {})


def test_sweep_finds_collision_between_two_clear_orientation_endpoints():
    a = Pose(0., 0., 0., 0., Mode.WALK)
    b = Pose(0., 0., 0., math.pi/2, Mode.WALK)
    corner = Box((.285, -.015, .09), (.30, .015, .2), "corner")
    args = setup_motion(a, b, Movement.ROTATE, obstacles=(corner,))
    assert evaluate(*args) == (False, False, [("STATIC", corner.source_id)])
    oracle = MissionOracle((corner,), (), args[1])
    assert oracle.audit((a, a), durations=(1.,)) == []
    assert oracle.audit((b, b), durations=(1.,)) == []


def test_dynamic_crossing_uses_time_and_box_height():
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(1., 0., 0., 0., Mode.WALK)
    mover = DynamicTrack("crossing", (.5, -.75, .30), (0., .5, 0.), .06, 0., 0, 20)
    args = setup_motion(a, b, Movement.FORWARD, tracks=(mover,))
    assert evaluate(*args) == (False, False, [("DYNAMIC", mover.track_id)])
    assert evaluate(*args, start=3) == (True, True, [])
    expired = replace(args[2], dynamic_tracks=(replace(mover, valid_through_tick=2),))
    assert not trajectory_evidence_safe(args[0], expired, args[1], {})


@pytest.mark.parametrize("movement", [Movement.TAKEOFF, Movement.LAND])
def test_directed_transition_requires_a_separate_swept_bound(movement):
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(0., 0., 1., 0., Mode.FLY)
    if movement is Movement.LAND:
        a, b = b, a
    assert evaluate(*setup_motion(a, b, movement)) == (
        False, False, [("UNVERIFIED_ENVELOPE", movement.value)])
    assert evaluate(*setup_motion(a, b, movement, geometry=M4_SIMULATION_GEOMETRY)) == (True, True, [])
    bulge = Box((.27, -.02, .45), (.28, .02, .55), "transformation_only")
    assert evaluate(*setup_motion(a, b, movement, geometry=M4_SIMULATION_GEOMETRY,
                                  obstacles=(bulge,))) == (False, False, [("STATIC", bulge.source_id)])


def test_interrupted_transition_uses_transition_envelope_even_without_mode_change():
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(0., 0., .4, 0., Mode.WALK)
    obstacle = Box((.27, -.02, .40), (.28, .02, .50), "interrupted_transform")
    caps = replace(_caps({Mode.WALK, Mode.FLY}), robot_geometry=M4_SIMULATION_GEOMETRY)
    oracle = MissionOracle((obstacle,), (), caps)
    assert oracle.audit((a, b), durations=(1.,), movements=(Movement.TAKEOFF,)) == [
        ("STATIC", obstacle.source_id)]


def test_envelope_geometry_rejects_foreign_observation_frame():
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(1., 0., 0., 0., Mode.WALK)
    motion, caps, evidence = setup_motion(a, b, Movement.FORWARD)
    assert evaluate(motion, caps, replace(evidence, frame_id="different-map")) == (False, False, [])


def test_sensor_sector_requires_coverage_of_the_body_outside_near_field():
    a = Pose(0., 0., 0., 0., Mode.WALK)
    for x, expected in ((1., True), (-1., False)):
        b = Pose(x, 0., 0., 0., Mode.WALK)
        motion, caps, evidence = setup_motion(a, b, Movement.FORWARD)
        evidence = replace(evidence, sensor_origin=a.xyz(), sensor_range_m=2.,
                           sensor_fov_rad=math.pi, sensor_near_range_m=.65)
        assert trajectory_evidence_safe(motion, evidence, caps, {}) is expected


def test_near_field_and_wide_sector_cover_different_parts_of_one_body():
    a = Pose(.75, 3., 0., 0., Mode.WALK)
    b = Pose(2.8, 3., 0., 0., Mode.WALK)
    motion, caps, evidence = setup_motion(a, b, Movement.FORWARD, duration=4.)
    evidence = replace(evidence, sensor_origin=a.xyz(), sensor_range_m=7.4,
                       sensor_fov_rad=5.094406771620984, sensor_near_range_m=.65,
                       localization_sigma_m=(.011, .021, .089))
    assert evaluate(motion, caps, evidence) == (True, True, [])


@pytest.mark.parametrize("outcome,progress", [("PARTIAL", .45), ("CANCELLED", .20)])
def test_ambiguous_interruption_keeps_simulated_prefix_timing(outcome, progress):
    from local_planner.contracts import Outcome
    from local_planner.providers import FaultPlan
    from local_planner.campaign import _duration_prefix
    a = Pose(0., 0., 0., 0., Mode.WALK)
    b = Pose(1., 0., 0., 0., Mode.WALK)
    motion, caps, evidence = setup_motion(a, b, Movement.FORWARD)
    caps = replace(caps, can_stop=False)
    controller = SimMotionControl(caps, FaultPlan(execute_outcomes=((1, Outcome(outcome)),)))
    authorization = controller.authorize(motion.parent_ticket, motion, evidence, a)
    result = controller.execute(1, authorization, motion)
    assert result.outcome is Outcome.UNKNOWN and result.confirmed_pose is None
    assert result.progress_fraction == progress
    assert result.executed_poses[-1].x_m == pytest.approx(progress)
    assert _duration_prefix(motion, result.progress_fraction) == pytest.approx((3.*progress,))


@pytest.mark.parametrize("operation", ["capabilities", "authorize"])
def test_controller_provider_outage_returns_classified_global_handoff(operation, monkeypatch):
    from local_planner.algorithms import LocalPlanner
    from types import SimpleNamespace
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(1., 0., 0., 0., Mode.WALK)
    motion, caps, evidence = setup_motion(a, b, Movement.FORWARD)
    controller = SimMotionControl(caps)

    def unavailable(*args):
        raise ConnectionError("simulated provider outage")

    monkeypatch.setattr(controller, operation, unavailable)
    planner = LocalPlanner("deterministic_trajectory_sampling", controller,
                           SimpleNamespace(quote=lambda trajectory: 1.0))
    result = planner.plan(motion.parent_ticket, evidence, a)
    assert result["kind"] == "GLOBAL_REPLAN"
    assert "provider unavailable" in result["reason"]
    assert controller.counters["execution_calls"] == 0


def test_executed_v5_cost_includes_prefix_with_stale_feedback(monkeypatch):
    from local_planner.algorithms import LocalPlanner, trajectory_from_path
    from local_planner.campaign import run_mission
    from local_planner.providers import FaultPlan
    from scripts.compare_controlled_packages import make_case
    case = replace(make_case("clear",0,"package_development_v1"),
                   faults=FaultPlan(stale_feedback_calls=frozenset({1})))
    original = LocalPlanner.plan

    def prefix_once(planner, ticket, observation, confirmed):
        if planner._next_attempt != 1:
            return original(planner, ticket, observation, confirmed)
        caps=planner.motion_control.capabilities(ticket)
        end=(ticket.source.x_m+.8,ticket.source.y_m,ticket.source.z_m)
        trajectory=trajectory_from_path((ticket.source.xyz(),end),ticket,caps,{},complete=False)
        authorization=planner.motion_control.authorize(ticket,trajectory,observation,confirmed)
        assert authorization.accepted
        planner._next_attempt+=1
        return {"kind":"EXECUTE","attempt_id":1,"trajectory":trajectory,
                "authorization":authorization,"quote_v5":planner.quote_provider.quote(trajectory),
                "source":"regression_prefix"}

    monkeypatch.setattr(LocalPlanner,"plan",prefix_once)
    result=run_mission(case,"deterministic_trajectory_sampling",True)
    assert result["completed"]
    assert result["mission_v5_cost"] == pytest.approx(3.7)
    assert result["mission_v5_cost_by_movement"]["FORWARD"] == pytest.approx(3.7)
    assert result["executed_v5_operations"]["quote_calls"] == 2
    assert result["execution_pricing_failures"] == 0


def test_dynamic_wait_requires_explicit_controller_hold_and_clear_stationary_sweep(monkeypatch):
    from local_planner import algorithms
    from types import SimpleNamespace
    a, b = Pose(0., 0., 0., 0., Mode.WALK), Pose(1., 0., 0., 0., Mode.WALK)
    mover=DynamicTrack("crossing",(.5,-.75,.25),(0.,.5,0.),.08,0.,0,20)
    trajectory,caps,evidence=setup_motion(a,b,Movement.FORWARD,tracks=(mover,))
    monkeypatch.setattr(algorithms,"strategy_paths",lambda *args: [])
    monkeypatch.setattr(algorithms,"_reobserve_prefixes",lambda *args: [])
    monkeypatch.setattr(algorithms,"_reobserve_rotations",lambda *args: [])
    for stop, expected in ((True,"WAIT_FOR_EVIDENCE"),(False,"GLOBAL_REPLAN")):
        provider=SimMotionControl(replace(caps,can_stop=stop))
        planner=algorithms.LocalPlanner("deterministic_trajectory_sampling",provider,
            SimpleNamespace(quote=lambda movement: 1.),params={"dynamic_wait_enabled":True})
        decision=planner.plan(trajectory.parent_ticket,evidence,a)
        assert decision["kind"]==expected
        if stop:
            assert decision["simulated_hold_ticks"]==4
            assert not MissionOracle((),(mover,),caps).audit((a,a),durations=(4.,))
            assert provider.counters["hold_authorization_queries"]==1
        else:
            assert provider.counters.get("hold_authorization_queries",0)==0


def test_local_viewpoint_step_is_bounded_and_keeps_global_ticket(monkeypatch):
    from local_planner import algorithms
    from types import SimpleNamespace
    a,b=Pose(0.,0.,0.,0.,Mode.WALK),Pose(1.5,0.,0.,0.,Mode.WALK)
    blocker=Box((.6,-.20,0.),(.8,.20,.6),"observed wall")
    motion,caps,evidence=setup_motion(a,b,Movement.FORWARD,obstacles=(blocker,))
    evidence=replace(evidence,unknown_regions=(Box((.85,-.3,-.1),(2.,.3,.8),"occluded"),))
    monkeypatch.setattr(algorithms,"strategy_paths",lambda *args: [])
    monkeypatch.setattr(algorithms,"_reobserve_prefixes",lambda *args: [])
    monkeypatch.setattr(algorithms,"_reobserve_rotations",lambda *args: [])
    provider=SimMotionControl(caps)
    planner=algorithms.LocalPlanner("deterministic_trajectory_sampling",provider,
        SimpleNamespace(quote=lambda trajectory: math.fsum(trajectory.durations_s)),
        params={"local_viewpoint_steps":True})
    result=planner.plan(motion.parent_ticket,evidence,a)
    assert result["kind"]=="EXECUTE" and result["source"]=="local_viewpoint_step"
    route=result["trajectory"]
    assert route.parent_ticket==motion.parent_ticket and route.poses[-1]!=motion.poses[-1]
    assert math.dist(a.xyz(),route.poses[-1].xyz())<=1.
    assert not MissionOracle((blocker,),(),caps).audit(route.poses,durations=route.durations_s,
                                                       movements=route.movements)


@pytest.mark.parametrize("mode", [Mode.WALK, Mode.FLY])
def test_seeded_sweep_approvals_agree_with_independent_oracle(mode):
    rng = random.Random(433455 + (mode is Mode.FLY))
    z = 0. if mode is Mode.WALK else 1.
    movement = Movement.FORWARD if mode is Mode.WALK else Movement.FLY
    admitted = rejected = 0
    for _ in range(80):
        yaw = rng.uniform(-math.pi, math.pi)
        a = Pose(0., 0., z, yaw, mode)
        b = Pose(.5, rng.uniform(-.14, .14), z, yaw + rng.uniform(-1.2, 1.2), mode)
        x, y = rng.uniform(-.30, .85), rng.uniform(-.70, .70)
        obstacle = Box((x, y, z - .1), (x+.09, y+.09, z+.18), "random_static")
        mover = DynamicTrack("random_crossing", (.24, rng.uniform(-1.2, .7), z+.05),
                             (0., rng.uniform(.1, .7), 0.), .07, 0., 0, 10)
        motion, caps, evidence = setup_motion(a, b, movement, obstacles=(obstacle,), tracks=(mover,))
        planner, provider, independent = evaluate(motion, caps, evidence)
        assert planner == provider
        if planner:
            assert not independent
            admitted += 1
        else:
            rejected += 1
    assert admitted > 0 and rejected > 0
