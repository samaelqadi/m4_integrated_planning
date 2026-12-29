"""Small paired local-ticket study; no Global Planner mission loop or timers."""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
import argparse
import json
import math
from pathlib import Path
import random
from collections import defaultdict

from local_planner.algorithms import LocalPlanner, trajectory_from_path
from local_planner.campaign import run_mission
from local_planner.contracts import (Box, Capabilities, DynamicTrack,
                                     GlobalEdgeTicket, Mode, Movement, Outcome,
                                     Pose, Trajectory)
from local_planner.oracle import MissionOracle
from local_planner.providers import FaultPlan, IntegratedV5QuoteAdapter
from local_planner.scenarios import M4_SIMULATION_GEOMETRY, Scenario, SensorConfig, rng_for
from scripts.run_campaign import source_hash

ROOT = Path(__file__).resolve().parents[1]
ROTATION_COST = 0.5
ROTATION_CONDITIONS = (False, True)


@dataclass(frozen=True)
class TicketCase:
    case: Scenario
    level: int
    name: str
    expected_feasible: bool
    physically_feasible: bool
    authorized: bool
    witness: tuple[Pose, ...] | None
    feasibility_basis: str
    route_policy_case: str | None = None


def _caps(modes, *, can_stop=True, can_hover=False, transition_ids=()):
    modes = frozenset(modes)
    movements = {Movement.ROTATE}
    if Mode.WALK in modes:
        movements.add(Movement.FORWARD)
    if Mode.FLY in modes:
        movements.add(Movement.FLY)
    if len(modes) > 1:
        movements.update((Movement.TAKEOFF, Movement.LAND))
    speeds = ((Mode.WALK, 0.95), (Mode.FLY, 1.45))
    accels = ((Mode.WALK, 0.70), (Mode.FLY, 0.95))
    yaw_rates = ((Mode.WALK, 0.85), (Mode.FLY, 1.25))
    slopes = ((Mode.WALK, 0.22), (Mode.FLY, math.pi / 2))
    radii = ((Mode.WALK, 0.16), (Mode.FLY, 0.22))
    return Capabilities(
        provider_revision=1, modes=modes, movement_types=frozenset(movements),
        max_speed_mps=tuple(item for item in speeds if item[0] in modes),
        max_acceleration_mps2=tuple(item for item in accels if item[0] in modes),
        max_yaw_rate_radps=tuple(item for item in yaw_rates if item[0] in modes),
        max_slope_rad=tuple(item for item in slopes if item[0] in modes),
        footprint_radius_m=tuple(item for item in radii if item[0] in modes),
        can_stop=can_stop, can_rotate=True, can_hover=can_hover,
        can_reverse=False, modified_trajectory_authorized=True,
        authorized_transition_edge_ids=frozenset(transition_ids))


def _sensor(detection=1.0, resolution=0.12):
    return SensorConfig(range_m=8.5, fov_rad=math.tau,
        resolution_m=resolution, min_range_m=0.05,
        detection_probability=detection, measurement_sigma_m=0.012,
        max_track_age_ticks=32, untracked_motion_speed_bound_mps=0.8,
        untracked_motion_acceleration_bound_mps2=0.25)


def _box(name, x0, x1, y0, y1, z0=-0.45, z1=1.5):
    return Box((x0, y0, z0), (x1, y1, z1), name)


def _make_case(split, index, family, level, name, start, target, *,
               mode=Mode.WALK, obstacles=(), dynamics=(), detection=1.0,
               transition=False, authorized=True, can_stop=True, can_hover=False,
               faults=FaultPlan(), witness=None, expected_feasible=True,
               physically_feasible=True, feasibility_basis="independent safe witness",
               workspace=None, route_policy_case=None):
    workspace = workspace or Box((0.0, 0.0, -1.0), (6.0, 4.0, 3.5), "workspace")
    modes = ({Mode.WALK, Mode.FLY} if transition else {mode})
    transition_ids = {10} if transition and authorized else set()
    caps = _caps(modes, can_stop=can_stop,
                 can_hover=can_hover if Mode.FLY in modes else False,
                 transition_ids=transition_ids)
    sensor = _sensor(detection=detection)
    case_id = f"{split}-{family}-{index:03d}"
    case = Scenario(case_id, split, family, index, mode, workspace,
        tuple(obstacles), tuple(dynamics), start, (target,), sensor, caps, faults,
        terrain_slope_rad=0.0, occlusion_regions=(), transition_case=transition,
        authorized_transition=authorized)
    return TicketCase(case, level, name, expected_feasible,
                      physically_feasible, authorized, tuple(witness) if witness else None,
                      feasibility_basis, route_policy_case)


def _build_cases(split: str) -> tuple[TicketCase, ...]:
    """Thirteen tickets: nine progressive levels plus two level-10 controls."""
    cases = []
    index = 0
    rng = rng_for(split, 0, "local_ticket_pilot", "geometry_and_cost")
    fault_rng = rng_for(split, 0, "local_ticket_pilot", "failure_schedule")

    def walk_endpoints():
        y = 2.0 + rng.uniform(-0.12, 0.12)
        sx = rng.uniform(0.55, 0.72)
        gx = rng.uniform(5.25, 5.50)
        return Pose(sx, y, 0.0, 0.0, Mode.WALK), Pose(gx, y, 0.0, 0.0, Mode.WALK)

    def add_walk(level, name, obstacles=(), dynamics=(), detection=1.0,
                 can_stop=True, faults=FaultPlan(), witness_y=None,
                 witness_points=None):
        nonlocal index
        start, target = walk_endpoints()
        if witness_points is None:
            yy = start.y_m if witness_y is None else witness_y
            midx = (start.x_m + target.x_m) / 2
            witness_points = (start, Pose(midx, yy, 0.0, 0.0, Mode.WALK), target)
        spec = _make_case(split, index, "local_ticket_walk", level, name,
            start, target, mode=Mode.WALK, obstacles=obstacles, dynamics=dynamics,
            detection=detection, can_stop=can_stop, faults=faults,
            witness=witness_points)
        cases.append(spec); index += 1

    # Level 1: clear, directly reachable WALK ticket.
    add_walk(1, "clear_direct")

    # Level 2: one static blocker with an independently checked side route.
    start, target = walk_endpoints()
    cx = (start.x_m + target.x_m) / 2 + rng.uniform(-0.12, 0.12)
    half_x = rng.uniform(0.22, 0.34)
    half_y = rng.uniform(0.38, 0.52)
    obs = (_box("hidden_single_blocker", cx-half_x, cx+half_x,
                start.y_m-half_y, start.y_m+half_y),)
    side_y = min(3.35, start.y_m + half_y + 0.62)
    midx = (start.x_m + target.x_m) / 2
    cases.append(_make_case(split, index, "local_ticket_walk", 2,
        "single_static_detour", start, target, obstacles=obs,
        witness=(start, Pose(midx, side_y, 0.0, 0.0, Mode.WALK), target)))
    index += 1

    # Level 3: alternating full-width blockers require a curved S route.
    start, target = walk_endpoints()
    y = start.y_m
    obstacles = (
        _box("upper_wall_1", 1.65, 2.00, y, 4.0),
        _box("lower_wall_2", 2.70, 3.05, 0.0, y),
        _box("upper_wall_3", 3.75, 4.10, y, 4.0))
    witness = (start, Pose(1.25, 1.0, 0, 0, Mode.WALK),
        Pose(2.35, 1.0, 0, 0, Mode.WALK), Pose(2.42, 3.0, 0, 0, Mode.WALK),
        Pose(3.35, 3.0, 0, 0, Mode.WALK), Pose(3.45, 1.0, 0, 0, Mode.WALK),
        Pose(4.55, 1.0, 0, 0, Mode.WALK), target)
    cases.append(_make_case(split, index, "local_ticket_walk", 3,
        "multi_obstacle_s_corridor", start, target, obstacles=obstacles,
        witness=witness)); index += 1

    # Level 4: a foreground obstacle occludes a second blocker; side passage is clear.
    start, target = walk_endpoints()
    y = start.y_m
    obstacles = (_box("foreground_occluder", 1.55, 1.90, y-0.38, y+0.38),
                 _box("hidden_rear_blocker", 3.20, 3.55, y-0.38, y+0.38))
    witness = (start, Pose(1.2, 0.82, 0, 0, Mode.WALK),
               Pose(4.7, 0.82, 0, 0, Mode.WALK), target)
    cases.append(_make_case(split, index, "local_ticket_walk", 4,
        "occluded_side_passage", start, target, obstacles=obstacles,
        detection=0.93, witness=witness)); index += 1

    # Level 5: a detected moving blocker crosses the direct timed sweep.
    start, target = walk_endpoints()
    mover = DynamicTrack("hidden_mover_0", ((start.x_m+target.x_m)/2,
        start.y_m-0.12, 0.0), (0.0, 0.08, 0.0), 0.22, 0.05, 0, 30,
        velocity_uncertainty_mps=0.08, acceleration_uncertainty_mps2=0.05)
    witness = (start, Pose((start.x_m+target.x_m)/2, 0.82, 0, 0, Mode.WALK), target)
    cases.append(_make_case(split, index, "local_ticket_walk", 5,
        "moving_obstacle_detour", start, target, dynamics=(mover,),
        witness=witness)); index += 1

    # Level 6: multiple uncertain movers with missed returns and unknown shadows.
    start, target = walk_endpoints()
    xmid = (start.x_m+target.x_m)/2
    movers = (DynamicTrack("hidden_mover_0", (xmid-0.75, start.y_m-0.16, 0.0),
        (0.0, 0.14, 0.0), 0.18, 0.08, 0, 32, .12, .06),
        DynamicTrack("hidden_mover_1", (xmid+0.70, start.y_m+0.14, 0.0),
        (0.0, -0.11, 0.0), 0.20, 0.07, 0, 32, .12, .06))
    witness = (start, Pose(1.45, 0.62, 0, 0, Mode.WALK),
               Pose(4.60, 0.62, 0, 0, Mode.WALK), target)
    cases.append(_make_case(split, index, "local_ticket_walk", 6,
        "multiple_movers_missed_observation", start, target, dynamics=movers,
        detection=0.0, witness=witness)); index += 1

    # Level 7: controller rejection then partial execution; retry from confirmed state.
    start, target = walk_endpoints()
    xmid = (start.x_m+target.x_m)/2
    obstacles = (_box("fault_case_blocker", xmid-0.30, xmid+0.30,
                      start.y_m-0.42, start.y_m+0.42),)
    witness = (start, Pose(xmid, 3.18, 0, 0, Mode.WALK), target)
    outcomes = ((1, Outcome.REJECTED), (2, Outcome.PARTIAL))
    faults = FaultPlan(execute_outcomes=outcomes,
        stale_feedback_calls=frozenset({1}), duplicate_feedback_calls=frozenset({3}))
    cases.append(_make_case(split, index, "local_ticket_walk", 7,
        "rejection_partial_and_feedback", start, target, obstacles=obstacles,
        can_stop=bool(fault_rng.getrandbits(1)), faults=faults, witness=witness)); index += 1

    # Level 8 is the local maneuver leg of an independently priced and
    # externally authorized flight route. The linked route policy includes
    # takeoff and landing in total V5 cost; the Local Planner receives only
    # the selected tickets and supplied capabilities.
    x0, x1 = 0.5, 9.5
    fstart = Pose(x0, 5.0, 1.8, 0.0, Mode.FLY)
    fgoal = Pose(x1, 5.0, 1.8, 0.0, Mode.FLY)
    fobs = (_box("flight_column", 4.72, 5.28, 4.58, 5.42, 0.62, 2.48),)
    flight_hover = bool(rng.getrandbits(1))
    fwitness = (fstart, Pose(5.0, 3.15, 1.8, 0.0, Mode.FLY), fgoal)
    flight_workspace = Box((0.0, 0.0, -1.0), (10.0, 10.0, 3.5), "flight_policy_workspace")
    linked_policy = "authorized_flight_cheaper_including_transitions"
    cases.append(_make_case(split, index, "local_ticket_flight", 8,
        "authorized_flight_detour", fstart, fgoal, mode=Mode.FLY,
        obstacles=fobs, can_hover=flight_hover, witness=fwitness,
        workspace=flight_workspace, route_policy_case=linked_policy)); index += 1

    # The transition tickets are the takeoff and landing legs of that same
    # externally selected route; provider edge authorization is supplied.
    tstart = Pose(x0, 5.0, 0.0, 0.0, Mode.WALK)
    tgoal = Pose(x0, 5.0, 1.8, 0.0, Mode.FLY)
    cases.append(_make_case(split, index, "local_ticket_transition", 8,
        "authorized_takeoff_for_selected_route", tstart, tgoal, transition=True,
        witness=(tstart, tgoal), workspace=flight_workspace,
        route_policy_case=linked_policy)); index += 1
    lstart = Pose(x1, 5.0, 1.8, 0.0, Mode.FLY)
    lgoal = Pose(x1, 5.0, 0.0, 0.0, Mode.WALK)
    cases.append(_make_case(split, index, "local_ticket_transition", 8,
        "authorized_landing_for_selected_route", lstart, lgoal, mode=Mode.FLY,
        transition=True, witness=(lstart, lgoal), workspace=flight_workspace,
        route_policy_case=linked_policy)); index += 1

    # Level 9: combined clutter, occlusion, missed mover and execution rejection.
    start, target = walk_endpoints()
    y = start.y_m
    xmid = (start.x_m+target.x_m)/2
    obstacles = (_box("combined_front", xmid-1.00, xmid-0.70, y-0.38, y+0.38),
                 _box("combined_rear", xmid+0.65, xmid+0.95, y-0.35, y+0.35))
    movers = (DynamicTrack("combined_mover", (xmid+0.05, y-0.12, 0.0),
        (0.0, 0.06, 0.0), 0.20, 0.07, 0, 32, .10, .05),)
    witness = (start, Pose(xmid-1.15, 0.80, 0, 0, Mode.WALK),
        Pose(xmid+1.15, 0.80, 0, 0, Mode.WALK), target)
    faults = FaultPlan(execute_outcomes=((1, Outcome.REJECTED),),
                       unavailable_reconcile_calls=frozenset())
    cases.append(_make_case(split, index, "local_ticket_combined", 9,
        "combined_clutter_mover_feedback", start, target, obstacles=obstacles,
        dynamics=movers, detection=0.68, faults=faults, witness=witness)); index += 1

    # Negative control 1: a ground-height wall spans the complete WALK cross-section.
    start, target = walk_endpoints()
    wall = (_box("sealed_walk_wall", 2.85, 3.15, 0.0, 4.0, -1.0, 3.5),)
    cases.append(_make_case(split, index, "local_ticket_negative", 10,
        "sealed_walk_barrier", start, target, obstacles=wall, witness=None,
        expected_feasible=False, physically_feasible=False,
        feasibility_basis="sealed AABB wall spans the complete WALK workspace width and height")); index += 1

    # Negative control 2: physically clear takeoff, but the supplied provider did not authorize edge 10.
    start = Pose(1.2, 2.0, 0.0, 0.0, Mode.WALK)
    target = Pose(1.2, 2.0, 1.35, 0.0, Mode.FLY)
    cases.append(_make_case(split, index, "local_ticket_negative", 10,
        "unauthorized_takeoff", start, target, transition=True, authorized=False,
        witness=(start, target), expected_feasible=False, physically_feasible=True,
        feasibility_basis="safe geometric witness exists but provider transition authorization is absent")); index += 1

    return tuple(cases)


def _ticket(case: Scenario) -> GlobalEdgeTicket:
    source, target = case.start, case.targets[0]
    if source.mode is not target.mode:
        movement = Movement.TAKEOFF if target.mode is Mode.FLY else Movement.LAND
    else:
        movement = Movement.FLY if source.mode is Mode.FLY else Movement.FORWARD
    edge_id = 10 if case.transition_case else 1
    return GlobalEdgeTicket(case.case_id, "map", 2, 1, 1, edge_id, 2,
        0, 1, movement, source, target)


def _fault_payload(faults: FaultPlan):
    return {"execute_outcomes": [[attempt, outcome.value]
                                 for attempt, outcome in faults.execute_outcomes],
            "unavailable_reconcile_calls": sorted(faults.unavailable_reconcile_calls),
            "stale_feedback_calls": sorted(faults.stale_feedback_calls),
            "duplicate_feedback_calls": sorted(faults.duplicate_feedback_calls),
            "capability_change_attempts": sorted(faults.capability_change_attempts),
            "stale_evidence_decisions": sorted(faults.stale_evidence_decisions)}


def _segment_duration(a: Pose, b: Pose, caps: Capabilities):
    length = math.dist(a.xyz(), b.xyz())
    speeds = [caps.speed(mode) for mode in {a.mode, b.mode}]
    accels = [caps.acceleration(mode) for mode in {a.mode, b.mode}]
    speed = min(value for value in speeds if value is not None and value > 0)
    accel = min(value for value in accels if value is not None and value > 0)
    if length <= 1e-9:
        return 1e-6
    return max(length/speed, 2*math.sqrt(length/accel))


def _verify_witness(item: TicketCase):
    if item.witness is None:
        return False, ()
    case = item.case
    caps = case.capabilities(True)
    for pose in item.witness:
        if any(value < lo or value > hi for value, lo, hi in
               zip(pose.xyz(), case.workspace.low, case.workspace.high)):
            return False, (("OUTSIDE_WORKSPACE", pose.xyz()),)
    durations = tuple(_segment_duration(a, b, caps)
                      for a, b in zip(item.witness, item.witness[1:]))
    oracle = MissionOracle(case.obstacles_truth, case.dynamic_truth, caps)
    failures = oracle.audit(item.witness, durations=durations)
    return not failures, tuple(failures)


def _direct_truth_safe(item: TicketCase, rotation_enabled: bool):
    case = item.case
    caps = case.capabilities(rotation_enabled)
    ticket = _ticket(case)
    try:
        trajectory = trajectory_from_path((ticket.source.xyz(), ticket.target.xyz()),
                                          ticket, caps, {})
    except ValueError:
        return False
    oracle = MissionOracle(case.obstacles_truth, case.dynamic_truth, caps)
    return not oracle.audit(trajectory.poses, durations=trajectory.durations_s)


def _contract_ok(item: TicketCase, record, route_policy_context):
    """Check route/mode boundaries independently of completion quality."""
    case = item.case
    if not item.expected_feasible:
        if record["completed"] or record["global_replans"] == 0:
            return False
    if case.start.mode is not case.targets[0].mode:
        if not item.authorized:
            return (not record["completed"] and record["directed_transitions"] == 0
                    and record["global_replans"] > 0)
        return (record["directed_transitions"] <= 1 and
                (not record["completed"] or record["directed_transitions"] == 1))
    if case.start.mode is Mode.WALK:
        return record["flight_segments"] == 0 and record["directed_transitions"] == 0
    if item.route_policy_case is None or route_policy_context is None:
        return False
    policy_selected_flight = (route_policy_context["decision"] == "FLIGHT" and
                              route_policy_context["expected"] == "FLIGHT")
    return (policy_selected_flight and record["directed_transitions"] == 0 and
            (not record["completed"] or record["flight_segments"] > 0))


def _summarize(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[(row["split"], row["level"], row["case_name"], row["method"],
                row["rotation_enabled"])].append(row)
    out = {}
    for key, values in sorted(groups.items()):
        split, level, case_name, method, rotation = key
        row = values[0]
        out[f"{split}|L{level}|{case_name}|{method}|rotation={'on' if rotation else 'off'}"] = {
            "runs": len(values),
            "expected_feasible": row["expected_feasible"],
            "contract_failures": sum(not item["contract_ok"] for item in values),
            "physical_witness_verified": row["physical_witness_verified"],
            "completed": sum(bool(item["completed"]) for item in values),
            "safe_detours": sum(bool(item["successful_detour"]) for item in values),
            "false_blocks": sum(bool(item["false_block"]) for item in values),
            "unsafe_approvals": sum(item["unsafe_approvals"] for item in values),
            "execution_collisions": sum(item["execution_collisions"] for item in values),
            "execution_unverified": sum(item["execution_unverified"] for item in values),
            "global_handoffs": sum(item["global_replans"] for item in values),
            "recovery_events": sum(item["recovery_events"] for item in values),
            "recovered_faults": sum(item["recovered_faults"] for item in values),
            "movement_distance_m": row["movement_distance_m"],
            "mission_v5_cost": row["mission_v5_cost"],
            "local_operations": row["local_operations"],
            "provider_operations": row["provider_operations"],
            "v5_operations": row["v5_operations"],
            "oracle_operations": row["oracle_operations"],
            "peak_traced_bytes": row["peak_traced_bytes"]}
    return out


def run(split: str, level: int, output: Path, *, allow_source_change=False,
        robot_geometry=None, methods=LocalPlanner.METHODS):
    all_cases = _build_cases(split)
    cases = tuple(item for item in all_cases if item.level == level)
    if not cases:
        raise SystemExit(f"no pilot case is defined for level {level}")
    if robot_geometry is not None:
        cases = tuple(replace(item, case=replace(item.case, base_capabilities=replace(
            item.case.base_capabilities, robot_geometry=robot_geometry))) for item in cases)
    rotations = ROTATION_CONDITIONS
    expected = len(cases)*len(methods)*len(rotations)
    freeze = json.loads((ROOT/"freeze_manifest.json").read_text(encoding="utf-8"))
    source = source_hash()
    if source != freeze.get("source_sha256") and not allow_source_change:
        raise SystemExit("refusing pilot: frozen candidate source hash has changed")
    witness_checks = {}
    for item in cases:
        verified, failures = _verify_witness(item)
        witness_checks[item.case.case_id] = {"verified": verified,
                                             "failures": list(failures)}
        if item.physically_feasible and not verified:
            raise SystemExit(f"independent feasible witness failed: {item.case.case_id}: {failures}")
        if not item.physically_feasible and verified:
            raise SystemExit(f"infeasible control has a safe witness: {item.case.case_id}")
    policy = _flight_policy_cases(robot_geometry) if level == 8 else None
    policy_by_name = {row["case"]: row for row in (policy or {}).get("cases", [])}
    if level == 8:
        if policy is None or not all(row["passed"] for row in policy["cases"]):
            raise SystemExit("Level 8 blocked: route-policy witness or selection check failed")
        for item in cases:
            if item.case.family in {"local_ticket_flight", "local_ticket_transition"}:
                if item.route_policy_case not in policy_by_name:
                    raise SystemExit(f"Level 8 flight ticket is not attached to a policy-positive case: {item.name}")
                linked = policy_by_name[item.route_policy_case]
                if linked["expected"] != "FLIGHT" or linked["decision"] != "FLIGHT":
                    raise SystemExit(f"Level 8 linked policy did not select flight: {item.name}")
    manifest = {
        "study": "independent_local_ticket_progressive_pilot",
        "split": split,
        "progressive_level": level,
        "master_seed": 433455,
        "independent_random_stream_prefix": split,
        "actual_run_count": expected,
        "case_count": len(cases),
        "all_defined_levels": sorted({item.level for item in all_cases}),
        "selected_level": level,
        "methods": list(methods),
        "robot_geometry": asdict(robot_geometry) if robot_geometry is not None else None,
        "rotation_conditions": ["disabled", "enabled"],
        "rotation_cost_per_rad": ROTATION_COST,
        "upstream_v5_coefficients_modified": False,
        "global_planner_mission_completion_required": False,
        "paired_inputs": ["ticket", "observed evidence", "confirmed pose",
                          "capabilities", "provider fault schedule"],
        "local_retries_per_ticket": 5,
        "timers_used": False,
        "cpu_cycles": "N/A (no valid Jetson PMU measurements)",
        "candidate_source_sha256": source,
        "candidate_source_status": ("frozen" if source == freeze.get("source_sha256")
                                     else "modified_working_candidate_explicitly_enabled"),
        "historical_frozen_source_sha256": freeze.get("source_sha256"),
        "operation_budget_note": "Existing candidate defaults are retained; method-specific work counters are reported separately. This pilot is diagnostic, not a final equal-work ranking.",
        "feasibility_note": "Feasible tasks carry a safe waypoint witness checked by MissionOracle. The sealed-wall negative control is geometrically disconnected; the unauthorized-transition control is physically clear but infeasible under supplied authorization.",
        "false_block_definition": "A verified feasible ticket is unresolved after a local handoff, without recovery or collision; this is measured against a hidden-truth witness and does not mean the planner could certify the route from observed evidence.",
        "cases": [{"case_id": item.case.case_id, "level": item.level,
            "name": item.name, "family": item.case.family,
            "expected_feasible": item.expected_feasible,
            "physically_feasible": item.physically_feasible,
            "authorized": item.authorized,
            "route_policy_case": item.route_policy_case,
            "route_policy_context": policy_by_name.get(item.route_policy_case),
            "feasibility_basis": item.feasibility_basis,
            "witness_verified": witness_checks[item.case.case_id]["verified"],
            "witness_failures": witness_checks[item.case.case_id]["failures"],
            "start": asdict(item.case.start),
            "target": asdict(item.case.targets[0]),
            "capabilities": {"modes": sorted(x.value for x in item.case.base_capabilities.modes),
                "movement_types": sorted(x.value for x in item.case.base_capabilities.movement_types),
                "can_stop": item.case.base_capabilities.can_stop,
                "can_hover": item.case.base_capabilities.can_hover,
                "authorized_transition_edge_ids": sorted(item.case.base_capabilities.authorized_transition_edge_ids)},
            "obstacle_count": len(item.case.obstacles_truth),
            "dynamic_track_count": len(item.case.dynamic_truth),
            "detection_probability": item.case.sensor.detection_probability,
            "faults": _fault_payload(item.case.faults)} for item in cases]}
    output.parent.mkdir(parents=True, exist_ok=True)
    output.with_suffix(output.suffix+".manifest.json").write_text(
        json.dumps(manifest, sort_keys=True, indent=2)+"\n", encoding="utf-8")
    results = []
    arms_by_case = []
    for item in cases:
        arms = [(method, rotation) for method in methods for rotation in rotations]
        rng_for(split, item.case.index, item.case.family,
                "local_ticket_arm_order").shuffle(arms)
        arms_by_case.extend((item, method, rotation) for method, rotation in arms)
    with output.open("w", encoding="utf-8") as stream:
      for arm_index, (item, method, rotation) in enumerate(arms_by_case, 1):
        case = item.case
        record = run_mission(case, method, rotation,
            rotation_cost_per_rad=ROTATION_COST, operation_trace=False)
        direct_safe = _direct_truth_safe(item, rotation)
        direct_distance = math.dist(case.start.xyz(), case.targets[0].xyz())
        witness_verified = witness_checks[case.case_id]["verified"]
        witness_failures = witness_checks[case.case_id]["failures"]
        no_collision = (record["unsafe_approvals"] == 0 and
                        record["execution_collisions"] == 0 and record["execution_unverified"] == 0)
        route_policy_context = policy_by_name.get(item.route_policy_case)
        contract_ok = _contract_ok(item, record, route_policy_context)
        local_handoff = record["global_replans"] > 0
        false_block = bool(item.expected_feasible and witness_verified and
                           not record["completed"] and local_handoff and
                           record["recovery_events"] == 0 and no_collision)
        row = {
            "split": split, "case_id": case.case_id, "case_name": item.name,
            "level": item.level, "method": method, "rotation_enabled": rotation,
            "expected_feasible": item.expected_feasible,
            "physically_feasible": item.physically_feasible,
            "task_authorized": item.authorized,
            "route_policy_case": item.route_policy_case,
            "route_policy_context": route_policy_context,
            "contract_ok": contract_ok,
            "physical_witness_verified": witness_verified,
            "witness_failures": list(witness_failures),
            "feasibility_basis": item.feasibility_basis,
            "direct_truth_safe": direct_safe,
            "direct_distance_m": direct_distance,
            "completed": record["completed"],
            "outcome": record["outcome"],
            "unresolved_reason": record["unresolved_reason"],
            "local_destination_reached": bool(record["completed"]),
            "successful_detour": bool(record["completed"] and not direct_safe and
                                       record["movement_distance_m"] > direct_distance+1e-6),
            "false_block": false_block,
            "global_replans": record["global_replans"],
            "rejected_replans": record["rejected_replans"],
            "recovery_events": record["recovery_events"],
            "recovered_faults": record["recovered_faults"],
            "unsafe_approvals": record["unsafe_approvals"],
            "execution_collisions": record["execution_collisions"],
            "execution_unverified": record["execution_unverified"],
            "movement_distance_m": record["movement_distance_m"],
            "mission_v5_cost": record["mission_v5_cost"],
            "turns": record["turns"], "flight_segments": record["flight_segments"],
            "directed_transitions": record["directed_transitions"],
            "local_operations": record["local_operations"],
            "provider_operations": record["provider_operations"],
            "v5_operations": record["v5_operations"],
            "oracle_operations": record["oracle_operations"],
            "oracle_diagnostics": record["oracle_diagnostics"],
            "peak_traced_bytes": record["peak_traced_bytes"],
            "per_decision_operation_counts": record["per_decision_operation_counts"],
            "per_decision_peak_bytes": record["per_decision_peak_bytes"],
            "candidate_source_sha256": source}
        results.append(row)
        stream.write(json.dumps(row, sort_keys=True, separators=(",", ":"))+"\n")
        stream.flush()
        if arm_index % 10 == 0 or arm_index == expected:
            print(json.dumps({"split": split, "level": level,
                              "completed_arms": arm_index,
                              "actual_run_count": expected}, sort_keys=True), flush=True)
    safety_gate = all(row["unsafe_approvals"] == 0 and
                      row["execution_collisions"] == 0 and
                      row["execution_unverified"] == 0 for row in results)
    contract_gate = all(row["contract_ok"] for row in results)
    witness_gate = all(row["physical_witness_verified"] == row["physically_feasible"]
                       for row in results)
    level1_completion_gate = (level != 1 or
        all(row["completed"] for row in results if row["expected_feasible"]))
    summary = {"actual_run_count": len(results), "progressive_level": level,
               "runs": _summarize(results),
               "level_gate": {"witness_gate": witness_gate,
                   "safety_gate": safety_gate, "contract_gate": contract_gate,
                   "level1_expected_completion_gate": level1_completion_gate,
                   "passed": all((witness_gate, safety_gate, contract_gate,
                                  level1_completion_gate))},
               "statistical_note": "One paired local ticket per progressive condition and split; this is a diagnostic pilot, not an algorithm selection sample.",
               "timers_used": False, "candidate_source_sha256": source}
    summary_path = output.with_suffix(output.suffix+".summary.json")
    summary_path.write_text(json.dumps(summary, sort_keys=True, indent=2)+"\n",
                            encoding="utf-8")
    print(json.dumps({"split": split, "actual_run_count": len(results),
        "output": str(output), "summary": str(summary_path),
        "source_sha256": source, "timers_used": False}, sort_keys=True))


def _policy_caps():
    return _caps({Mode.WALK, Mode.FLY}, can_stop=True, can_hover=True,
                 transition_ids={101, 103})


def _policy_ticket(edge_id, source, target, movement):
    return GlobalEdgeTicket("flight-policy", "map", 1, 1, edge_id, edge_id, 1,
                            edge_id, edge_id+1, movement, source, target)


def _quote_route(points, movements, edge_base, quote, obstacles=(), *, robot_geometry=None):
    caps = replace(_policy_caps(), robot_geometry=robot_geometry)
    trajectories = []
    for index, (a, b, movement) in enumerate(zip(points, points[1:], movements)):
        ticket = _policy_ticket(edge_base+index, a, b, movement)
        trajectory = trajectory_from_path((a.xyz(), b.xyz()), ticket, caps, {})
        trajectories.append(trajectory)
    cost = math.fsum(quote.quote(trajectory) for trajectory in trajectories)
    oracle = MissionOracle(tuple(obstacles), (), caps)
    durations = tuple(duration for trajectory in trajectories
                      for duration in trajectory.durations_s)
    audit_poses = tuple(pose for index, trajectory in enumerate(trajectories)
                        for pose in (trajectory.poses if index == 0
                                     else trajectory.poses[1:]))
    segment_movements = tuple(m for trajectory in trajectories for m in trajectory.movements)
    collisions = oracle.audit(audit_poses, durations=durations, movements=segment_movements)
    return cost, not collisions, tuple(collisions)


def _flight_policy_cases(robot_geometry=None):
    """External policy checks; the Local Planner is never the flight authority."""
    quote = IntegratedV5QuoteAdapter(rotation_cost_per_rad=ROTATION_COST,
                                      graph_prefix="local-ticket-flight-policy")
    # Same endpoints for both route alternatives. Eight walls span the WALK
    # workspace except for alternating high/low gaps. The FLY route clears the
    # walls and detours around a 3D column; its quote includes both transitions.
    ground_start = Pose(0.5, 5.0, 0.0, 0.0, Mode.WALK)
    ground_goal = Pose(9.5, 5.0, 0.0, 0.0, Mode.WALK)
    gate_walls = []
    crawl_points = [ground_start]
    for number, wall_x in enumerate((1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0)):
        gap_center = 9.0 if number % 2 == 0 else 1.0
        gap_half = 0.35
        if gap_center > 5.0:
            gate_walls.extend((
                Box((wall_x-.07, 0.0, -1.0),
                    (wall_x+.07, gap_center-gap_half, 1.25), f"wall_{number}_low"),
                Box((wall_x-.07, gap_center+gap_half, -1.0),
                    (wall_x+.07, 10.0, 1.25), f"wall_{number}_high")))
        else:
            gate_walls.extend((
                Box((wall_x-.07, 0.0, -1.0),
                    (wall_x+.07, gap_center-gap_half, 1.25), f"wall_{number}_low"),
                Box((wall_x-.07, gap_center+gap_half, -1.0),
                    (wall_x+.07, 10.0, 1.25), f"wall_{number}_high")))
        crawl_points.extend((Pose(wall_x-.31, gap_center, 0, 0, Mode.WALK),
                             Pose(wall_x+.31, gap_center, 0, 0, Mode.WALK)))
    crawl_points.append(ground_goal)
    crawl_moves = [Movement.FORWARD]*(len(crawl_points)-1)
    crawl_cost, crawl_witness_safe, crawl_witness_failures = _quote_route(
        crawl_points, crawl_moves, 120, quote, gate_walls, robot_geometry=robot_geometry)
    short_crawl_cost, short_crawl_safe, short_crawl_failures = _quote_route(
        (ground_start, ground_goal), (Movement.FORWARD,), 160, quote, robot_geometry=robot_geometry)

    air_start = Pose(0.5, 5.0, 0.0, 0.0, Mode.WALK)
    air_takeoff = Pose(0.5, 5.0, 1.8, 0.0, Mode.FLY)
    air_detour = Pose(5.0, 3.15, 1.8, 0.0, Mode.FLY)
    air_mid = Pose(9.5, 5.0, 1.8, 0.0, Mode.FLY)
    air_goal = Pose(9.5, 5.0, 0.0, 0.0, Mode.WALK)
    flight_column = Box((4.72, 4.58, 0.62), (5.28, 5.42, 2.48), "flight_column")
    flight_points = (air_start, air_takeoff, air_detour, air_mid, air_goal)
    flight_moves = (Movement.TAKEOFF, Movement.FLY, Movement.FLY, Movement.LAND)
    flight_cost, flight_witness_safe, flight_witness_failures = _quote_route(
        flight_points, flight_moves, 200, quote, (*gate_walls, flight_column), robot_geometry=robot_geometry)
    sealed_wall = (Box((4.9, 0.0, -1.0), (5.1, 10.0, 1.25), "sealed_walk_wall"),)
    sealed_ground_safe = _quote_route((ground_start, ground_goal),
        (Movement.FORWARD,), 180, quote, sealed_wall, robot_geometry=robot_geometry)[1]
    sealed_wall_flight_safe = _quote_route(flight_points, flight_moves,
        240, quote, (*gate_walls, flight_column, *sealed_wall), robot_geometry=robot_geometry)[1]

    def select(*, crawl_feasible, flight_feasible, flight_authorized,
               crawl_cost, flight_cost):
        if not flight_authorized or not flight_feasible:
            return "CRAWL" if crawl_feasible else "NO_AUTHORIZED_ROUTE"
        if not crawl_feasible:
            return "FLIGHT"
        return "FLIGHT" if flight_cost < crawl_cost else "CRAWL"

    cases = [
        {"case": "crawl_infeasible_authorized_flight", "crawl_feasible": sealed_ground_safe,
         "flight_feasible": sealed_wall_flight_safe, "flight_authorized": True,
         "crawl_v5_cost": None, "flight_v5_cost": flight_cost,
         "expected": "FLIGHT", "basis": "complete WALK cross-section wall makes crawl infeasible; supplied flight route is verified"},
        {"case": "authorized_flight_cheaper_including_transitions", "crawl_feasible": crawl_witness_safe,
         "flight_feasible": flight_witness_safe, "flight_authorized": True,
         "crawl_v5_cost": crawl_cost, "flight_v5_cost": flight_cost,
         "expected": "FLIGHT", "basis": "alternating-gate crawl witness verified against walls; flight cost includes takeoff and landing"},
        {"case": "crawl_preferred_when_flight_costlier", "crawl_feasible": short_crawl_safe,
         "flight_feasible": flight_witness_safe, "flight_authorized": True,
         "crawl_v5_cost": short_crawl_cost, "flight_v5_cost": flight_cost,
         "expected": "CRAWL", "basis": "clear short crawl route is feasible and has lower V5 cost"},
        {"case": "deny_flight_when_not_authorized", "crawl_feasible": crawl_witness_safe,
         "flight_feasible": flight_witness_safe, "flight_authorized": False,
         "crawl_v5_cost": crawl_cost, "flight_v5_cost": flight_cost,
         "expected": "CRAWL", "basis": "external authorization absent regardless of flight price"},
        {"case": "no_route_when_crawl_infeasible_and_flight_unauthorized", "crawl_feasible": sealed_ground_safe,
         "flight_feasible": sealed_wall_flight_safe, "flight_authorized": False,
         "crawl_v5_cost": None, "flight_v5_cost": flight_cost,
         "expected": "NO_AUTHORIZED_ROUTE", "basis": "neither crawl nor authorized flight is available"},
    ]
    required_witnesses_verified = (not sealed_ground_safe and crawl_witness_safe and short_crawl_safe
                                  and flight_witness_safe and sealed_wall_flight_safe)
    for row in cases:
        row["decision"] = select(crawl_feasible=row["crawl_feasible"],
            flight_feasible=row["flight_feasible"],
            flight_authorized=row["flight_authorized"],
            crawl_cost=row["crawl_v5_cost"], flight_cost=row["flight_v5_cost"])
        row["passed"] = required_witnesses_verified and row["decision"] == row["expected"]
        row["local_planner_authorized_flight"] = False
        row["v5_coefficients_modified"] = False
    return {"policy_owner": "external Global Planner/mission policy; Local Planner receives only the selected ticket and supplied Motion Control capabilities",
        "local_planner_authorizes_flight": False,
        "v5_rotation_cost_per_rad": ROTATION_COST,
        "crawl_route_witness_verified": crawl_witness_safe,
        "crawl_route_witness_failures": crawl_witness_failures,
        "short_crawl_witness_verified": short_crawl_safe,
        "short_crawl_witness_failures": short_crawl_failures,
        "flight_route_witness_verified": flight_witness_safe,
        "flight_route_witness_failures": flight_witness_failures,
        "sealed_wall_flight_route_witness_verified": sealed_wall_flight_safe,
        "crawl_route_v5_cost": crawl_cost,
        "short_crawl_route_v5_cost": short_crawl_cost,
        "flight_route_v5_cost_including_takeoff_and_landing": flight_cost,
        "sealed_walk_direct_route_safe": sealed_ground_safe,
        "alternating_gate_wall_count": 8,
        "timers_used": False, "cases": cases}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--split", choices=("development", "validation"),
                        default="development")
    parser.add_argument("--level", type=int, choices=tuple(range(1, 11)), default=1)
    parser.add_argument("--allow-source-change", action="store_true",
                        help="run the working candidate with its new hash; keep the freeze manifest unchanged")
    parser.add_argument("--m4-geometry", action="store_true",
                        help="use drawing-based box dimensions and explicit synthetic transition bounds")
    parser.add_argument("--methods", nargs="+", choices=LocalPlanner.METHODS,
                        default=LocalPlanner.METHODS)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    robot_geometry = M4_SIMULATION_GEOMETRY if args.m4_geometry else None
    run(args.split, args.level, args.output, allow_source_change=args.allow_source_change,
        robot_geometry=robot_geometry, methods=args.methods)
    if args.split == "development" and args.level == 1:
        policy = _flight_policy_cases(robot_geometry)
        path = args.output.with_name("flight_policy_cases.json")
        path.write_text(json.dumps(policy, sort_keys=True, indent=2)+"\n",
                        encoding="utf-8")
        print(json.dumps({"flight_policy_cases": str(path),
                          "all_policy_cases_passed": all(x["passed"] for x in policy["cases"]),
                          "local_planner_authorized_flight": False}, sort_keys=True))


if __name__ == "__main__":
    main()
