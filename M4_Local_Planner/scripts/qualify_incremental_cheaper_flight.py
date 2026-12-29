"""Qualify a cheaper-flight route on incrementally observed development data."""
from __future__ import annotations

import argparse
from collections import defaultdict
from dataclasses import replace
import json
import math
from pathlib import Path

from local_planner.algorithms import trajectory_from_path
from local_planner.contracts import GlobalEdgeTicket, Mode, Movement
from local_planner.scenarios import M4_SIMULATION_GEOMETRY
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region
from scripts import integrated_mission_smoke as smoke
from scripts.audit_saved_flight_geometry import _lowest_cost
from scripts.run_campaign import source_hash


GEOMETRY = M4_SIMULATION_GEOMETRY
START = (1.125, 1., 0., 0., smoke.NodeMode.WALK)
TARGET_XY = (2.875, 1.)
LOC = .010
OBSTACLE_MARGIN = .025
AIR_MOVES = frozenset(("TAKEOFF", "FLY", "LAND"))


def _fixture():
    """The low partition forces a long ground detour between two nearby pads."""
    base = next(smoke.environments(splits=("development",)))
    footprint = GEOMETRY.rolling.horizontal_radius_m + math.sqrt(2) * LOC + OBSTACLE_MARGIN
    clearance = .38
    transition = replace(base.config.takeoff, clearance_m=clearance,
                         support_radius_m=max(footprint, clearance),
                         contact_radius_m=max(footprint, clearance),
                         contact_body_height_m=2 * clearance,
                         min_staging_height_m=.55)
    config = replace(base.config, walk=replace(base.config.walk, footprint_radius_m=footprint),
                     takeoff=transition, land=transition, fly_clearance_m=clearance)
    walls = (Region("low partition", Box((1.875, 0.), (2.125, 12.))),)
    air_walls = (Region("low partition", Box((1.875, 0., 0.), (2.125, 12., .25))),)
    return replace(base, name="incremental_u_partition_development",
                   ground_truth=AnalyticSpace(Box((0., 0.), (4., 14.)), walls),
                   air_truth=AnalyticSpace(Box((0., 0., 0.), (4., 14., 1.75)), air_walls),
                   config=config)


def _scan(floor, sky, pose):
    opposite = (*pose[:3], pose[3] + math.pi, pose[4])
    for sensor in (floor, sky):
        sensor.scan(pose)
        sensor.scan(opposite)


def _target(states):
    candidates = [(math.dist(pose[:2], TARGET_XY), i) for i, pose in states.items()
                  if pose[4] == smoke.NodeMode.WALK]
    distance, node = min(candidates, default=(math.inf, None))
    return node if distance <= .45 else None


def _verified_candidate(adjacency, source, goal, *, flight, check, excluded, initial_stage=0):
    """Re-route around edges proved invalid by current typed observations."""
    for _ in range(48):
        available = {node: [edge for edge in edges if edge["edge_id"] not in excluded]
                     for node, edges in adjacency.items()}
        route = _lowest_cost(available, source, goal, flight, initial_stage=initial_stage)
        if route is None:
            return None
        invalid = {edge_id for edge_id in route["edge_ids"] if not check(edge_id)}
        if not invalid:
            return route
        excluded.update(invalid)
    return None


def run(*, upstream_permission=True, seed=7, decision_budget=48):
    run_source = source_hash()
    env = _fixture()
    truth = env.observed_world()
    oracle_world = smoke._truth_world(env)
    flight_reference = smoke.FlightReference(env, oracle_world, env.config.fly_clearance_m)
    floor = smoke.Sensor(truth.occupancy, truth.geometry.resolution_m)
    sky = smoke.Sensor(truth.airspace.occupancy, truth.airspace.geometry.resolution_m)
    map_adapter = smoke.MapEvidenceAdapter(obstacle_detection_probability=1.,
                                           false_positive_probability=0.)
    evidence_bases = {}
    current = START
    latest_world = None
    graph_id = "incremental-cheaper-flight"
    publications, checks, steps = [], [], []
    committed_air = None
    landed = False

    def ticket_evidence(ticket):
        key = (ticket.map_revision, ticket.source.mode, ticket.target.mode)
        if key not in evidence_bases:
            evidence_bases[key] = smoke._map_evidence(
                map_adapter, latest_world, ticket, env, ticket.map_revision,
                localization_limit_m=LOC)
        return replace(evidence_bases[key], sensor_yaw_rad=ticket.source.yaw_rad)

    def authorize_air(revision, weights):
        if landed:
            return frozenset()
        if committed_air is not None:
            return frozenset(i for i, edge in committed_air.items() if revision.edges.get(i) == edge)
        start = next((i for i, pose in revision.states.items() if pose == current), None)
        goal = _target(revision.states)
        if start is None or goal is None:
            return frozenset()
        caps = smoke._stack_capabilities(revision, rotation_enabled=True, flight_authorized=True,
            can_stop=True, can_hover=True, provider_revision=1, robot_geometry=GEOMETRY)
        adjacency = defaultdict(list)
        for i, (a, b, motion) in revision.edges.items():
            adjacency[a].append({"edge_id":i, "target_node_id":b,
                                 "motion":{"movement":motion.movement.value},
                                 "v5_weight":{"weight":weights[i][0]}})

        def edge_safe(edge_id):
            a, b, motion = revision.edges[edge_id]
            move = Movement(motion.movement.value)
            poses = tuple(smoke.Pose(*pose[:4], smoke._mode(pose[4]))
                          for pose in (motion.source, motion.target))
            ticket = GlobalEdgeTicket(graph_id, truth.frame_id, revision.number,
                revision.map_revision, 1, edge_id, revision.number, a, b, move, *poses)
            path = trajectory_from_path(tuple(p.xyz() for p in poses), ticket, caps, {})
            return smoke.trajectory_evidence_safe(path, ticket_evidence(ticket), caps, {})

        excluded = set()
        crawl = _verified_candidate(adjacency, start, goal, flight=False,
                                    check=edge_safe, excluded=excluded)
        air = _verified_candidate(adjacency, start, goal, flight=True,
                                  check=edge_safe, excluded=excluded)
        allowed = bool(upstream_permission and crawl and air and air["cost_v5"] < crawl["cost_v5"])
        checks.append({"map_revision":revision.map_revision,"graph_revision":revision.number,
                       "crawl":crawl,"flight":air,"allowed":allowed,
                       "available_air_edges":{kind:sum(m.movement.value==kind for _,_,m in revision.edges.values())
                                              for kind in sorted(AIR_MOVES)},
                       "observed_clearance_exclusions":len(excluded)})
        if not allowed:
            return frozenset()
        return frozenset(i for i in air["edge_ids"] if revision.edges[i][2].movement.value in AIR_MOVES)

    stack = smoke.Stack(graph_id, truth.frame_id, env.config, authorize_air, seed=seed,
                        rotation_enabled=True, rotation_cost_per_rad=.5)
    sequence = stamp = 0

    def publish():
        nonlocal latest_world, stamp
        stamp += 1
        revision = len(publications) + 1
        latest_world = smoke._observed_world_snapshot(truth, floor, sky)
        evidence_bases.clear()
        priced, hits = stack.observe(latest_world, revision, stamp, confirmed_pose=current)
        publications.append({"map_revision":revision,"graph_revision":stack.revision.number,
            "ground_unknown":int(floor.mask.size-floor.mask.sum()),
            "air_unknown":int(sky.mask.size-sky.mask.sum()),"nodes":len(stack.revision.states),
            "edges":len(stack.revision.edges),"v5_priced":priced,"v5_cache_hits":hits})
        print("map", revision, "graph", stack.revision.number, "routes",
              [entry.get("allowed") for entry in checks[-1:]], flush=True)

    # Start with a bounded launch scan. The subsequent packets are observations
    # from an external simulated mapping survey, using bounded, occluded rays.
    # No complete occupancy map or reference graph is fed into Stack.
    _scan(floor, sky, START)
    publish()
    start = next((i for i, pose in stack.revision.states.items() if pose == START), None)
    if start is None:
        return {"outcome":"NO_START","publications":publications,"checks":checks}
    sequence = 1
    stamp += 1
    if not stack.feedback(stack.id, stack.revision.number, sequence, stamp, start):
        raise RuntimeError("initial localization was refused")
    for heights in ((3., 5.), (7., 9.), (11., 12.75), (1., 3., 5., 7., 9., 11., 12.75)):
        lanes = (1.125,) if len(heights) == 2 else (2.875,)
        for x in lanes:
            for y in heights:
                _scan(floor, sky, (x, y, 0., 0., smoke.NodeMode.WALK))
        publish()
    outcome = "COUNT_BUDGET"
    controller = None
    adapter = None
    caps = None
    for _ in range(decision_budget):
        if current[4] == smoke.NodeMode.WALK and math.dist(current[:2], TARGET_XY) <= .45:
            outcome = "TARGET_REACHED"
            break
        target = _target(stack.revision.states)
        if target is None or not stack.update_targets(stack.id, stack.revision.number,
                stack.revision.map_revision, sequence, sequence, {target}):
            outcome = "NO_OBSERVED_TARGET"
            break
        capabilities = smoke._stack_capabilities(stack.revision, rotation_enabled=True,
            flight_authorized=upstream_permission, can_stop=True, can_hover=upstream_permission,
            provider_revision=1 if caps is None else caps.provider_revision + 1, robot_geometry=GEOMETRY)
        if adapter is None:
            controller = smoke.SimMotionControl(capabilities)
            adapter = smoke.StackLocalPlannerAdapter(smoke.LocalPlanner.for_m4(
                controller, smoke.IntegratedV5QuoteAdapter(
                    rotation_cost_per_rad=.5, graph_prefix=graph_id)))
            adapter.feedback_sequence = sequence
        else:
            controller.replace_capabilities(capabilities)
        caps = capabilities
        confirmed = smoke.Pose(*current[:4], smoke._mode(current[4]))
        handoff = adapter.next(stack, ticket_evidence, confirmed)
        if isinstance(handoff, dict):
            outcome = handoff["status"]
            break
        decision = handoff.local_decision
        ticket = handoff.ticket
        row = {"map_revision":ticket.map_revision,"graph_revision":ticket.graph_revision,
               "edge_id":ticket.edge_id,"movement":ticket.movement.value,"decision":decision["kind"],
               "command_references":list(handoff.route_references)}
        steps.append(row)
        stamp += 1
        if decision["kind"] != "EXECUTE":
            row["reason"] = decision.get("reason")
            if not adapter.feedback(stack, handoff, status="DEFERRED",
                    confirmed_node_id=ticket.source_node_id, timestamp_ns=stamp):
                outcome = "FEEDBACK_REJECTED"
                break
            sequence = adapter.feedback_sequence
            continue
        trajectory = decision["trajectory"]
        failures = smoke._audit_local_trajectory(env, oracle_world, flight_reference, trajectory)
        failures += smoke._audit_body_truth(env, caps, (), trajectory, 0, {})
        if failures:
            row["unsafe_approval"] = failures
            outcome = "UNSAFE_APPROVAL"
            break
        if ticket.movement is Movement.TAKEOFF:
            committed_air = {i:stack.revision.edges[i] for i in stack._allowed
                             if stack.revision.edges[i][2].movement.value in AIR_MOVES}
        result = controller.execute(decision["attempt_id"], decision["authorization"], trajectory)
        if result.confirmed_pose != ticket.target or result.executed_poses != trajectory.poses:
            row["execution_unverified"] = True
            outcome = "UNVERIFIED_EXECUTION"
            break
        failures = smoke._audit_body_truth(env, caps, (), trajectory, 0, {})
        if failures:
            row["executed_collision"] = failures
            outcome = "EXECUTED_COLLISION"
            break
        row["executed_segments"] = trajectory.segment_count
        row["v5_quote"] = decision["quote_v5"]
        if not adapter.feedback(stack, handoff, status="SUCCEEDED",
                confirmed_node_id=ticket.target_node_id, timestamp_ns=stamp):
            outcome = "FEEDBACK_REJECTED"
            break
        sequence = adapter.feedback_sequence
        current = (*ticket.target.xyz(), ticket.target.yaw_rad,
                   smoke.NodeMode.WALK if ticket.target.mode is Mode.WALK else smoke.NodeMode.FLY)
        landed |= ticket.movement is Movement.LAND
        _scan(floor, sky, current)
        if (floor.mask.sum()!=floor.mask.size-publications[-1]["ground_unknown"] or
                sky.mask.sum()!=sky.mask.size-publications[-1]["air_unknown"]):
            publish()
    return {"outcome":outcome,"steps":steps,"publications":publications,"checks":checks,
            "landing_confirmed":landed,"source_sha256":run_source,"seed":seed,
            "upstream_permission":upstream_permission,"timers_used":False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--deny-flight", action="store_true")
    parser.add_argument("--decisions", type=int, default=48)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("choose a new output to preserve earlier evidence")
    result = run(upstream_permission=not args.deny_flight, decision_budget=args.decisions)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(result["outcome"], flush=True)
