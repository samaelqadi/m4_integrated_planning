#!/usr/bin/env python3
"""Targeted qualification for the v2 integrated crawl/flight route policy.

This runs four small fixtures through the unchanged Graph Generation, Cost
Function V5, Weighted Graph, Global Planner, Local Planner, and simulated
Motion Control. It is separate from the locked mission campaign and writes a
new JSON result file. Graph Generation's optional perf_counter instrumentation
is stubbed before any graph update; this script reports no computational time.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import fields, is_dataclass, replace
from enum import Enum
import hashlib
import json
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[1]
PROVIDER_ROOT = Path(os.environ.get("M4_PROVIDER_ROOT", "/tmp/m4_integrated_v2_counter"))
sys.path[:0] = [str(PROVIDER_ROOT), str(REPO)]

# This changes only the local process's optional instrumentation hook. It
# prevents Graph Generation from invoking a computational timer.
import m4_planning_core.incremental_multimodal as _incremental
_incremental.perf_counter = lambda: 0.0

from integration.stack import Stack
from local_planner.contracts import Mode, Movement, Pose
from local_planner.map_evidence import MapEvidenceAdapter
from local_planner.providers import FaultPlan, IntegratedV5QuoteAdapter, SimMotionControl
from local_planner.stack_adapter import StackLocalPlannerAdapter
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region
from m4_planning_core.heading_validation import HeadingGroundState
from m4_planning_core.graph import NodeMode
from m4_planning_core.mission1_environments import (
    AIR_RESOLUTION,
    Environment,
    GroundRoom,
    AirRoom,
    environments,
)
from m4_planning_core.multimodal_heading import ground_pose
from m4_planning_core.flight_reference import FlightReference
from scripts import integrated_mission_smoke as smoke


ROTATION_COST_PER_RAD = 0.5
GRAPH_GENERATION_SEED = 7  # v2 Stack fixture default; record independently of evidence seeds.
MASTER_EVIDENCE_SEED = 433455
DERIVED_GRAPHGEN_SEED = int.from_bytes(hashlib.sha256(
    f"M4-integrated-flight-policy:{MASTER_EVIDENCE_SEED}:GraphGeneration".encode("ascii")
).digest()[:4], "big")
LOCAL_METHOD = "deterministic_trajectory_sampling"
OUTPUT = REPO / "results" / "integrated_flight_policy_qualification" / "qualification.json"
START = ground_pose(HeadingGroundState(0.625, 4.0, 0.0, 0.0))


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _provider_hashes() -> dict[str, str]:
    names = (
        "integration/stack.py",
        "integration/m4_costfunction.py",
        "integration/m4_global_planner.hpp",
        "integration/native.cpp",
        "integration/_native.so",
        "m4_planning_core/generation.py",
    )
    return {name: _sha256(PROVIDER_ROOT / name) for name in names}


def _local_planner_hashes() -> dict[str, str]:
    names = (
        "local_planner/algorithms.py",
        "local_planner/contracts.py",
        "local_planner/geometry.py",
        "local_planner/map_evidence.py",
        "local_planner/providers.py",
        "local_planner/stack_adapter.py",
        "scripts/integrated_mission_smoke.py",
        "scripts/qualify_integrated_flight_policy.py",
    )
    return {name: _sha256(REPO / name) for name in names}


def _movement(motion) -> str:
    return str(getattr(motion.movement, "value", motion.movement)).upper()


def _mode(pose) -> str:
    return str(getattr(pose[4], "value", pose[4])).upper()


def _pose(value) -> Pose:
    x, y, z, yaw, mode = value
    return Pose(float(x), float(y), float(z), float(yaw),
                Mode.WALK if _mode(value) in ("WALK", "CRAWL") else Mode.FLY)


def _stack_pose(pose: Pose):
    mode = NodeMode.WALK if pose.mode is Mode.WALK else NodeMode.FLY
    return (pose.x_m, pose.y_m, pose.z_m, pose.yaw_rad, mode)


def _jsonable(value):
    if isinstance(value, Enum):
        return value.value
    if is_dataclass(value):
        return {field.name: _jsonable(getattr(value, field.name)) for field in fields(value)}
    if isinstance(value, dict):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_jsonable(item) for item in value]
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    return repr(value)


def _target_id(states, spec: dict) -> int | None:
    candidates = [
        (i, pose)
        for i, pose in states.items()
        if _mode(pose) in ("WALK", "CRAWL") and pose[0] >= spec["x_min"]
    ]
    if not candidates:
        return None
    return min(
        candidates,
        key=lambda item: (
            (item[1][0] - spec["x_m"]) ** 2 + (item[1][1] - spec["y_m"]) ** 2,
            item[0],
        ),
    )[0]


def _start_id(states, start_pose=START) -> int | None:
    return next((i for i, pose in states.items() if pose == start_pose), None)


def _shortest(revision, weights, start_id: int | None, target_id: int | None,
              *, require_complete_flight: bool) -> dict | None:
    """Dijkstra on actual generated directed edges and actual V5 publications."""
    if start_id is None or target_id is None:
        return None
    adjacency: dict[int, list[tuple[int, float, int, str]]] = {}
    allowed = {"FORWARD", "ROTATE", "FLY", "TAKEOFF", "LAND"}
    for edge_id, (source, target, motion) in revision.edges.items():
        movement = _movement(motion)
        if movement in allowed and edge_id in weights:
            adjacency.setdefault(source, []).append(
                (target, float(weights[edge_id][0]), edge_id, movement)
            )

    initial_mask = 0
    best = {(start_id, initial_mask): 0.0}
    previous: dict[tuple[int, int], tuple[tuple[int, int], int, str]] = {}
    queue = [(0.0, start_id, initial_mask)]
    goal_key = None
    while queue:
        cost, node_id, mask = __import__("heapq").heappop(queue)
        if cost != best.get((node_id, mask)):
            continue
        if node_id == target_id and (mask == 7 if require_complete_flight else mask == 0):
            goal_key = (node_id, mask)
            break
        for next_id, edge_cost, edge_id, movement in adjacency.get(node_id, ()):
            next_mask = mask
            if movement == "TAKEOFF":
                next_mask |= 1
            elif movement == "FLY":
                next_mask |= 2
            elif movement == "LAND":
                next_mask |= 4
            if not require_complete_flight and movement in ("FLY", "TAKEOFF", "LAND"):
                continue
            if require_complete_flight and next_mask != 0 and movement not in allowed:
                continue
            next_cost = cost + edge_cost
            key = (next_id, next_mask)
            if next_cost < best.get(key, math.inf):
                best[key] = next_cost
                previous[key] = ((node_id, mask), edge_id, movement)
                __import__("heapq").heappush(queue, (next_cost, next_id, next_mask))

    if goal_key is None:
        return None
    path: list[tuple[int, str]] = []
    cursor = goal_key
    while cursor in previous:
        old_key, edge_id, movement = previous[cursor]
        path.append((edge_id, movement))
        cursor = old_key
    path.reverse()
    if require_complete_flight:
        movements = [movement for _, movement in path]
        if not all(kind in movements for kind in ("TAKEOFF", "FLY", "LAND")):
            return None
    return {
        "cost_v5": math.fsum(float(weights[edge_id][0]) for edge_id, _ in path),
        "edge_ids": [edge_id for edge_id, _ in path],
        "movements": [movement for _, movement in path],
        "movement_counts": dict(Counter(movement for _, movement in path)),
        "first_edge_id": path[0][0] if path else None,
        "last_edge_id": path[-1][0] if path else None,
    }


def _route_from_refs(revision, weights, refs: list[dict]) -> dict:
    edge_ids = [int(ref["edge_id"]) for ref in refs]
    movements = [_movement(revision.edges[edge_id][2]) for edge_id in edge_ids]
    return {
        "cost_v5": math.fsum(float(weights[edge_id][0]) for edge_id in edge_ids),
        "edge_ids": edge_ids,
        "movements": movements,
        "movement_counts": dict(Counter(movements)),
        "first_edge_id": edge_ids[0] if edge_ids else None,
        "last_edge_id": edge_ids[-1] if edge_ids else None,
    }


def _route_oracle(env, oracle_world, route: dict | None, revision) -> list[dict]:
    if route is None:
        return []
    poses = []
    movements = []
    previous_target = None
    for edge_id, movement in zip(route["edge_ids"], route["movements"]):
        source_id, target_id, motion = revision.edges[edge_id]
        if previous_target is not None and source_id != previous_target:
            return [{"reason": "candidate edge sequence is not contiguous", "edge_id": edge_id}]
        source = _pose(revision.states[source_id])
        target = _pose(revision.states[target_id])
        if not poses:
            poses.append(source)
        poses.append(target)
        movements.append(Movement(movement))
        previous_target = target_id
    if not movements:
        return []
    view = SimpleNamespace(poses=tuple(poses), movements=tuple(movements))
    flight_reference = (FlightReference(env, oracle_world, env.config.fly_clearance_m)
                        if oracle_world.airspace else None)
    return smoke._audit_local_trajectory(env, oracle_world, flight_reference, view)


def _spaces(case: dict) -> tuple[AnalyticSpace, AnalyticSpace]:
    if case["geometry"] == "sealed_wall":
        walls = (Region("sealed_walk_wall", Box((3.75, 0.0), (4.25, 8.0))),)
    else:
        gap = float(case["gate_width_m"])
        low_center, high_center = case["gate_centers_y_m"]
        walls_list = []
        for index in range(5):
            x = 1.2 + 1.5 * index
            center = low_center if index % 2 == 0 else high_center
            low = center - gap / 2.0
            high = center + gap / 2.0
            walls_list.extend((
                Region(f"maze_{index}_low", Box((x, 0.0), (x + 0.16, low))),
                Region(f"maze_{index}_high", Box((x, high), (x + 0.16, 8.0))),
            ))
        walls = tuple(walls_list)
    ground = AnalyticSpace(Box((0.0, 0.0), (8.0, 8.0)), walls)
    air = AnalyticSpace(Box((0.0, 0.0, 0.0), (8.0, 8.0, 2.75)), ())
    return ground, air


def _save_revision(case_id: str, graph_id: str, frame: str, revision, weights,
                   *, seed: int, run_tag: str | None = None) -> dict:
    folder = OUTPUT.parent / "revisions"
    folder.mkdir(parents=True, exist_ok=True)
    payload = {
        "schema": "integrated-stack-generated-revision-v1",
        "graph_id": graph_id,
        "graph_revision": revision.number,
        "map_revision": revision.map_revision,
        "frame": frame,
        "states": [
            {"node_id": node_id, "pose": _jsonable(pose)}
            for node_id, pose in sorted(revision.states.items())
        ],
        "edges": [
            {
                "edge_id": edge_id,
                "edge_revision": revision.number,
                "source_node_id": source,
                "target_node_id": target,
                "motion": _jsonable(motion),
                "v5_weight": {
                    "weight": float(weights[edge_id][0]),
                    "cost_lower": float(weights[edge_id][1]),
                    "cost_upper": float(weights[edge_id][2]),
                } if edge_id in weights else None,
            }
            for edge_id, (source, target, motion) in sorted(revision.edges.items())
        ],
    }
    suffix = "" if seed == GRAPH_GENERATION_SEED else f"__graphseed_{seed}"
    if run_tag:
        suffix += f"__{run_tag}"
    path = folder / f"{case_id}{suffix}.json"
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return {"path": str(path), "sha256": _sha256(path), "bytes": path.stat().st_size}


def _first_takeoff_anchor(route_row: dict) -> tuple[tuple, dict] | tuple[None, dict]:
    """Use the source node of the first actual GP-selected TAKEOFF reference."""
    route = route_row.get("actual_global_route_v5")
    snapshot_info = route_row.get("revision_snapshot") or {}
    if not route or not snapshot_info.get("path"):
        return None, {"status": "NO_ACTUAL_ROUTE_SNAPSHOT"}
    snapshot_path = Path(snapshot_info["path"])
    revision = json.loads(snapshot_path.read_text(encoding="utf-8"))
    edges = {int(edge["edge_id"]): edge for edge in revision["edges"]}
    states = {int(state["node_id"]): state["pose"] for state in revision["states"]}
    command_refs = (route_row.get("actual_global_command") or {}).get("movements", [])
    for index, edge_id in enumerate(route["edge_ids"]):
        edge = edges[int(edge_id)]
        if edge["motion"]["movement"] != "TAKEOFF":
            continue
        source_id = int(edge["source_node_id"])
        pose = states[source_id]
        mode = NodeMode.WALK if str(pose[4]).upper() in ("WALK", "CRAWL") else NodeMode.FLY
        upstream_pose = (float(pose[0]), float(pose[1]), float(pose[2]), float(pose[3]), mode)
        ref = command_refs[index] if index < len(command_refs) else None
        provenance = {
            "status": "DERIVED_FROM_ACTUAL_GP_TAKEOFF_REFERENCE",
            "source_graph_id": route_row.get("graph_id"),
            "source_graph_revision": route_row.get("graph_revision"),
            "source_revision_snapshot_sha256": snapshot_info.get("sha256"),
            "source_command_execution_id": (route_row.get("actual_global_command") or {}).get("execution_id"),
            "source_takeoff_route_index": index,
            "source_takeoff_edge_id": int(edge_id),
            "source_takeoff_edge_revision": (int(ref["edge_revision"]) if ref else None),
            "source_node_id": source_id,
            "source_pose": pose,
            "target_node_id": int(edge["target_node_id"]),
            "target_pose": states[int(edge["target_node_id"])],
            "reference_matches_actual_command": bool(
                ref and int(ref["edge_id"]) == int(edge_id)),
        }
        return upstream_pose, provenance
    return None, {"status": "NO_TAKEOFF_IN_ACTUAL_ROUTE"}


def _environment(case: dict) -> tuple[Environment, object, object]:
    base = next(iter(environments(splits=("development",))))
    ground_space, air_space = _spaces(case)
    env = replace(
        base,
        name=case["case_id"],
        family="targeted_integrated_flight_policy",
        split="development",
        seed=MASTER_EVIDENCE_SEED,
        ground_truth=ground_space,
        air_truth=air_space,
        ground_hidden=(),
        air_hidden=(),
        replay=None,
    )
    observed = env.observed_world()
    return env, observed, smoke._truth_world(env)


def _evidence_for_ticket(map_adapter, observed, ticket, env, state_sequence,
                         fixed_sigma: tuple[float, float, float] | None):
    if fixed_sigma is None:
        return smoke._map_evidence(map_adapter, observed, ticket, env, state_sequence)

    def one(mode: Mode, label: str):
        return map_adapter.build(
            observed,
            ticket,
            sensor_tick=state_sequence,
            localization_sigma_m=fixed_sigma,
            detection_rng=smoke.rng_for(
                "integrated", env.seed, env.name,
                f"{label}_detection_{state_sequence}"),
            false_positive_rng=smoke.rng_for(
                "integrated", env.seed, env.name,
                f"{label}_false_positive_{state_sequence}"),
            mode_override=mode,
        )

    if ticket.movement in (Movement.TAKEOFF, Movement.LAND):
        ground = one(Mode.WALK, "ground")
        flight = one(Mode.FLY, "flight")
        return replace(
            ground,
            known_free_regions=ground.known_free_regions + flight.known_free_regions,
            observed_obstacles=ground.observed_obstacles + flight.observed_obstacles,
            unknown_regions=ground.unknown_regions + flight.unknown_regions,
        )
    return one(ticket.source.mode, ticket.source.mode.value.lower())


def _build_case(case: dict, *, run_local: bool, graph_seed: int | None = None,
                start_pose=START, run_tag: str | None = None) -> dict:
    graph_seed = GRAPH_GENERATION_SEED if graph_seed is None else graph_seed
    env, observed, oracle_world = _environment(case)
    target_spec = case["target"]
    policy_result: dict = {}

    def authorize_air(revision, weights):
        start_id = _start_id(revision.states, start_pose)
        target_id = _target_id(revision.states, target_spec)
        crawl = _shortest(revision, weights, start_id, target_id,
                          require_complete_flight=False)
        flight = _shortest(revision, weights, start_id, target_id,
                           require_complete_flight=True)
        provider_auth = bool(case["flight_provider_authorized"])
        allow_flight = provider_auth and (
            crawl is None or (flight is not None and flight["cost_v5"] < crawl["cost_v5"])
        )
        policy_result.update({
            "start_node_id": start_id,
            "target_node_id": target_id,
            "crawl_candidate": crawl,
            "complete_flight_candidate": flight,
            "provider_flight_authorized": provider_auth,
            "global_policy_allowed_flight": allow_flight,
            "policy_rule": "provider authorized AND (crawl infeasible OR full V5 flight route with TAKEOFF+FLY+LAND is strictly cheaper)",
        })
        if not allow_flight:
            return frozenset()
        return frozenset(
            edge_id for edge_id, (_, _, motion) in revision.edges.items()
            if _movement(motion) in ("FLY", "TAKEOFF", "LAND")
        )

    graph_id = f"integrated-flight-policy-{case['case_id']}" + (
        f"-{run_tag}" if run_tag else "")
    stack = Stack(
        graph_id,
        observed.frame_id or "synthetic_world",
        env.config,
        authorize_air,
        profile="I",
        sensor_range=None,
        near_range=0.0,
        seed=graph_seed,
        rotation_enabled=True,
        rotation_cost_per_rad=ROTATION_COST_PER_RAD,
    )
    priced, cache_hits = stack.observe(observed, 1, 1, confirmed_pose=start_pose)
    revision = stack.revision
    initial_weights = dict(stack._weights)
    start_id = _start_id(revision.states, start_pose)
    target_id = policy_result.get("target_node_id")
    if target_id is None:
        target_id = _target_id(revision.states, target_spec)
    if start_id is None:
        return {
            "case_id": case["case_id"],
            "status": "BLOCKED_NO_GRAPH_START",
            "reason": "actual Graph Generation did not publish the configured start anchor",
            "generated_nodes": len(revision.states),
            "generated_edges": len(revision.edges),
            "priced_edges": priced,
            "policy_callback": policy_result,
        }

    assert stack.feedback(stack.id, revision.number, 1, 1, start_id)
    target_updated = (target_id is not None and stack.update_targets(
        stack.id, revision.number, revision.map_revision, 1, 1, {target_id}))
    crawl = policy_result.get("crawl_candidate")
    flight = policy_result.get("complete_flight_candidate")
    if not target_updated:
        return {
            "case_id": case["case_id"],
            "status": "BLOCKED_NO_TARGET",
            "reason": "no matching actual Graph Generation WALK viewpoint was published",
            "target_spec": target_spec,
            "generated_nodes": len(revision.states),
            "generated_edges": len(revision.edges),
            "priced_edges": priced,
            "policy_callback": policy_result,
        }

    decision_counts_before = stack._bridge.metrics()
    selected_route: dict | None = None
    command = None
    status = "UNKNOWN"
    local_payload = None
    map_adapter = MapEvidenceAdapter(
        obstacle_detection_probability=1.0,
        false_positive_probability=0.0,
        obstacle_uncertainty_m=(0.0 if case.get("transition_evidence_sigma_m") is not None else 0.025),
    )
    confirmed_pose = _pose(revision.states[start_id])

    if run_local:
        capabilities = smoke._stack_capabilities(
            revision,
            rotation_enabled=True,
            flight_authorized=case["flight_provider_authorized"],
            can_stop=False,
            can_hover=False,
            provider_revision=1,
        )
        provider = SimMotionControl(capabilities, FaultPlan())
        planner = smoke.LocalPlanner(
            LOCAL_METHOD,
            provider,
            IntegratedV5QuoteAdapter(
                rotation_cost_per_rad=ROTATION_COST_PER_RAD,
                graph_prefix=f"policy-{case['case_id']}",
            ),
        )
        adapter = StackLocalPlannerAdapter(planner)
        adapter.feedback_sequence = 1
        step_rows = []
        state_sequence = 1
        progress_to_takeoff = case["case_id"] in (
            "crawl_infeasible_authorized_flight",
            "flight_cheaper_including_transitions",
        )
        step_limit = 128 if progress_to_takeoff else 1
        transition_exercised = None
        terminal_handoff = None

        for step_index in range(step_limit):
            evidence_holder = []

            def build_evidence(ticket, seq=state_sequence):
                evidence = _evidence_for_ticket(
                    map_adapter, observed, ticket, env, seq,
                    case.get("transition_evidence_sigma_m"),
                )
                evidence_holder.append(evidence)
                return evidence

            handoff = adapter.next(
                stack,
                build_evidence,
                confirmed_pose,
            )
            if isinstance(handoff, dict):
                status = handoff.get("status", "UNKNOWN")
                command = handoff.get("command") if command is None else command
                terminal_handoff = {
                    "status": status,
                    "reason": handoff.get("reason"),
                    "command": handoff.get("command"),
                }
                if step_rows:
                    step_rows[-1]["next_terminal_handoff"] = terminal_handoff
                break

            status = handoff.global_decision.get("status", "UNKNOWN")
            if command is None:
                command = handoff.command
                selected_route = _route_from_refs(revision, initial_weights,
                                                  command["movements"])
            expected_ref = (command["movements"][step_index]
                            if command and step_index < len(command["movements"])
                            else None)
            local_result = handoff.local_decision
            ticket = handoff.ticket
            step_row = {
                "step_index": step_index,
                "global_execution_id": handoff.command["execution_id"],
                "global_edge_reference": dict(handoff.edge_reference),
                "expected_initial_route_reference": expected_ref,
                "matches_initial_route_order": bool(
                    expected_ref and int(expected_ref["edge_id"]) == ticket.edge_id
                    and int(expected_ref["edge_revision"]) == handoff.edge_reference["edge_revision"]
                ),
                "matches_current_global_command_first_reference": bool(
                    handoff.command.get("movements") and
                    int(handoff.command["movements"][0]["edge_id"]) == ticket.edge_id and
                    int(handoff.command["movements"][0]["edge_revision"]) ==
                    handoff.edge_reference["edge_revision"]
                ),
                "current_global_command_references": list(handoff.command.get("movements", ())),
                "ticket_edge_id": ticket.edge_id,
                "ticket_movement": ticket.movement.value,
                "local_kind": local_result.get("kind"),
                "local_reason": local_result.get("reason"),
                "trajectory_movements": [m.value for m in local_result["trajectory"].movements]
                    if "trajectory" in local_result else [],
                "quote_v5": local_result.get("quote_v5"),
                "evidence_localization_sigma_m": (list(evidence_holder[-1].localization_sigma_m)
                                                   if evidence_holder else None),
                "evidence_obstacle_uncertainty_m": (evidence_holder[-1].obstacle_uncertainty_m
                                                     if evidence_holder else None),
            }
            if local_result.get("kind") != "EXECUTE":
                feedback_accepted = adapter.feedback(
                    stack, handoff, status="DEFERRED",
                    confirmed_node_id=ticket.source_node_id,
                    timestamp_ns=2 + step_index,
                )
                step_row.update({"stack_feedback_status": "DEFERRED",
                                 "stack_feedback_accepted": feedback_accepted})
                step_rows.append(step_row)
                break

            trajectory = local_result["trajectory"]
            approved_failures = smoke._audit_local_trajectory(
                env,
                oracle_world,
                FlightReference(env, oracle_world, env.config.fly_clearance_m)
                    if oracle_world.airspace else None,
                trajectory,
            )
            execution = provider.execute(
                local_result["attempt_id"], local_result["authorization"], trajectory)
            provider_feedback_accepted = provider.accept_feedback(execution)
            segment_count = min(max(0, len(execution.executed_poses) - 1),
                                trajectory.segment_count)
            executed_view = SimpleNamespace(
                poses=tuple(execution.executed_poses[:segment_count + 1]),
                movements=tuple(trajectory.movements[:segment_count]),
            )
            execution_failures = smoke._audit_local_trajectory(
                env,
                oracle_world,
                FlightReference(env, oracle_world, env.config.fly_clearance_m)
                    if oracle_world.airspace else None,
                executed_view,
                approved_trajectory=trajectory,
            )
            succeeded = execution.outcome.value == "SUCCEEDED"
            feedback_status = "SUCCEEDED" if succeeded else "DEFERRED"
            confirmed_node = (ticket.target_node_id if succeeded and
                              execution.confirmed_pose == ticket.target else ticket.source_node_id)
            feedback_accepted = adapter.feedback(
                stack,
                handoff,
                status=feedback_status,
                confirmed_node_id=confirmed_node,
                timestamp_ns=2 + step_index,
            )
            step_row.update({
                "attempt_id": execution.attempt_id,
                "execution_outcome": execution.outcome.value,
                "executed_segment_count": segment_count,
                "approval_oracle_failures": approved_failures,
                "execution_oracle_failures": execution_failures,
                "provider_authorized": bool(local_result["authorization"].accepted),
                "motion_control_feedback_accepted": provider_feedback_accepted,
                "stack_feedback_status": feedback_status,
                "stack_feedback_accepted": feedback_accepted,
                "provider_operations_after_step": dict(provider.counters),
            })
            step_rows.append(step_row)
            if succeeded:
                confirmed_pose = execution.confirmed_pose
            else:
                break
            if ticket.movement is Movement.TAKEOFF:
                transition_exercised = {
                    "movement": ticket.movement.value,
                    "edge_id": ticket.edge_id,
                    "edge_revision": handoff.edge_reference["edge_revision"],
                    "global_execution_id": handoff.command["execution_id"],
                    "global_command_references": list(handoff.command.get("movements", ())),
                    "route_step_index": step_index,
                    "provider_authorized": bool(local_result["authorization"].accepted),
                    "execution_outcome": execution.outcome.value,
                    "independent_approval_failures": approved_failures,
                    "independent_execution_failures": execution_failures,
                    "stack_feedback_accepted": feedback_accepted,
                }
                break
            if not progress_to_takeoff or not succeeded:
                break
            # Mirror the integrated smoke loop: publish a fresh Mapping view,
            # re-anchor Graph Generation at confirmed localization, refresh
            # temporary LP exclusions, and republish the outstanding target
            # before requesting the next Global Planner handoff.
            next_map_revision = int(stack.revision.map_revision) + 1
            next_stamp = 3 + step_index
            try:
                graphgen_result = stack.observe(
                    observed,
                    next_map_revision,
                    next_stamp,
                    confirmed_pose=_stack_pose(confirmed_pose),
                )
                exclusions_cleared = adapter.refresh_local_exclusions(stack)
                updated_capabilities = smoke._stack_capabilities(
                    stack.revision,
                    rotation_enabled=True,
                    flight_authorized=case["flight_provider_authorized"],
                    can_stop=False,
                    can_hover=False,
                    provider_revision=capabilities.provider_revision,
                )
                if updated_capabilities != capabilities:
                    capabilities = replace(
                        updated_capabilities,
                        provider_revision=capabilities.provider_revision + 1,
                    )
                    provider.replace_capabilities(capabilities)
                refreshed_target_id = _target_id(stack.revision.states, target_spec)
                target_republished = stack.update_targets(
                    stack.id,
                    stack.revision.number,
                    stack.revision.map_revision,
                    stack._seq,
                    step_index + 2,
                    {refreshed_target_id} if refreshed_target_id is not None else set(),
                ) if refreshed_target_id is not None else False
                if refreshed_target_id is not None:
                    target_id = refreshed_target_id
                step_row["reobservation"] = {
                    "accepted": True,
                    "map_revision": stack.revision.map_revision,
                    "graph_revision": stack.revision.number,
                    "graph_generation_result": list(graphgen_result),
                    "local_exclusions_cleared": exclusions_cleared,
                    "capability_revision": capabilities.provider_revision,
                    "target_republished": target_republished,
                    "state_sequence": stack._seq,
                }
            except Exception as exc:
                step_row["reobservation"] = {
                    "accepted": False,
                    "reason": f"{type(exc).__name__}: {exc}",
                }
                break
            if not target_republished:
                break
            state_sequence = stack._seq

        local_payload = {
            "kind": step_rows[0]["local_kind"] if step_rows else None,
            "method": LOCAL_METHOD,
            "provider_authorized_transition_ids": sorted(
                capabilities.authorized_transition_edge_ids),
            "steps": step_rows,
            "executed_transition": transition_exercised,
            "terminal_handoff": terminal_handoff,
            "progress_stop_reason": (
                "first TAKEOFF edge approved, executed, and truth-audited"
                if transition_exercised else
                (f"Global Planner terminal handoff: {status}" if status != "MOVE" else
                 ("single ordinary local edge executed" if not progress_to_takeoff else
                  "bounded progression ended before TAKEOFF"))
            ),
            "provider_operations_total": dict(provider.counters),
        }
    else:
        handoff = stack.next()
        if isinstance(handoff, dict):
            command = handoff.get("command")
            selected_route = (_route_from_refs(revision, initial_weights, command["movements"])
                              if command else None)
            status = handoff.get("status", "UNKNOWN")
        else:
            command = handoff.command
            selected_route = _route_from_refs(revision, initial_weights, command["movements"])
            status = handoff.global_decision.get("status", "UNKNOWN")

    # Independently check the generated alternative routes and the actual GP path.
    crawl_failures = _route_oracle(env, oracle_world, crawl, revision)
    flight_failures = _route_oracle(env, oracle_world, flight, revision)
    selected_route_failures = _route_oracle(env, oracle_world, selected_route, revision)


    result = {
        "case_id": case["case_id"],
        "run_tag": run_tag,
        "geometry": case["geometry"],
        "gate_width_m": case.get("gate_width_m"),
        "gate_centers_y_m": case.get("gate_centers_y_m"),
        "flight_provider_authorized": case["flight_provider_authorized"],
        "status": status,
        "graph_id": graph_id,
        "graph_revision": revision.number,
        "map_revision": revision.map_revision,
        "graph_generation_seed": graph_seed,
        "start_pose": _jsonable(start_pose),
        "start_node_id": start_id,
        "target_node_id": target_id,
        "target_pose": _jsonable(revision.states[target_id]) if target_id is not None else None,
        "generated_nodes": len(revision.states),
        "generated_edges": len(revision.edges),
        "priced_edges": priced,
        "v5_cache_hits": cache_hits,
        "revision_snapshot": _save_revision(
            case["case_id"], graph_id, stack.frame, revision, initial_weights,
            seed=graph_seed, run_tag=run_tag),
        "policy_callback": policy_result,
        "crawl_candidate_v5": crawl,
        "complete_flight_candidate_v5": flight,
        "actual_global_command": command,
        "actual_global_route_v5": selected_route,
        "independent_oracle": {
            "crawl_candidate_failures": crawl_failures,
            "complete_flight_candidate_failures": flight_failures,
            "actual_global_route_failures": selected_route_failures,
        },
        "local_motion_control": local_payload,
        "global_planner_operation_delta": {
            key: stack._bridge.metrics().get(key, 0) - decision_counts_before.get(key, 0)
            for key in stack._bridge.metrics()
        },
    }
    if crawl is not None and flight is not None:
        result["rotation_sensitivity_fixed_routes"] = _rotation_sensitivity(
            revision, initial_weights, crawl, flight)
    return result


def _rotation_sensitivity(revision, weights, crawl: dict, flight: dict) -> dict:
    def split(route):
        rotation_cost = math.fsum(
            float(weights[edge_id][0])
            for edge_id, movement in zip(route["edge_ids"], route["movements"])
            if movement == "ROTATE"
        )
        angle = rotation_cost / ROTATION_COST_PER_RAD
        return {
            "current_rotation_cost_v5": rotation_cost,
            "rotation_angle_rad": angle,
            "nonrotation_v5_cost": route["cost_v5"] - rotation_cost,
            "contains_rotate": any(movement == "ROTATE" for movement in route["movements"]),
        }
    crawl_parts, flight_parts = split(crawl), split(flight)
    denominator = flight_parts["rotation_angle_rad"] - crawl_parts["rotation_angle_rad"]
    threshold = None
    if abs(denominator) > 1e-12:
        threshold = (crawl_parts["nonrotation_v5_cost"] -
                     flight_parts["nonrotation_v5_cost"]) / denominator
    return {
        "coefficient_used": ROTATION_COST_PER_RAD,
        "crawl": crawl_parts,
        "complete_flight": flight_parts,
        "fixed_route_break_even_rotation_cost_per_rad": threshold,
        "interpretation": "Algebraic threshold for these exact two provider-generated routes only; routes and global ranking may change if the coefficient changes. The configured V5 coefficient was not modified.",
    }


def _evidence_seed_sensitivity(case_result: dict, case: dict) -> list[dict]:
    """Repeat the first selected ticket's LP/MC check with three evidence seeds."""
    if not case_result.get("actual_global_command") or case_result.get("status") != "MOVE":
        return []
    env, observed, oracle_world = _environment(case)
    revision_id = case_result["target_node_id"]
    graph_id = case_result["graph_id"]
    start_pose = _stack_pose(_pose(case_result.get("start_pose", _jsonable(START))))
    # Reconstruct the same deterministic revision from the case fixture so the
    # evidence-seed probes stay ticket-bound to an actual upstream edge.
    def allow_all(revision, weights):
        return frozenset(i for i, (_, _, motion) in revision.edges.items()
                         if _movement(motion) in ("FLY", "TAKEOFF", "LAND"))
    stack = Stack(graph_id, observed.frame_id or "synthetic_world", env.config, allow_all,
                  profile="I", sensor_range=None, near_range=0.0,
                  seed=GRAPH_GENERATION_SEED, rotation_enabled=True,
                  rotation_cost_per_rad=ROTATION_COST_PER_RAD)
    stack.observe(observed, 1, 1, confirmed_pose=start_pose)
    start_id = _start_id(stack.revision.states, start_pose)
    if start_id is None or revision_id not in stack.revision.states:
        return [{"status": "BLOCKED_REPLAY_REVISION_MISMATCH"}]
    assert stack.feedback(stack.id, stack.revision.number, 1, 1, start_id)
    assert stack.update_targets(stack.id, stack.revision.number, stack.revision.map_revision,
                                1, 1, {revision_id})
    # First call obtains the real GP command and ticket for all probes.
    temporary_caps = smoke._stack_capabilities(
        stack.revision, rotation_enabled=True, flight_authorized=True,
        can_stop=False, can_hover=False, provider_revision=1)
    temp_provider = SimMotionControl(temporary_caps, FaultPlan())
    temp_adapter = StackLocalPlannerAdapter(smoke.LocalPlanner(
        LOCAL_METHOD, temp_provider,
        IntegratedV5QuoteAdapter(rotation_cost_per_rad=ROTATION_COST_PER_RAD,
                                 graph_prefix="evidence-seed-route")))
    map_adapter = MapEvidenceAdapter(obstacle_detection_probability=1.0,
                                     false_positive_probability=0.0)
    temp_handoff = temp_adapter.next(
        stack,
        lambda ticket: smoke._map_evidence(map_adapter, observed, ticket, env, 1),
        _pose(stack.revision.states[start_id]),
    )
    if isinstance(temp_handoff, dict) or temp_handoff.local_decision.get("kind") != "EXECUTE":
        return [{"status": "BLOCKED_NO_EXECUTABLE_FIRST_TICKET"}]
    ticket = temp_handoff.ticket
    probes = []
    for seed in (MASTER_EVIDENCE_SEED, 638841329, 83017):
        seed_env = replace(env, seed=seed)
        provider = SimMotionControl(temporary_caps, FaultPlan())
        planner = smoke.LocalPlanner(
            LOCAL_METHOD,
            provider,
            IntegratedV5QuoteAdapter(rotation_cost_per_rad=ROTATION_COST_PER_RAD,
                                     graph_prefix=f"evidence-seed-{seed}"),
        )
        evidence_adapter = MapEvidenceAdapter(obstacle_detection_probability=1.0,
                                              false_positive_probability=0.0)
        evidence = smoke._map_evidence(evidence_adapter, observed, ticket, seed_env, 1)
        decision = planner.plan(ticket, evidence, ticket.source)
        row = {
            "evidence_seed": seed,
            "local_kind": decision.get("kind"),
            "ticket_edge_id": ticket.edge_id,
            "ticket_movement": ticket.movement.value,
            "local_trajectory_movements": [m.value for m in decision["trajectory"].movements]
                if "trajectory" in decision else [],
            "local_quote_v5": decision.get("quote_v5"),
            "localization_sigma_m": list(evidence.localization_sigma_m),
        }
        if decision.get("kind") == "EXECUTE":
            trajectory = decision["trajectory"]
            row["approval_oracle_failures"] = smoke._audit_local_trajectory(
                seed_env, oracle_world,
                FlightReference(seed_env, oracle_world, seed_env.config.fly_clearance_m)
                    if oracle_world.airspace else None,
                trajectory,
            )
            execution = provider.execute(decision["attempt_id"], decision["authorization"], trajectory)
            provider_feedback_accepted = provider.accept_feedback(execution)
            segments = min(max(0, len(execution.executed_poses) - 1), trajectory.segment_count)
            view = SimpleNamespace(poses=tuple(execution.executed_poses[:segments + 1]),
                                   movements=tuple(trajectory.movements[:segments]))
            row.update({
                "execution_outcome": execution.outcome.value,
                "motion_control_feedback_accepted": provider_feedback_accepted,
                "execution_oracle_failures": smoke._audit_local_trajectory(
                    seed_env, oracle_world,
                    FlightReference(seed_env, oracle_world, seed_env.config.fly_clearance_m)
                        if oracle_world.airspace else None,
                    view,
                    approved_trajectory=trajectory,
                ),
                "provider_operations": dict(provider.counters),
            })
        probes.append(row)
    return probes


def main() -> int:
    cases = (
        {
            "case_id": "crawl_infeasible_authorized_flight",
            "geometry": "sealed_wall",
            "flight_provider_authorized": True,
            "target": {"x_min": 6.5, "x_m": 7.25, "y_m": 4.0},
        },
        {
            "case_id": "flight_cheaper_including_transitions",
            "geometry": "alternating_gate_maze",
            "gate_width_m": 1.0,
            "gate_centers_y_m": (0.75, 7.25),
            "flight_provider_authorized": True,
            "target": {"x_min": 7.5, "x_m": 7.67, "y_m": 1.076},
        },
        {
            "case_id": "crawl_feasible_cheaper_prefers_crawl",
            "geometry": "alternating_gate_maze",
            "gate_width_m": 1.7,
            "gate_centers_y_m": (1.3, 6.7),
            "flight_provider_authorized": True,
            "target": {"x_min": 7.5, "x_m": 7.67, "y_m": 1.076},
        },
        {
            "case_id": "no_flight_authorization_forbids_flight",
            "geometry": "sealed_wall",
            "flight_provider_authorized": False,
            "target": {"x_min": 6.5, "x_m": 7.25, "y_m": 4.0},
        },
    )
    print("Capturing seed-7 default-anchor routes for TAKEOFF-source provenance", flush=True)
    seed7_default_prefix = [
        _build_case(cases[index], run_local=False, graph_seed=GRAPH_GENERATION_SEED,
                    start_pose=START, run_tag="seed7_default_anchor")
        for index in (0, 1)
    ]

    rows = []
    transition_provenance = {}
    for index in (0, 1):
        case = dict(cases[index])
        start_pose, provenance = _first_takeoff_anchor(seed7_default_prefix[index])
        case["transition_evidence_sigma_m"] = (0.0, 0.0, 0.0)
        print(f"Executing seed-7 GP-selected TAKEOFF ticket: {case['case_id']}", flush=True)
        row = (_build_case(case, run_local=True, graph_seed=GRAPH_GENERATION_SEED,
                           start_pose=start_pose, run_tag="seed7_takeoff_anchor")
               if start_pose is not None else {
                   "case_id": case["case_id"],
                   "status": "BLOCKED_NO_TAKEOFF_SOURCE",
                   "reason": provenance.get("status"),
               })
        row["transition_start_provenance"] = provenance
        rows.append(row)
        transition_provenance[case["case_id"]] = provenance

    print(f"Running crawl-cheaper control: {cases[2]['case_id']}", flush=True)
    rows.append(_build_case(cases[2], run_local=True, graph_seed=GRAPH_GENERATION_SEED,
                            start_pose=START, run_tag="seed7_default_local"))
    print(f"Running no-authorization control: {cases[3]['case_id']}", flush=True)
    rows.append(_build_case(cases[3], run_local=False, graph_seed=GRAPH_GENERATION_SEED,
                            start_pose=START, run_tag="seed7_default_local"))

    print("Requalifying default-anchor route selection with derived GraphGen seed", flush=True)
    derived_rows = [
        _build_case(case, run_local=False, graph_seed=DERIVED_GRAPHGEN_SEED,
                    start_pose=START, run_tag="derived_default_anchor")
        for case in cases
    ]
    derived_transition_rows = []
    derived_transition_provenance = {}
    for index in (0, 1):
        case = dict(cases[index])
        start_pose, provenance = _first_takeoff_anchor(derived_rows[index])
        case["transition_evidence_sigma_m"] = (0.0, 0.0, 0.0)
        print(f"Executing derived-seed GP-selected TAKEOFF ticket: {case['case_id']}", flush=True)
        row = (_build_case(case, run_local=True, graph_seed=DERIVED_GRAPHGEN_SEED,
                           start_pose=start_pose, run_tag="derived_takeoff_anchor")
               if start_pose is not None else {
                   "case_id": case["case_id"],
                   "status": "BLOCKED_NO_TAKEOFF_SOURCE",
                   "reason": provenance.get("status"),
               })
        row["transition_start_provenance"] = provenance
        derived_transition_rows.append(row)
        derived_transition_provenance[case["case_id"]] = provenance

    seed_sensitivity = _evidence_seed_sensitivity(rows[1], cases[1])
    seed7_default_route_selection = seed7_default_prefix + rows[2:]
    payload = {
        "schema": "integrated-flight-policy-qualification-v1",
        "scope": "Targeted development qualification only; not locked evaluation, production integration, or physical safety evidence.",
        "timer_policy": "No computational timers. Upstream optional Graph Generation perf_counter instrumentation was stubbed before updates.",
        "provider_root": str(PROVIDER_ROOT),
        "provider_file_sha256": _provider_hashes(),
        "local_planner_file_sha256": _local_planner_hashes(),
        "qualification_script_sha256": _sha256(Path(__file__).resolve()),
        "v2_zip_sha256": _sha256(Path("/mnt/c/Users/samat/Downloads/M4_Pre_Local_Planner_Fresh_Start_v2.zip"))
            if Path("/mnt/c/Users/samat/Downloads/M4_Pre_Local_Planner_Fresh_Start_v2.zip").is_file()
            else None,
        "graph_generation_seed": GRAPH_GENERATION_SEED,
        "derived_graph_generation_seed": DERIVED_GRAPHGEN_SEED,
        "graph_generation_seed_derivation": "first 32 bits of SHA-256('M4-integrated-flight-policy:433455:GraphGeneration')",
        "graph_generation_seed_policy": "Seed 7 preserves the existing v2 integrated-stack fixture baseline. A separate independently derived GraphGen stream from master seed 433455 requalifies actual route selection for all four cases; seed 7 is retained as baseline, not claimed to be mandatory.",
        "master_evidence_seed": MASTER_EVIDENCE_SEED,
        "rotation_cost_per_rad": ROTATION_COST_PER_RAD,
        "local_method": LOCAL_METHOD,
        "movement_reference_contract": "Actual Stack command references are preserved in order; StackLocalPlannerAdapter consumes only the first selected edge ticket. LP cannot add TAKEOFF/LAND or change the global route.",
        "flight_policy_contract": "Only the Stack/Global Planner authorization callback can expose flight and transition arcs. It exposes them only when the supplied provider authorizes flight and crawl is infeasible or a complete actual-V5 flight route (TAKEOFF+FLY+LAND) is strictly cheaper than the actual-V5 crawl route.",
        "cases": rows,
        "seed7_default_anchor_route_selection": seed7_default_route_selection,
        "derived_graph_generation_route_selection": derived_rows,
        "derived_graph_generation_transition_execution": derived_transition_rows,
        "seed7_transition_start_provenance": transition_provenance,
        "derived_transition_start_provenance": derived_transition_provenance,
        "geometry_sensitivity": {
            "flight_cheaper_default_anchor": seed7_default_prefix[1],
            "crawl_cheaper_default_anchor": rows[2],
            "interpretation": "The matched default start and target are evaluated under two generated 5-gate geometries. Gate width and gate-center spacing both change; this is a small route-ranking sensitivity check, not a one-variable causal estimate.",
        },
        "seed7_default_anchor_case2_rotation_sensitivity":
            seed7_default_prefix[1].get("rotation_sensitivity_fixed_routes"),
        "evidence_seed_sensitivity_case_2": seed_sensitivity,
        "limitations": [
            "Simulated analytic worlds and simulated Motion Control only; no physical safety or hardware-readiness claim.",
            "Cases 1 and 2 use a second actual Stack run whose confirmed start is the source node of the first TAKEOFF in a separately preserved default-anchor GP route. The new Stack regenerates, reprices, reapplies the policy gate, and selects its own route; the LP ticket is not manufactured from the earlier edge reference. The transition subcase executes through TAKEOFF only. The remaining FLY and LAND route segments are independently swept by the upstream truth oracle.",
            "The default-anchor LP progression was separately preserved; it stopped before TAKEOFF when Local Planner returned bounded local alternatives exhausted on a Graph Generation FORWARD edge, even though the full selected route passed the independent oracle. The transition-source subcase qualifies TAKEOFF handling and does not erase that preceding-edge gap.",
            "The focused transition-source cases use zero localization and obstacle inflation in simulated Mapping evidence to isolate the directed TAKEOFF contract. Separate case-2 evidence seeds test nonzero localization uncertainty.",
            "V5 rotation threshold is algebraic for the two exact provider-generated candidate routes. It does not rerun the Global Planner at other coefficients; V5 coefficients were not modified.",
            "Seed 7 is retained for the baseline integrated cases because it is the existing v2 fixture seed. A separate SHA-256-derived GraphGen seed from master seed 433455 is also evaluated for all four route-selection cases.",
        ],
    }
    failed = []
    by_id = {row["case_id"]: row for row in rows}
    c1 = by_id["crawl_infeasible_authorized_flight"]
    if c1.get("status") != "MOVE" or c1.get("crawl_candidate_v5") is not None:
        failed.append("case 1 did not demonstrate crawl infeasibility plus actual flight route")
    c2 = by_id["flight_cheaper_including_transitions"]
    if not c2.get("complete_flight_candidate_v5") or not c2.get("crawl_candidate_v5") or not (
        c2["complete_flight_candidate_v5"]["cost_v5"] < c2["crawl_candidate_v5"]["cost_v5"]
    ):
        failed.append("case 2 did not show a lower full flight V5 route")
    if not all(m in c2.get("actual_global_route_v5", {}).get("movements", [])
               for m in ("TAKEOFF", "FLY", "LAND")):
        failed.append("actual GP did not select a complete flight route in cheaper-flight case")
    for transition_case in (c1, c2):
        local = transition_case.get("local_motion_control") or {}
        transition = local.get("executed_transition")
        first_global_movement = (transition_case.get("actual_global_route_v5") or {}).get(
            "movements", [None])[0]
        first_ticket_movement = ((local.get("steps") or [{}])[0].get("ticket_movement"))
        if first_global_movement != "TAKEOFF" or first_ticket_movement != "TAKEOFF":
            failed.append(f"{transition_case['case_id']} did not reselect TAKEOFF as the actual GP first ticket")
        if (not transition or transition.get("movement") != "TAKEOFF" or
                transition.get("execution_outcome") != "SUCCEEDED" or
                not transition.get("provider_authorized") or
                not transition.get("stack_feedback_accepted") or
                transition.get("independent_approval_failures") or
                transition.get("independent_execution_failures")):
            failed.append(f"{transition_case['case_id']} did not execute and truth-audit its route-referenced TAKEOFF")
        command_refs = (transition or {}).get("global_command_references", [])
        if transition and not any(
            int(ref["edge_id"]) == transition["edge_id"] and
            int(ref["edge_revision"]) == transition["edge_revision"]
            for ref in command_refs
        ):
            failed.append(f"{transition_case['case_id']} TAKEOFF was not in actual GP command references")
    c3 = by_id["crawl_feasible_cheaper_prefers_crawl"]
    if not c3.get("crawl_candidate_v5") or not c3.get("complete_flight_candidate_v5") or not (
        c3["crawl_candidate_v5"]["cost_v5"] < c3["complete_flight_candidate_v5"]["cost_v5"]
    ):
        failed.append("case 3 did not show a lower actual V5 crawl route")
    if any(m in c3.get("actual_global_route_v5", {}).get("movements", [])
           for m in ("TAKEOFF", "FLY", "LAND")):
        failed.append("actual GP used flight in crawl-cheaper case")
    c4 = by_id["no_flight_authorization_forbids_flight"]
    if c4.get("status") == "MOVE" or c4.get("actual_global_route_v5") is not None:
        failed.append("no-authorization case did not block the actual GP route")
    for local_case in (c1, c2, c3):
        steps = (local_case.get("local_motion_control") or {}).get("steps", [])
        if not steps:
            failed.append(f"{local_case['case_id']} had no Local Planner/Motion Control progression")
        for step in steps:
            if (step.get("local_kind") != "EXECUTE" or
                    step.get("execution_outcome") != "SUCCEEDED" or
                    not step.get("provider_authorized") or
                    not step.get("motion_control_feedback_accepted") or
                    not step.get("stack_feedback_accepted")):
                failed.append(f"{local_case['case_id']} missed provider execution or feedback on a local step")
            if not step.get("matches_current_global_command_first_reference"):
                failed.append(f"{local_case['case_id']} local ticket did not match the current actual GP command reference")
            if step.get("approval_oracle_failures") or step.get("execution_oracle_failures"):
                failed.append(f"{local_case['case_id']} local segment failed the independent truth oracle")
    for row in rows:
        oracle = row.get("independent_oracle", {})
        if any(oracle.get(k) for k in (
            "crawl_candidate_failures", "complete_flight_candidate_failures",
            "actual_global_route_failures",
        )):
            failed.append(f"independent truth oracle rejected route in {row['case_id']}")
        local = row.get("local_motion_control") or {}
        if local.get("kind") == "EXECUTE" and (
            local.get("local_trajectory_oracle_failures") or local.get("execution_oracle_failures")
        ):
            failed.append(f"independent truth oracle rejected local execution in {row['case_id']}")
    if any(probe.get("execution_oracle_failures") or probe.get("approval_oracle_failures")
           for probe in seed_sensitivity):
        failed.append("independent truth oracle rejected evidence-seed sensitivity execution")
    if any(probe.get("execution_outcome") != "SUCCEEDED" or
           not probe.get("motion_control_feedback_accepted")
           for probe in seed_sensitivity if probe.get("local_kind") == "EXECUTE"):
        failed.append("evidence-seed sensitivity missed simulated Motion Control feedback")
    for row in derived_rows:
        allowed = (row.get("policy_callback") or {}).get("global_policy_allowed_flight")
        route = row.get("actual_global_route_v5") or {}
        selected_flight = any(movement in route.get("movements", [])
                              for movement in ("TAKEOFF", "FLY", "LAND"))
        if row.get("status") == "MOVE" and bool(allowed) != selected_flight:
            failed.append(f"derived-seed GP route contradicted the route-level flight policy in {row['case_id']}")
    for row in derived_transition_rows:
        transition = (row.get("local_motion_control") or {}).get("executed_transition")
        first_movement = (row.get("actual_global_route_v5") or {}).get("movements", [None])[0]
        if (first_movement != "TAKEOFF" or not transition or
                transition.get("movement") != "TAKEOFF" or
                transition.get("execution_outcome") != "SUCCEEDED" or
                not transition.get("provider_authorized") or
                not transition.get("stack_feedback_accepted") or
                transition.get("independent_approval_failures") or
                transition.get("independent_execution_failures")):
            failed.append(f"derived-seed route did not execute and independently audit TAKEOFF in {row['case_id']}")
    payload["qualification_failures"] = failed
    payload["qualification_passed"] = not failed
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps({
        "output": str(OUTPUT),
        "qualification_passed": payload["qualification_passed"],
        "qualification_failures": failed,
        "case_summaries": [{
            "case_id": row["case_id"],
            "status": row.get("status"),
            "crawl_v5": (row.get("crawl_candidate_v5") or {}).get("cost_v5"),
            "complete_flight_v5": (row.get("complete_flight_candidate_v5") or {}).get("cost_v5"),
            "selected_v5": (row.get("actual_global_route_v5") or {}).get("cost_v5"),
            "selected_movements": (row.get("actual_global_route_v5") or {}).get("movement_counts", {}),
            "executed_transition": (row.get("local_motion_control") or {}).get("executed_transition"),
        } for row in rows],
        "derived_seed_route_summaries": [{
            "case_id": row["case_id"],
            "status": row.get("status"),
            "crawl_v5": (row.get("crawl_candidate_v5") or {}).get("cost_v5"),
            "complete_flight_v5": (row.get("complete_flight_candidate_v5") or {}).get("cost_v5"),
            "selected_v5": (row.get("actual_global_route_v5") or {}).get("cost_v5"),
            "selected_movements": (row.get("actual_global_route_v5") or {}).get("movement_counts", {}),
        } for row in derived_rows],
    }, indent=2), flush=True)
    return 0 if not failed else 2


if __name__ == "__main__":
    raise SystemExit(main())
