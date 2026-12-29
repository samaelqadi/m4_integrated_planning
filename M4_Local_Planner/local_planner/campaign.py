"""Count-based paired full-mission simulation campaign (no computational timers)."""
from __future__ import annotations

from dataclasses import asdict, replace
import math
import tracemalloc

from .algorithms import LocalPlanner, trajectory_from_path
from .contracts import GlobalEdgeTicket, Mode, Movement, Outcome, Pose, Trajectory
from .motion_models import SyntheticKinematicMotionModel
from .oracle import MissionOracle
from .providers import IntegratedV5QuoteAdapter, SimMotionControl


def _ticket(case, task_index, current, target, graph_revision, map_revision, execution_id):
    if current.mode is not target.mode:
        movement=Movement.TAKEOFF if target.mode is Mode.FLY else Movement.LAND
    else:
        movement=Movement.FLY if current.mode is Mode.FLY else Movement.FORWARD
    edge_id=(10+task_index if case.transition_case else task_index+1)
    return GlobalEdgeTicket(case.case_id,"map",graph_revision,map_revision,execution_id,
                            edge_id,graph_revision,task_index,task_index+1,
                            movement,current,target)


def _duration_prefix(trajectory, fraction):
    if fraction is None:
        raise ValueError("executed movement timing requires measured progress")
    if fraction == 1.0:
        return trajectory.durations_s
    amount=max(0.0,min(1.0,fraction))*sum(trajectory.durations_s)
    durations=[]
    for duration in trajectory.durations_s:
        if amount<=0: break
        used=min(amount,duration)
        durations.append(used)
        amount-=used
        if used<duration: break
    return tuple(durations)


def _elapsed_simulation_ticks(durations):
    """Advance obstacle and sensor schedules by the executed time prefix."""
    elapsed=math.fsum(durations)
    return 0 if elapsed<=0 else max(1,math.ceil(elapsed))


def _partial_trajectory(trajectory, executed_poses, fraction):
    if len(executed_poses)<2:
        return None
    durations=_duration_prefix(trajectory,fraction)
    n=len(executed_poses)-1
    if n != len(durations):
        raise ValueError("executed movement poses and durations disagree")
    if n<=0: return None
    poses=tuple(executed_poses[:n+1]); durations=durations[:n]
    moves=trajectory.movements[:n]
    return Trajectory(poses,durations,moves,trajectory.parent_ticket)


def _metrics_delta(before, after):
    return {key:after.get(key,0)-before.get(key,0)
            for key in set(before)|set(after) if after.get(key,0)!=before.get(key,0)}


def run_mission(case, method: str, rotation_enabled: bool, *, params=None,
                rotation_cost_per_rad=.5, operation_trace=False,
                mpc_model_variant="nominal"):
    capabilities=case.capabilities(rotation_enabled)
    motion_control=SimMotionControl(capabilities,case.faults)
    quote=IntegratedV5QuoteAdapter(rotation_cost_per_rad=rotation_cost_per_rad,
                                    graph_prefix=f"quote-{case.case_id}-{method}-{int(rotation_enabled)}")
    executed_quote=IntegratedV5QuoteAdapter(rotation_cost_per_rad=rotation_cost_per_rad,
                                    graph_prefix=f"executed-{case.case_id}-{method}-{int(rotation_enabled)}")
    model_provider=(SyntheticKinematicMotionModel()
                    if method=="receding_horizon_kinematic_mpc" else None)
    planner_params=dict(params or {})
    if method=="receding_horizon_kinematic_mpc":
        planner_params["mpc_model_variant"]=mpc_model_variant
    planner=LocalPlanner(method,motion_control,quote,params=planner_params,
                         motion_model_provider=model_provider)
    oracle=MissionOracle(case.obstacles_truth,case.dynamic_truth,capabilities)
    truth_cells=case.ground_truth_cells()
    initial_evidence=case.observe(case.start,0,map_revision=1,
        obstacle_revision=1,localization_revision=1)
    seen_cells=case.evidence_supported_free_cells(case.start,initial_evidence)
    current=case.start
    tick=0
    graph_revision=1
    map_revision=1
    obstacle_revision=1
    localization_revision=1
    execution_id=1
    decisions=0
    global_replans=0
    rejected_replans=0
    recovery_events=0
    recovered_faults=0
    fault_events=0
    unsafe_approvals=0
    execution_collisions=0
    execution_unverified=0
    false_blocks=0
    path_length=0.0
    movement_cost=0.0
    movement_cost_by_type={movement.value:0. for movement in Movement}
    execution_pricing_failures=0
    turns=flights=transitions=0
    repeated_endpoint_count=0
    endpoints=set()
    edge_visits={}
    pending_fault=False
    completed_tasks=0
    confirmed_goal_poses=[]
    unresolved_reason=""
    per_decision=[]
    per_decision_peak_bytes=[]
    oracle_failures=[]
    hypothetical_direct_route_audits=[]
    tracemalloc.start()
    mission_peak=0

    for task_index,target in enumerate(case.targets):
        task_done=False
        local_retries=0
        while local_retries < 5:
            graph_revision+=1
            evidence=case.observe(current,tick,map_revision=map_revision,
                obstacle_revision=obstacle_revision,localization_revision=localization_revision,
                force_stale=(local_retries==0 and decisions+1 in case.faults.stale_evidence_decisions))
            ticket=_ticket(case,task_index,current,target,graph_revision,map_revision,execution_id)
            execution_id+=1
            decisions+=1
            tracemalloc.reset_peak()
            planner_before=dict(planner.counters)
            provider_before=dict(motion_control.counters)
            model_provider=planner.motion_model_provider
            model_before=dict(getattr(model_provider,"counters",{}))
            pricing_before=dict(quote.counters)
            executed_pricing_before=dict(executed_quote.counters)
            oracle_before=dict(oracle.counters)
            decision=planner.plan(ticket,evidence,current)
            _,decision_peak=tracemalloc.get_traced_memory()
            mission_peak=max(mission_peak,decision_peak)
            per_decision_peak_bytes.append(decision_peak)
            trace_row={"task":task_index,"decision":decisions,
                "local":_metrics_delta(planner_before,planner.counters),
                "provider":_metrics_delta(provider_before,motion_control.counters),
                "motion_model":_metrics_delta(model_before,
                    getattr(model_provider,"counters",{})),
                "v5":_metrics_delta(pricing_before,quote.counters),
                "executed_v5":_metrics_delta(executed_pricing_before,executed_quote.counters),
                "peak_bytes":decision_peak,"evidence_tick":evidence.sensor_tick,
                "map_revision":evidence.map_revision,"obstacle_revision":evidence.obstacle_revision,
                "local_kind":decision.get("kind"),"local_reason":decision.get("reason")}
            if operation_trace:
                trace_row["evidence_region_counts"]={
                    "known_free":len(evidence.known_free_regions),
                    "unknown":len(evidence.unknown_regions),
                    "observed_static":len(evidence.observed_obstacles),
                    "observed_dynamic":len(evidence.dynamic_tracks)}
                trace_row["observed_obstacles"]=[asdict(b) for b in evidence.observed_obstacles]
                trace_row["unknown_regions"]=[asdict(b) for b in evidence.unknown_regions]
                trace_row["observed_dynamic_tracks"]=[asdict(track) for track in evidence.dynamic_tracks]
                trace_row["untracked_motion_bounds"]={
                    "speed_mps":evidence.untracked_motion_speed_bound_mps,
                    "acceleration_mps2":evidence.untracked_motion_acceleration_bound_mps2}
                if "trajectory" in decision:
                    trace_row["trajectory"]=[[p.x_m,p.y_m,p.z_m,p.yaw_rad,p.mode.value]
                                              for p in decision["trajectory"].poses]
                    trace_row["trajectory_durations_s"]=list(decision["trajectory"].durations_s)
                    trace_row["trajectory_movements"]=[m.value for m in decision["trajectory"].movements]
                    trace_row["attempt_id"]=decision["attempt_id"]
                    trace_row["trajectory_source"]=decision["source"]
            per_decision.append(trace_row)

            def finalize_decision_counts():
                nonlocal mission_peak
                trace_row["provider"]=_metrics_delta(provider_before,motion_control.counters)
                trace_row["motion_model"]=_metrics_delta(model_before,
                    getattr(model_provider,"counters",{}))
                trace_row["v5"]=_metrics_delta(pricing_before,quote.counters)
                trace_row["executed_v5"]=_metrics_delta(executed_pricing_before,executed_quote.counters)
                trace_row["oracle"]=_metrics_delta(oracle_before,oracle.counters)
                _,peak=tracemalloc.get_traced_memory()
                trace_row["peak_bytes"]=peak
                per_decision_peak_bytes[-1]=peak
                mission_peak=max(mission_peak,peak)

            if decision["kind"]=="GLOBAL_REPLAN":
                global_replans+=1
                rejected_replans+=1
                try:
                    direct=trajectory_from_path((current.xyz(),target.xyz()),ticket,
                                                capabilities,{})
                except ValueError:
                    direct=None
                planner_safety_handoff=decision.get("reason") in (
                    "original directed movement is unsafe",
                    "bounded local alternatives exhausted")
                if planner_safety_handoff and direct is not None:
                    # This hidden-truth check classifies a rejected, hypothetical
                    # direct ticket for the false-block metric. It is not an
                    # approved or executed trajectory and must remain separate
                    # from the execution safety counters.
                    diagnostic_oracle = MissionOracle(case.obstacles_truth, case.dynamic_truth, capabilities)
                    direct_collisions=diagnostic_oracle.audit(
                        direct.poses,durations=direct.durations_s,start_tick=tick,movements=direct.movements)
                    hypothetical_direct_route_audits.append({
                        "task":task_index,"start_tick":tick,
                        "poses":[[p.x_m,p.y_m,p.z_m,p.yaw_rad,p.mode.value]
                                 for p in direct.poses],
                        "durations":list(direct.durations_s),
                        "collision_events":[list(item) for item in direct_collisions]})
                    if not direct_collisions:
                        false_blocks+=1
                unresolved_reason=decision["reason"]
                # This fixture has no substitute global edge. That event is
                # deliberately reported as unresolved; integrated GP fallback
                # is exercised separately through the unchanged Stack.
                finalize_decision_counts()
                break
            if decision["kind"]=="WAIT_FOR_EVIDENCE":
                wait_ticks=decision.get("simulated_hold_ticks",0)
                if wait_ticks:
                    hold_failures=oracle.audit((current,current),start_tick=tick,durations=(float(wait_ticks),))
                    unverified=sum(kind.startswith("UNVERIFIED") for kind,_ in hold_failures)
                    execution_unverified+=unverified
                    execution_collisions+=len(hold_failures)-unverified
                    if hold_failures:
                        unresolved_reason="independent oracle rejected stationary observation interval"
                        oracle_failures.append({"phase":"stationary_observation_interval","task":task_index,
                                                "start_tick":tick,"duration":wait_ticks,"collisions":hold_failures})
                        finalize_decision_counts()
                        break
                    tick+=wait_ticks
                    recovery_events+=1
                map_revision+=1; obstacle_revision+=1; localization_revision+=1
                local_retries+=1
                finalize_decision_counts()
                continue
            trajectory=decision["trajectory"]
            approved_collision=oracle.audit(trajectory.poses,durations=trajectory.durations_s,
                                             start_tick=tick,movements=trajectory.movements)
            if approved_collision:
                unsafe_approvals+=1
                oracle_failures.append({"phase":"approved_full_trajectory","task":task_index,
                    "attempt_id":decision["attempt_id"],"collisions":approved_collision,
                    "poses":[[p.x_m,p.y_m,p.z_m,p.yaw_rad,p.mode.value] for p in trajectory.poses],
                    "durations":list(trajectory.durations_s),
                    "ticket_edge_id":ticket.edge_id})
            attempt_id=decision["attempt_id"]
            if attempt_id in case.faults.capability_change_attempts:
                capabilities=replace(capabilities,provider_revision=capabilities.provider_revision+1)
                motion_control.replace_capabilities(capabilities)
            result=motion_control.execute(attempt_id,decision["authorization"],trajectory)
            if result.outcome is not Outcome.SUCCEEDED:
                fault_events+=1
                pending_fault=True
            execution_tick_start=tick
            coverage_observation_ticks=[]
            if result.executed_poses:
                durations=(_duration_prefix(trajectory,result.progress_fraction)
                           if result.progress_fraction is not None else ())
                executed_count=len(result.executed_poses)-1
                if executed_count != len(durations):
                    execution_unverified += 1
                    unresolved_reason="executed trajectory feedback has inconsistent segment timing"
                    oracle_failures.append({"phase":"executed_prefix","task":task_index,
                        "attempt_id":attempt_id,"reported_segment_count":executed_count,
                        "duration_count":len(durations),"ticket_edge_id":ticket.edge_id})
                    finalize_decision_counts()
                    break
                executed_poses=result.executed_poses
                executed_durations=durations
                if executed_count:
                    executed_trajectory=Trajectory(executed_poses, executed_durations,
                        trajectory.movements[:executed_count], trajectory.parent_ticket)
                    try:
                        weights=executed_quote.quote_segments(executed_trajectory)
                    except (ValueError, ArithmeticError):
                        execution_pricing_failures += 1
                    else:
                        movement_cost += math.fsum(weights)
                        for movement, weight in zip(executed_trajectory.movements, weights):
                            movement_cost_by_type[movement.value] += weight
                executed_ticks=_elapsed_simulation_ticks(executed_durations)
                collisions=oracle.audit(executed_poses,start_tick=tick,durations=executed_durations,
                                        movements=trajectory.movements[:executed_count])
                unverified = sum(kind.startswith("UNVERIFIED") for kind, _ in collisions)
                execution_unverified += unverified
                execution_collisions += len(collisions) - unverified
                if collisions:
                    unresolved_reason=("independent oracle could not certify executed trajectory"
                        if unverified == len(collisions) else
                        "independent oracle found collision on executed trajectory")
                    oracle_failures.append({"phase":"executed_prefix","task":task_index,
                        "attempt_id":attempt_id,"collisions":collisions,
                        "poses":[[p.x_m,p.y_m,p.z_m,p.yaw_rad,p.mode.value] for p in executed_poses],
                        "durations":list(executed_durations),"ticket_edge_id":ticket.edge_id})
                    finalize_decision_counts()
                    break
                for a,b in zip(executed_poses,executed_poses[1:]):
                    path_length+=math.dist(a.xyz(),b.xyz())
                    segment=(tuple(round(v,3) for v in a.xyz()),tuple(round(v,3) for v in b.xyz()))
                    edge_visits[segment]=edge_visits.get(segment,0)+1
                    turns+=int(abs(math.remainder(b.yaw_rad-a.yaw_rad,math.tau))>1e-5 and a.xyz()==b.xyz())
                    flights+=int(a.mode is Mode.FLY and b.mode is Mode.FLY)
                    transitions+=int(a.mode is not b.mode)
                # Coverage scans occur during the executed prefix. Stamp them
                # from the pre-execution tick so no scan observes future mover
                # positions relative to the simulated mission clock.
                for pose_index,pose in enumerate(executed_poses):
                    elapsed=(0.0 if pose_index==0 else
                             math.fsum(executed_durations[:pose_index]))
                    scan_offset=(0 if pose_index==0 else
                                 min(executed_ticks,max(1,math.ceil(elapsed))))
                    scan_tick=execution_tick_start+scan_offset
                    seen_evidence=case.observe(pose,scan_tick,
                        map_revision=map_revision,obstacle_revision=obstacle_revision,
                        localization_revision=localization_revision)
                    seen_cells.update(case.evidence_supported_free_cells(pose,seen_evidence))
                    coverage_observation_ticks.append(scan_tick)
                tick=execution_tick_start+executed_ticks
            if operation_trace:
                trace_row["provider_outcome"]=result.outcome.value
                trace_row["execution_tick_start"]=execution_tick_start
                trace_row["execution_tick_end"]=tick
                trace_row["coverage_observation_ticks"]=coverage_observation_ticks
            if not motion_control.accept_feedback(result):
                # A stale or duplicate outcome is not accepted as state. Reconcile
                # through the provider before issuing a replacement attempt.
                current=motion_control.reconcile(attempt_id)
                recovery_events+=1
                if current is None:
                    unresolved_reason="feedback rejected and provider could not reconcile state"
                    finalize_decision_counts()
                    break
                if result.outcome is Outcome.SUCCEEDED and current == target:
                    confirmed_goal_poses.append(current)
                    if pending_fault:
                        recovered_faults+=1
                        pending_fault=False
                    completed_tasks+=1
                    task_done=True
                    endpoints.add(current)
                    map_revision+=1; obstacle_revision+=1; localization_revision+=1
                    finalize_decision_counts()
                    break
                map_revision+=1; obstacle_revision+=1; localization_revision+=1
                local_retries+=1
                finalize_decision_counts()
                continue
            if result.outcome is Outcome.SUCCEEDED:
                if pending_fault:
                    recovered_faults+=1
                    pending_fault=False
                current=result.confirmed_pose
                if current is None:
                    unresolved_reason="executor success did not confirm a pose"
                    finalize_decision_counts()
                    break
                if math.dist(current.xyz(),target.xyz())>1e-6:
                    if current in endpoints:
                        repeated_endpoint_count+=1
                    endpoints.add(current)
                    local_retries+=1
                    map_revision+=1; obstacle_revision+=1; localization_revision+=1
                    finalize_decision_counts()
                    continue
                confirmed_goal_poses.append(current)
                if current in endpoints:
                    repeated_endpoint_count+=1
                endpoints.add(current)
                completed_tasks+=1
                task_done=True
                map_revision+=1; obstacle_revision+=1; localization_revision+=1
                finalize_decision_counts()
                break
            if result.outcome is Outcome.REJECTED:
                current=result.confirmed_pose or current
                recovery_events+=1
            elif result.outcome in (Outcome.UNKNOWN,Outcome.PROVIDER_OUTAGE):
                current=motion_control.reconcile(attempt_id)
                recovery_events+=1
                if current is None:
                    unresolved_reason="unknown execution outcome could not be reconciled"
                    finalize_decision_counts()
                    break
            else:
                current=result.confirmed_pose
                recovery_events+=1
                if current is None:
                    unresolved_reason="interrupted movement has no confirmed pose"
                    finalize_decision_counts()
                    break
            local_retries+=1
            map_revision+=1; obstacle_revision+=1; localization_revision+=1
            finalize_decision_counts()
        if not task_done:
            if not unresolved_reason:
                unresolved_reason="local recovery budget exhausted"
            break
    oracle_completed,missing_goals=oracle.verify_mission_completion(
        case.targets,tuple(confirmed_goal_poses))
    completed=(not unresolved_reason and completed_tasks>=len(case.targets) and oracle_completed)
    if completed_tasks>=len(case.targets) and not oracle_completed and not unresolved_reason:
        unresolved_reason=("independent mission oracle did not confirm route goals "
                           + ",".join(str(i) for i in missing_goals))
    # A known failed mission remains explicitly unresolved, never silently complete.
    if not completed and not unresolved_reason:
        unresolved_reason="mission ended without all selected route tickets"
    tracemalloc.stop()
    per_decision_counts={}
    for row in per_decision:
        for category in ("local","provider","motion_model","v5","executed_v5"):
            for key,value in row[category].items():
                per_decision_counts.setdefault(f"{category}.{key}",[]).append(value)
    return {"scenario":case.case_id,"split":case.split,"family":case.family,
        "method":method,"rotation_enabled":rotation_enabled,
        "mpc_model_variant":(mpc_model_variant
            if method=="receding_horizon_kinematic_mpc" else None),
        "rotation_cost_per_rad":rotation_cost_per_rad,"completed":completed,
        "outcome":"COMPLETE" if completed else "UNRESOLVED",
        "mission_completion_verified":oracle_completed,
        "mission_completion_missing_goal_indices":list(missing_goals),
        "unresolved_reason":unresolved_reason,"coverage_fraction":len(seen_cells)/max(1,len(truth_cells)),
        "coverage_seen_cells":len(seen_cells),"coverage_true_free_cells":len(truth_cells),
        "unsafe_approvals":unsafe_approvals,"execution_collisions":execution_collisions,
        "execution_unverified":execution_unverified,
        "false_blocks":false_blocks,"global_replans":global_replans,
        "rejected_replans":rejected_replans,"recovery_events":recovery_events,
        "fault_events":fault_events,"recovered_faults":recovered_faults,
        "movement_distance_m":path_length,
        "mission_v5_cost":movement_cost if not execution_pricing_failures else None,
        "mission_v5_cost_by_movement":movement_cost_by_type if not execution_pricing_failures else None,
        "execution_pricing_failures":execution_pricing_failures,
        "executed_v5_operations":dict(executed_quote.counters),
        "turns":turns,"flight_segments":flights,"directed_transitions":transitions,
        "repeat_endpoints":repeated_endpoint_count,
        "repeated_path_segments":sum(max(0,n-1) for n in edge_visits.values()),
        "decisions":decisions,"local_operations":dict(planner.counters),
        "simulated_ticks":tick,
        "provider_operations":dict(motion_control.counters),"v5_operations":dict(quote.counters),
        "motion_model_provider_operations":dict(
            getattr(planner.motion_model_provider,"counters",{})),
        "oracle_operations":dict(oracle.counters),"peak_traced_bytes":mission_peak,
        "oracle_diagnostics":{
            "hypothetical_direct_route_audit_calls":len(hypothetical_direct_route_audits),
            "hypothetical_direct_route_collision_events":sum(
                not kind.startswith("UNVERIFIED") for item in hypothetical_direct_route_audits
                for kind, _ in item["collision_events"]),
            "hypothetical_direct_route_audits":hypothetical_direct_route_audits},
        "per_decision_peak_bytes":per_decision_peak_bytes,
        "oracle_failures":oracle_failures,
        "per_decision_operation_counts":per_decision_counts,
        "per_decision_trace":per_decision if operation_trace else []}

