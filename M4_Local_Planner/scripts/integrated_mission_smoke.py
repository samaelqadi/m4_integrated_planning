"""Count-based smoke integration against unchanged Integrated Planning Stack.

Run in WSL with the source roots and the native Graph/GP bridge on PYTHONPATH.
This script uses the unchanged Integrated Stack and its censored map updates.
The Local Planner receives typed evidence built only from those observed grids;
the independent oracle keeps a separate hidden-truth world.
"""
from __future__ import annotations

from collections import deque
from itertools import count
from dataclasses import replace
import importlib
import json
import math
import os
from pathlib import Path
import resource
import tracemalloc
from types import SimpleNamespace

import numpy as np
from scipy.spatial import cKDTree

from integration.stack import Stack
_stack_module = importlib.import_module("integration.stack")
_integrated_root = Path(_stack_module.__file__).resolve().parent.parent
# The unchanged upstream Graph Generation maintainer calls perf_counter only
# to fill its optional timing dictionary. Local Planner experiments prohibit
# computational timers, so replace that instrumentation hook before any Stack
# update. This does not change graph decisions or upstream source files.
_graph_generation_timing = importlib.import_module(
    "m4_planning_core.incremental_multimodal")
_graph_generation_timing.perf_counter = lambda: 0.0
_previous_cwd = Path.cwd()
try:
    # The upstream hidden oracle loads its manifest relative to the source
    # checkout. Import it from that root without leaving the caller's process
    # in a changed working directory.
    os.chdir(_integrated_root)
    _hidden = importlib.import_module("hidden")
finally:
    os.chdir(_previous_cwd)
Sensor = _hidden.Sensor
SPEC = _hidden.SPEC
upstream_truth_audit = _hidden.audit
from m4_planning_core.mission1_environments import (AIR_RESOLUTION, GROUND_RESOLUTION,
    AirRoom, GroundRoom, environments)
from m4_planning_core.heading_reference import HeadingMotion
from m4_planning_core.graph import MovementType,NodeMode
from m4_planning_core.multimodal_heading import ground_pose
from m4_planning_core.heading_validation import HeadingGroundState
from m4_planning_core.flight_reference import FlightReference

from local_planner.algorithms import LocalPlanner
from local_planner.algorithms import trajectory_from_path
from local_planner.campaign import _duration_prefix, _elapsed_simulation_ticks
from local_planner.contracts import (Box,Capabilities,Mode,Movement,Outcome,
                                     Pose,Trajectory)
from local_planner.geometry import trajectory_evidence_safe
from local_planner.motion_models import SyntheticKinematicMotionModel
from local_planner.oracle import MissionOracle
from local_planner.providers import FaultPlan,IntegratedV5QuoteAdapter,SimMotionControl
from local_planner.stack_adapter import StackLocalPlannerAdapter, classify_execution_feedback
from local_planner.map_evidence import MapEvidenceAdapter
from local_planner.scenarios import rng_for


def _mode(text):
    value=str(getattr(text,"value",text)).upper()
    return Mode.WALK if value in ("WALK","CRAWL") else Mode.FLY


def _capabilities(ticket, *, stop=True, rotate=True):
    modes={ticket.source.mode,ticket.target.mode}
    movements={Movement.FORWARD,Movement.FLY,Movement.TAKEOFF,Movement.LAND}
    if rotate:
        movements.add(Movement.ROTATE)
    transitions=frozenset({ticket.edge_id}) if ticket.movement in (
        Movement.TAKEOFF,Movement.LAND) else frozenset()
    return Capabilities(provider_revision=1,modes=frozenset(modes),
        movement_types=frozenset(movements),
        max_speed_mps=tuple((m,1.5) for m in modes),
        max_acceleration_mps2=tuple((m,1.5) for m in modes),
        max_yaw_rate_radps=tuple((m,1.2) for m in modes),
        max_slope_rad=tuple((m,.6) for m in modes),
        footprint_radius_m=tuple((m,.08) for m in modes),can_stop=stop,
        can_rotate=rotate,can_hover=False,can_reverse=False,
        modified_trajectory_authorized=True,
        authorized_transition_edge_ids=transitions)


def _stack_capabilities(revision,*,rotation_enabled,flight_authorized,can_stop,
                        can_hover,provider_revision,robot_geometry=None):
    modes={Mode.WALK}
    movements={Movement.FORWARD}
    if rotation_enabled:
        movements.add(Movement.ROTATE)
    transitions=set()
    if flight_authorized:
        modes.add(Mode.FLY)
        movements.update((Movement.FLY,Movement.TAKEOFF,Movement.LAND))
        for edge_id,(_,_,motion) in revision.edges.items():
            name=str(getattr(motion.movement,"value",motion.movement)).upper()
            if name in ("TAKEOFF","LAND"):
                transitions.add(edge_id)
    return Capabilities(provider_revision=provider_revision,modes=frozenset(modes),
        movement_types=frozenset(movements),
        max_speed_mps=tuple((m,1.5 if m is Mode.WALK else 1.0) for m in modes),
        max_acceleration_mps2=tuple((m,1.5 if m is Mode.WALK else 1.0) for m in modes),
        max_yaw_rate_radps=tuple((m,1.2) for m in modes),
        max_slope_rad=tuple((m,.6 if m is Mode.WALK else math.pi/2) for m in modes),
        footprint_radius_m=tuple((m,.15 if m is Mode.WALK else .20) for m in modes),
        can_stop=can_stop,can_rotate=rotation_enabled,can_hover=can_hover,
        can_reverse=False,modified_trajectory_authorized=True,
        authorized_transition_edge_ids=frozenset(transitions),robot_geometry=robot_geometry)


def _truth_world(env, ground_pitch=GROUND_RESOLUTION):
    """Independent oracle world; never passed to Stack or Local Planner."""
    ground=GroundRoom(env.name,env.ground_truth,ground_pitch,env.config.walk,()).to_world()
    air=(AirRoom(env.name,env.air_truth,env.config.fly_clearance_m,()).to_world(AIR_RESOLUTION).airspace
         if env.air_truth else None)
    return replace(ground,airspace=air,
                   frame_id=air.geometry.frame_id if air else ground.frame_id)


def _audit_local_trajectory(env,oracle_world,flight_reference,trajectory,*,
                            approved_trajectory=None):
    """Audit every swept segment; partial transitions must be exact prefixes."""
    failures=[]
    for index,(a,b,movement) in enumerate(zip(trajectory.poses,trajectory.poses[1:],
                                               trajectory.movements)):
        if movement in (Movement.TAKEOFF,Movement.LAND) and approved_trajectory is not None:
            if index>=approved_trajectory.segment_count or \
                    approved_trajectory.movements[index] is not movement:
                failures.append({"segment":index,"movement":movement.value,
                                 "reason":"partial transition does not match approved directed edge"})
                continue
            full_a=approved_trajectory.poses[index]
            full_b=approved_trajectory.poses[index+1]
            if a!=full_a:
                failures.append({"segment":index,"movement":movement.value,
                                 "reason":"executed transition prefix has a different source pose"})
                continue
            delta=tuple(y-x for x,y in zip(full_a.xyz(),full_b.xyz()))
            denom=sum(v*v for v in delta)
            fraction=(0.0 if denom==0 else sum((x-y)*v for x,y,v in
                zip(b.xyz(),full_a.xyz(),delta))/denom)
            projected=tuple(x+fraction*v for x,v in zip(full_a.xyz(),delta))
            yaw=full_a.yaw_rad+math.remainder(full_b.yaw_rad-full_a.yaw_rad,math.tau)*fraction
            if (not 0.0<=fraction<=1.0 or math.dist(projected,b.xyz())>1e-6 or
                    abs(math.remainder(yaw-b.yaw_rad,math.tau))>1e-6 or
                    (b.mode not in (full_a.mode,full_b.mode))):
                failures.append({"segment":index,"movement":movement.value,
                                 "reason":"executed transition is not a directed prefix"})
                continue
            # The upstream transition oracle requires the grounded endpoint.
            # Revalidate that whole approved transition and bind the executed
            # stopped pose to its monotone prefix so a partial LAND is not
            # incorrectly tested as if it had already landed.
            full=SimpleNamespace(poses=(full_a,full_b),movements=(movement,))
            failures.extend(_audit_local_trajectory(env,oracle_world,flight_reference,full))
            continue
        if movement is Movement.FORWARD:
            kind=HeadingMotion.FORWARD
        elif movement is Movement.ROTATE:
            # HeadingGroundState is a WALK oracle. A FLY yaw change keeps the
            # same swept sphere, so validate it with the independent flight
            # clearance oracle instead.
            kind=(HeadingMotion.ROTATE if a.mode is Mode.WALK else MovementType.FLY)
        elif movement is Movement.FLY:
            kind=MovementType.FLY
        elif movement is Movement.TAKEOFF:
            kind=MovementType.TAKEOFF
        elif movement is Movement.LAND:
            kind=MovementType.LAND
        else:
            failures.append({"segment":index,"movement":movement.value,
                             "reason":"unsupported movement type in oracle adapter"})
            continue
        # Upstream HeadingGroundState expects the four WALK pose fields; mode
        # is carried by the directed movement type, not by that tuple.
        source=(a.x_m,a.y_m,a.z_m,a.yaw_rad)
        target=(b.x_m,b.y_m,b.z_m,b.yaw_rad)
        motion=SimpleNamespace(source=source,target=target,
            length_m=math.dist(source[:3],target[:3]),
            horizontal_length_m=math.dist(source[:2],target[:2]),
            delta_z_m=target[2]-source[2],movement=kind,
            turn_rad=math.remainder(target[3]-source[3],math.tau))
        try:
            upstream_truth_audit(env,oracle_world,flight_reference,motion)
        except Exception as exc:
            failures.append({"segment":index,"movement":movement.value,
                             "reason":f"{type(exc).__name__}: {exc}"})
    return failures


def _map_evidence(map_adapter,world,ticket,env,state_seq, *, localization_limit_m=.12):
    loc_rng=rng_for("integrated",env.seed,env.name,f"localization_{state_seq}")
    sigma=tuple(loc_rng.uniform(.005,localization_limit_m) for _ in range(3))
    def one(mode,label):
        return map_adapter.build(world,ticket,sensor_tick=state_seq,
            localization_sigma_m=sigma,
            detection_rng=rng_for("integrated",env.seed,env.name,
                                  f"{label}_detection_{state_seq}"),
            false_positive_rng=rng_for("integrated",env.seed,env.name,
                                       f"{label}_false_positive_{state_seq}"),
            mode_override=mode)
    if ticket.movement in (Movement.TAKEOFF,Movement.LAND):
        ground=one(Mode.WALK,"ground")
        flight=one(Mode.FLY,"flight")
        return replace(ground,
            known_free_regions=ground.known_free_regions+flight.known_free_regions,
            observed_obstacles=ground.observed_obstacles+flight.observed_obstacles,
            unknown_regions=ground.unknown_regions+flight.unknown_regions)
    return one(ticket.source.mode,ticket.source.mode.value.lower())


def _delta(before,after):
    return {key:after.get(key,0)-before.get(key,0)
            for key in set(before)|set(after)
            if after.get(key,0)!=before.get(key,0)}


def _add_counts(target,source):
    for key,value in source.items():
        if isinstance(value,(int,float)):
            target[key]=target.get(key,0)+value


def _audit_body_truth(env, caps, dynamic_truth, trajectory, start_tick, counters):
    """Use the analytic fixture obstacles, separate from the planner's grids."""
    failures = []
    tick = start_tick
    for index, (a, b, movement, duration) in enumerate(zip(
            trajectory.poses, trajectory.poses[1:], trajectory.movements, trajectory.durations_s)):
        if a.mode is Mode.WALK and movement in (Movement.FORWARD, Movement.ROTATE):
            # The analytic ground fixtures define projected obstacles. The
            # existing upstream oracle separately validates floor support.
            bound = caps.robot_geometry.rolling
            low = min(a.z_m, b.z_m) + bound.low_m[2]
            high = max(a.z_m, b.z_m) + bound.high_m[2]
            obstacles = tuple(Box((*region.box.lower, low), (*region.box.upper, high), region.name)
                              for region in env.ground_truth.obstacles)
        elif env.air_truth is not None:
            obstacles = tuple(Box(region.box.lower, region.box.upper, region.name)
                              for region in env.air_truth.obstacles)
        else:
            failures.append({"segment": index, "movement": movement.value,
                             "reason": "UNVERIFIED_AIR_TRUTH"})
            tick += duration
            continue
        oracle = MissionOracle(obstacles, dynamic_truth, caps)
        for kind, name in oracle.audit((a, b), start_tick=tick, durations=(duration,), movements=(movement,)):
            failures.append({"segment": index, "movement": movement.value, "reason": kind, "obstacle": name})
        _add_counts(counters, oracle.counters)
        tick += duration
    return failures


def _remaining_ground_observation_witness(stack, env, oracle_world, floor, caps,
                                          panoramic, *, state_budget=256, sensor_offset_m=0.):
    """Independently seek one missed cell visible from a safely reachable graph pose."""
    anchor=stack.confirmed_node_id
    if anchor is None:
        return {"status":"NO_CONFIRMED_ANCHOR"}
    missing=(floor.grid==0)&~floor.mask
    if not bool(missing.any()):
        return {"status":"NO_MISSING_FREE_CELL"}
    adjacency={}
    for edge_id,(source,target,motion) in stack.revision.edges.items():
        if edge_id in stack._allowed and _mode(motion.target[4]) is Mode.WALK:
            adjacency.setdefault(source,[]).append((edge_id,target,motion))
    parents={anchor:None}
    pending=deque([anchor])
    counters={}
    states_checked=0
    while pending and states_checked<state_budget:
        node=pending.popleft()
        states_checked+=1
        pose=stack.revision.states[node]
        probe=Sensor(floor.grid,floor.pitch)
        if panoramic:
            for mount in _sensor_mounts(pose,sensor_offset_m):
                _panoramic_scan(probe,mount)
        else:
            probe.scan(pose)
        cells=(probe.mask&missing).nonzero()
        if len(cells[0]):
            route=[]
            cursor=node
            while parents[cursor] is not None:
                cursor,edge_id=parents[cursor]
                route.append(edge_id)
            return {"status":"REACHABLE_OBSERVATION_WITNESS","states_checked":states_checked,
                "candidate_node_id":node,"pose":[*pose[:4],str(pose[4])],
                "newly_visible_free_cells":len(cells[0]),"route_edge_ids":route[::-1],
                "body_oracle_operations":counters}
        for edge_id,target,motion in adjacency.get(node,()):
            if target in parents:
                continue
            movement=Movement(str(getattr(motion.movement,"value",motion.movement)).upper())
            a,b=(Pose(*value[:4],Mode.WALK) for value in (motion.source,motion.target))
            trajectory=SimpleNamespace(poses=(a,b),movements=(movement,),durations_s=(1.,))
            if (_audit_local_trajectory(env,oracle_world,None,trajectory)
                    or _audit_body_truth(env,caps,(),trajectory,0,counters)):
                continue
            parents[target]=(node,edge_id)
            pending.append(target)
    return {"status":"STATE_BUDGET" if pending else "NO_WITNESS_ON_CURRENT_GRAPH",
            "states_checked":states_checked,"body_oracle_operations":counters}


def _traversed_observation_poses(poses, spatial_step_m):
    """Fixture observations inside audited same-mode segments, excluding the final pose."""
    for index, (start, end) in enumerate(zip(poses, poses[1:])):
        if start.mode is not end.mode:
            continue
        turn = math.remainder(end.yaw_rad - start.yaw_rad, 2 * math.pi)
        count = max(1, math.ceil(math.dist(start.xyz(), end.xyz()) / spatial_step_m),
                    math.ceil(abs(turn) / (math.pi / 12)))
        mode = NodeMode.WALK if start.mode is Mode.WALK else NodeMode.FLY
        for interior in range(1, count):
            fraction = interior / count
            xyz = tuple(a + (b - a) * fraction for a, b in zip(start.xyz(), end.xyz()))
            yield (*xyz, start.yaw_rad + turn * fraction, mode)
        if index < len(poses) - 2:
            yield (*end.xyz(), end.yaw_rad, mode)


def _observed_world_snapshot(truth, floor, sky):
    elevations = truth.elevation_m
    if elevations is not None:
        elevations = elevations.copy()
        elevations[~floor.mask] = math.nan
    return replace(truth, occupancy=floor.observed(), elevation_m=elevations,
                   airspace=replace(truth.airspace, occupancy=sky.observed()) if sky else None)


def _sensor_mounts(pose, offset_m):
    yield pose
    if offset_m:
        for x, y in ((offset_m, 0.), (-offset_m, 0.), (0., offset_m), (0., -offset_m)):
            yield pose[0]+x, pose[1]+y, *pose[2:]


def _panoramic_scan(sensor, pose):
    sensor.scan(pose)
    sensor.scan((*pose[:3], pose[3] + math.pi, pose[4]))


def _observed_mapping_viewpoints(states, observed_ground, pitch, visited, sensor_offset_m=0., *, excluded=None):
    """Mapping fixture nominates views of opaque unknown cell boundaries."""
    from scripts.rescue_relevance import relevant_unknown
    unknown = np.flatnonzero(relevant_unknown(observed_ground, excluded).ravel())
    if not unknown.size:
        return set()
    cols = observed_ground.shape[1]
    points = (np.column_stack((unknown%cols,unknown//cols))+.5)*pitch
    tree = cKDTree(points)
    radius = SPEC["range_m"]
    steps = math.ceil(2*radius/pitch)
    fractions = (np.arange(1,steps)/steps)[None,:,None]
    cells = observed_ground.ravel()
    positions = {}
    for i, pose in states.items():
        if pose[4] == NodeMode.WALK and pose[:2] not in visited:
            positions.setdefault(pose[:2], []).append((i, pose))
    targets = set()
    for poses in positions.values():
        pose = poses[0][1]
        for mount in _sensor_mounts(pose,sensor_offset_m):
            origin = np.asarray(mount[:2])
            nearby = np.asarray(tree.query_ball_point(origin, radius+1e-12),dtype=int)
            delta = points[nearby]-origin
            in_range = np.einsum("ij,ij->i",delta,delta)<=radius**2
            if not in_range.any():
                continue
            # Match the panoramic sensor's half-cell ray sampling. Unknown
            # endpoints are visible when all earlier ray cells are known free.
            ray = ((origin+delta[in_range,None,:]*fractions)/pitch).astype(int)
            idx = ray[:,:,1]*cols+ray[:,:,0]
            endpoints = unknown[nearby[in_range],None]
            if np.all((idx==endpoints) | (cells[idx]==0),axis=1).any():
                targets.update(i for i, _ in poses)
                break
    return targets


def run_full_mission(family="open_room",method="deterministic_trajectory_sampling",
                     *,rotation_enabled=True,rotation_cost_per_rad=.5,max_decisions=None,
                     force_first_fallback=False,environment_name=None,
                     flight_authorized=False,can_stop=False,can_hover=False,
                     faults: FaultPlan | None=None,
                     transition_interruption: Outcome | None=None,
                     robot_geometry=None, dynamic_truth=(), dynamic_observer=None,
                     panoramic_observation=False, dynamic_observation_ticks=(),
                     aligned_ground_graph=False, planner_params=None, launch_xy=None,
                     probe_remaining_observation=False, scan_traversed_path=False,
                     localization_limit_m=.12, mapping_viewpoints=False,
                     graph_profile="I", graph_profile_file=None, sensor_offset_m=0.,
                     ground_resolution_m=GROUND_RESOLUTION, resume_record=None,
                     measure_python_peak=True, environment=None, mixed_observer=None,
                     rescue_exclusion_provider=None, rescue_oracle_exclusions=None,
                     edge_observation_targets=False, roadmap_recovery=False, mapping_refinement_factor=1):
    if max_decisions is not None and (type(max_decisions) is not int or max_decisions < 0):
        raise ValueError("diagnostic decision limit must be a nonnegative integer or None")
    if (type(mapping_refinement_factor) is not int or mapping_refinement_factor<1 or
            (mapping_refinement_factor!=1 and (flight_authorized or mixed_observer is not None or rescue_exclusion_provider is not None or not mapping_viewpoints))):
        raise ValueError("equivalent raster refinement requires a ground Mapping stream")
    if edge_observation_targets and (not mapping_viewpoints or not scan_traversed_path or flight_authorized):
        raise ValueError("edge observation targets require a ground mapping stream and traversed path observations")
    if (rescue_exclusion_provider is None) != (rescue_oracle_exclusions is None):
        raise ValueError("rescue exclusions require a Mapping provider and independent oracle reference")
    if rescue_exclusion_provider is not None and not (mapping_viewpoints or mixed_observer is not None):
        raise ValueError("rescue exclusions require the external Mapping viewpoint interface")
    if can_hover and not flight_authorized:
        raise ValueError("hover capability requires an explicitly flight-authorized fixture")
    if not math.isfinite(localization_limit_m) or localization_limit_m < .005:
        raise ValueError("localization fixture must bound its uncertainty above 5 mm")
    if mapping_viewpoints and (not panoramic_observation or flight_authorized):
        raise ValueError("the mapping viewpoint fixture is for panoramic WALK scenes")
    if not math.isfinite(sensor_offset_m) or sensor_offset_m < 0 or (
            sensor_offset_m and (not mapping_viewpoints or robot_geometry is None or sensor_offset_m >
                                 min(*robot_geometry.rolling.high_m[:2],
                                     *(-value for value in robot_geometry.rolling.low_m[:2])))):
        raise ValueError("an offset observation fixture needs mounts inside the rolling body")
    if measure_python_peak:
        tracemalloc.start()
    selected_name=environment_name or family+"_development"
    env=environment if environment is not None else next(
        e for e in environments(splits=("development",)) if e.name==selected_name)
    if aligned_ground_graph:
        if robot_geometry is None or flight_authorized:
            raise ValueError("aligned ground graph fixture needs drawing geometry and ground-only authorization")
        # Compare the original Stack config with a caller-supplied conservative
        # support footprint that covers every yaw plus the fixture's XY pose
        # uncertainty and obstacle measurement margin. No upstream source is edited.
        footprint = robot_geometry.rolling.horizontal_radius_m + math.sqrt(2) * localization_limit_m + .025
        walk = replace(env.config.walk, footprint_radius_m=footprint)
        def compatible_unused_transition(limits):
            return replace(limits, contact_radius_m=max(footprint, limits.contact_radius_m),
                           support_radius_m=max(footprint, limits.support_radius_m))
        env=replace(env, config=replace(env.config, walk=walk,
            takeoff=compatible_unused_transition(env.config.takeoff),
            land=compatible_unused_transition(env.config.land)))
    if ground_resolution_m != GROUND_RESOLUTION and (
            not math.isfinite(ground_resolution_m) or ground_resolution_m <= 0 or
            env.air_truth or env.relief.slope_x or env.relief.patches or env.ground_hidden):
        raise ValueError("alternate ground pitch requires a flat static WALK layout")
    oracle_world=_truth_world(env,ground_resolution_m)
    truth=env.observed_world() if ground_resolution_m==GROUND_RESOLUTION else oracle_world
    floor=Sensor(truth.occupancy,truth.geometry.resolution_m)
    sky=Sensor(truth.airspace.occupancy,truth.airspace.geometry.resolution_m) if truth.airspace else None
    sensors=[floor]+([sky] if sky else [])
    visited_views=set()
    def scan(pose):
        if mixed_observer is not None:
            mixed_observer.scan(floor,sky,pose)
            return
        if mapping_viewpoints:
            visited_views.add(pose[:2])
        for sensor in sensors:
            if panoramic_observation:
                for mount in _sensor_mounts(pose,sensor_offset_m):
                    _panoramic_scan(sensor,mount)
            else:
                sensor.scan(pose)

    y=truth.geometry.rows*truth.geometry.resolution_m/2
    launch_x, launch_y = launch_xy if launch_xy is not None else (.625, y)
    current=ground_pose(HeadingGroundState(launch_x,launch_y,env.relief.height(launch_x,launch_y),0.))
    scan(current)
    prefix_moves=0
    if resume_record is not None:
        compatible={"family":family,"rotation_enabled":rotation_enabled,
            "aligned_ground_graph_fixture":aligned_ground_graph,"ground_resolution_m":ground_resolution_m,
            "localization_limit_m":localization_limit_m,"sensor_offset_m":sensor_offset_m,
            "launch_xy_m":[launch_x,launch_y],"panoramic_observation_fixture":panoramic_observation,
            "scan_traversed_path_fixture":scan_traversed_path}
        if (not mapping_viewpoints or not rotation_enabled or
                any(resume_record.get(key)!=value for key,value in compatible.items()) or
                any(resume_record.get(key) for key in ("unsafe_approvals","execution_collisions",
                                                       "execution_unverified","global_replans",
                                                       "reused_verified_prefix_moves"))):
            raise ValueError("resume requires a verified static prefix with matching simulation inputs")
        for step in resume_record["steps"]:
            if (step["local_kind"]!="EXECUTE" or step["executed_oracle_segments"]!=1 or
                    tuple(step["ticket_source"][:4])!=current[:4] or
                    step["ticket_source"][4]!="WALK" or step["ticket_target"][4]!="WALK"):
                raise ValueError("resume fixture requires continuous confirmed WALK movements")
            current=(*step["ticket_target"][:4],NodeMode.WALK)
            scan(current)
            prefix_moves+=1
        if int(floor.mask.sum())!=resume_record["observation_publications"][-1]["observed_ground_cells"]:
            raise ValueError("reconstructed observed map disagrees with the prefix")
    exclusion_grids=[floor.grid]
    if (flight_authorized or mixed_observer is not None) and sky is not None:
        exclusion_grids.append(sky.grid)
    latest_exclusions=tuple(np.zeros(g.shape,dtype=bool) for g in exclusion_grids)
    oracle_exclusions=()
    if rescue_oracle_exclusions is not None:
        oracle_exclusions=tuple(np.asarray(mask) for mask in rescue_oracle_exclusions)
        if len(oracle_exclusions)!=len(exclusion_grids) or any(
                mask.dtype!=np.bool_ or mask.shape!=grid.shape
                for mask,grid in zip(oracle_exclusions,exclusion_grids)):
            raise ValueError("independent rescue exclusion reference must match the map layers")

    def observed_snapshot():
        nonlocal latest_exclusions
        observed=_observed_world_snapshot(truth,floor,sky)
        if rescue_exclusion_provider is not None:
            provided=tuple(np.asarray(mask) for mask in rescue_exclusion_provider(observed))
            if len(provided)!=len(exclusion_grids) or any(
                    mask.dtype!=np.bool_ or mask.shape!=grid.shape or np.any(mask & ~reference)
                    for mask,grid,reference in zip(provided,exclusion_grids,oracle_exclusions)):
                raise ValueError("Mapping rescue exclusion failed independent certification")
            latest_exclusions=tuple(mask.copy() for mask in provided)
            if mixed_observer is not None:
                mixed_observer.rescue_exclusions=latest_exclusions
        if mapping_refinement_factor>1:
            # Equivalent observed geometry. Subdivide each already classified
            # cell into identical children; unknown cells remain unknown.
            n=mapping_refinement_factor
            grid=observed.geometry
            observed=replace(observed,geometry=replace(grid,rows=grid.rows*n,cols=grid.cols*n,
                resolution_m=grid.resolution_m/n),occupancy=np.repeat(np.repeat(observed.occupancy,n,axis=0),n,axis=1),
                elevation_m=np.repeat(np.repeat(observed.elevation_m,n,axis=0),n,axis=1))
        return mixed_observer.publish(observed) if mixed_observer is not None else observed
    world=observed_snapshot()
    def authorize_air(revision,weights):
        if not flight_authorized:
            return frozenset()
        if mixed_observer is not None:
            return mixed_observer.air_permissions(world,revision,weights,current)
        return frozenset(edge_id for edge_id,(_,_,motion) in revision.edges.items()
            if str(getattr(motion.movement,"value",motion.movement)).upper()
               in ("FLY","TAKEOFF","LAND"))
    stack_ref={}
    graph_seed=SPEC["seed"]
    graph_id="fresh-local-planner-smoke" if resume_record is None else "fresh-local-planner-smoke-resume"
    required_free_masks=[floor.grid==0]
    if (flight_authorized or mixed_observer is not None) and sky is not None:
        required_free_masks.append(sky.grid==0)
    def completion_evidence(candidate_graph_id,graph_version,observed_map_revision):
        active=stack_ref.get("stack")
        if (active is None or candidate_graph_id!=graph_id or
                graph_version!=active.revision.number or
                observed_map_revision!=active.revision.map_revision):
            return False
        observations=[floor.mask]
        if (flight_authorized or mixed_observer is not None) and sky is not None:
            observations.append(sky.mask)
        return (mixed_observer is None or current[4]==NodeMode.WALK) and all(
            bool(mask[free & ~excluded].all()) for mask,free,excluded in
            zip(observations,required_free_masks,latest_exclusions))
    external_targets=mapping_viewpoints or mixed_observer is not None
    def make_stack():
        return Stack(graph_id,truth.frame_id or "test",env.config,
            authorize_air,profile=graph_profile,profile_file=graph_profile_file,
            sensor_range=None if external_targets else SPEC["range_m"],
            near_range=0. if external_targets else SPEC["range_m"] if panoramic_observation else SPEC["near_m"],
            seed=graph_seed,rotation_enabled=rotation_enabled,
            rotation_cost_per_rad=rotation_cost_per_rad,completion_evidence=completion_evidence)
    stack=make_stack()
    stack_ref["stack"]=stack
    published=1
    priced,hits=stack.observe(world,published,0,confirmed_pose=current)
    publications=[]
    def record_publication(revision):
        row={"map_revision":revision,
                             "graph_revision":stack.revision.number,
                             "observed_ground_cells":int(floor.mask.sum()),
                             "unknown_ground_cells":int(floor.mask.size-floor.mask.sum()),
                             "observed_air_cells":int(sky.mask.sum()) if sky else None,
                             "unknown_air_cells":int(sky.mask.size-sky.mask.sum()) if sky else None,
                             "graph_nodes":len(stack.revision.states),
                             "graph_edges":len(stack.revision.edges)}
        if mixed_observer is not None:
            row["graph_id"]=stack.id
            row["origin_padding_cells"]=mixed_observer.origin_padding_cells
            available = {kind.value:0 for kind in (Movement.TAKEOFF,Movement.FLY,Movement.LAND)}
            allowed = dict(available)
            for i,(_,_,motion) in stack.revision.edges.items():
                kind=motion.movement.value
                if kind in available:
                    available[kind]+=1
                    allowed[kind]+=int(i in stack._allowed)
            row.update({"available_air_edges":available,"allowed_air_edges":allowed})
        publications.append(row)
    record_publication(published)
    graphgen_counts={}
    _add_counts(graphgen_counts,stack.generator._engine._last.work)
    start_node=next((node for node,pose in stack.revision.states.items() if pose==current),None)
    if start_node is None:
        mission_peak_traced_bytes=None
        if measure_python_peak:
            _, mission_peak_traced_bytes = tracemalloc.get_traced_memory()
            tracemalloc.stop()
        return {"outcome":"UNRESOLVED","reason":"Graph Generation produced no initial anchor node",
                "moves":0,"priced_edges":priced,"cache_hits":hits,
                "observation_publications":publications,
                "mission_peak_traced_bytes":mission_peak_traced_bytes,
                "launch_pose":[*current[:4],str(current[4])]}
    assert stack.feedback(stack.id,stack.revision.number,1,1,start_node)
    confirmed_pose=Pose(*current[:4],_mode(current[4]))
    caps=_stack_capabilities(stack.revision,rotation_enabled=rotation_enabled,
        flight_authorized=flight_authorized,can_stop=can_stop,can_hover=can_hover,
        provider_revision=1,robot_geometry=robot_geometry)
    provider=SimMotionControl(caps,faults or FaultPlan())
    quote_provider=IntegratedV5QuoteAdapter(rotation_cost_per_rad=rotation_cost_per_rad,
                                           graph_prefix=f"actual-stack-{method}")
    executed_quote=IntegratedV5QuoteAdapter(rotation_cost_per_rad=rotation_cost_per_rad,
                                           graph_prefix=f"executed-stack-{method}")
    planner=(LocalPlanner.for_m4(provider,quote_provider)
             if method=="motion_primitive_search" and planner_params==LocalPlanner.M4_PARAMETERS
             else LocalPlanner(method,provider,quote_provider,
                  motion_model_provider=SyntheticKinematicMotionModel(),params=planner_params))
    adapter=StackLocalPlannerAdapter(planner)
    # This integration fixture shares the actual censored Sensor map with
    # Graph Generation; additional false positives/dropouts are compared in
    # the independent randomized Local Planner campaign.
    map_evidence_adapter=MapEvidenceAdapter(obstacle_detection_probability=1.0,
                                             false_positive_probability=0.0)
    adapter.feedback_sequence=1
    steps=[]; map_revision=published; stamp=1; state_seq=1
    approved_oracle_segments=0; executed_oracle_segments=0
    unsafe_approvals=0; execution_collisions=0
    execution_unverified=0
    dispatches=[]
    dispatched_commands=set()
    unauthorized_dispatches=0
    duplicate_dispatches=0
    execution_pricing_failures=0
    executed_cost_by_movement={movement.value:0. for movement in Movement}
    body_oracle_operations={}
    simulation_tick=0
    observation_ticks=iter(sorted(set(dynamic_observation_ticks)))
    next_observation=next(observation_ticks,None)
    dynamic_refreshes=0
    traversed_observation_count=0
    global_replans=0; wait_graph_recoveries=0
    deferred_local_fallbacks=0; deferred_safety_refusals=0
    local_exclusion_refreshes=0; local_exclusions_cleared=0
    bridge_metrics=[]
    prior_bridge_counts={}
    alignment_retries=0
    outcome="UNRESOLVED"; reason="count budget exhausted" if max_decisions is not None else "no terminal status"; global_terminal_status="UNRESOLVED"
    total_priced,total_hits=priced,hits
    mission_peak_traced_bytes=0
    waiting_handoff=None
    ticket_observation_waits=0
    mapping_target_revision=0
    edge_view=None
    edge_view_seen=0
    attempted_edge_views=set()
    edge_view_selections=[]
    roadmap_attempts={}
    roadmap_recoveries=[]
    decision_indices = count() if max_decisions is None else range(max_decisions)
    for decision_index in decision_indices:
        if measure_python_peak:
            _, interval_peak = tracemalloc.get_traced_memory()
            mission_peak_traced_bytes = max(mission_peak_traced_bytes, interval_peak)
            tracemalloc.reset_peak()
        bridge_before=stack._bridge.metrics()
        local_before=dict(planner.counters); provider_before=dict(provider.counters)
        graphgen_before=dict(graphgen_counts)
        map_evidence_before=dict(map_evidence_adapter.counters)
        stack_v5_delta={"priced_edges":0,"cache_hits":0}
        evidence_holder=[]
        def build_evidence(ticket):
            evidence=_map_evidence(map_evidence_adapter,world,ticket,env,state_seq,
                                   localization_limit_m=localization_limit_m)
            if robot_geometry is not None:
                tracks = tuple(dynamic_observer(confirmed_pose, simulation_tick)) if dynamic_observer else ()
                evidence = replace(evidence, sensor_tick=simulation_tick, dynamic_tracks=tracks,
                                   obstacle_revision=evidence.obstacle_revision+dynamic_refreshes)
            if force_first_fallback and not steps:
                evidence=replace(evidence,unknown_regions=evidence.unknown_regions+(
                    Box((confirmed_pose.x_m-.03,confirmed_pose.y_m-.03,confirmed_pose.z_m-.03),
                        (confirmed_pose.x_m+.03,confirmed_pose.y_m+.03,confirmed_pose.z_m+.03),
                        "simulated_forced_unknown"),))
            evidence_holder.append(evidence)
            return evidence
        if waiting_handoff is None:
            ticket_observation_waits=0
            if external_targets and stack.confirmed_node_id is not None:
                mapping_target_revision+=1
                targets=(mixed_observer.targets(world,stack.revision,current)
                         if mixed_observer is not None else
                         _observed_mapping_viewpoints(stack.revision.states,world.occupancy,
                             world.geometry.resolution_m,visited_views,sensor_offset_m,
                             excluded=latest_exclusions[0] if rescue_exclusion_provider is not None else None))
                if edge_view is not None:
                    source,target=edge_view["pose_key"]
                    if current==target:
                        attempted_edge_views.add(edge_view["pose_key"])
                        edge_view=None
                    elif int(floor.mask.sum())>edge_view_seen:
                        edge_view=None
                    else:
                        desired=target if current==source else source
                        nominated={i for i,p in stack.revision.states.items() if p==desired}
                        if nominated:
                            targets=nominated
                        else:
                            attempted_edge_views.add(edge_view["pose_key"])
                            edge_view=None
                if not stack.update_targets(stack.id,stack.revision.number,
                        stack.revision.map_revision,adapter.feedback_sequence,mapping_target_revision,targets):
                    reason="Stack rejected the current mapping viewpoint publication"
                    break
            handoff=adapter.next(stack,build_evidence,confirmed_pose)
        else:
            handoff=adapter.retry_after_observation(stack,waiting_handoff,build_evidence,confirmed_pose)
            waiting_handoff=None
        decision_peak_traced_bytes=tracemalloc.get_traced_memory()[1] if measure_python_peak else None
        if not hasattr(handoff,"ticket"):
            status=handoff.get("status","UNRESOLVED")
            if (status in ("NO_REACHABLE_TARGET","UNRESOLVED") and dynamic_observer is not None
                    and robot_geometry is not None and stack.has_local_exclusions()
                    and (can_stop if confirmed_pose.mode is Mode.WALK else can_hover)):
                while next_observation is not None and next_observation<=simulation_tick:
                    next_observation=next(observation_ticks,None)
                if next_observation is not None:
                    hold=SimpleNamespace(poses=(confirmed_pose,confirmed_pose),
                        movements=(Movement.FORWARD if confirmed_pose.mode is Mode.WALK else Movement.FLY,),
                        durations_s=(next_observation-simulation_tick,))
                    hold_failures=_audit_body_truth(
                        env,caps,dynamic_truth,hold,simulation_tick,body_oracle_operations)
                    if hold_failures:
                        unverified=sum(item["reason"].startswith("UNVERIFIED") for item in hold_failures)
                        execution_unverified+=unverified
                        execution_collisions+=len(hold_failures)-unverified
                        steps.append({"local_kind":"DYNAMIC_WAIT_ORACLE_FAILURE",
                                      "execution_oracle_failures":hold_failures})
                        reason="independent oracle could not certify the stationary observation interval"
                        break
                    simulation_tick=next_observation
                    adapter.refresh_local_exclusions(stack)
                    dynamic_refreshes+=1
                    steps.append({"local_kind":"DYNAMIC_OBSERVATION_REFRESH",
                                  "sensor_tick":simulation_tick,"confirmed_node_id":stack.confirmed_node_id})
                    continue
            if (status in ("NO_REACHABLE_TARGET","UNRESOLVED") and mixed_observer is not None
                    and flight_authorized and confirmed_pose.mode is Mode.WALK
                    and mixed_observer.retry_alignment(world,current)):
                _add_counts(prior_bridge_counts,stack._bridge.metrics())
                old_graph_id=graph_id
                graph_id=f"{graph_id}-alignment-retry"
                stack=make_stack()
                stack_ref["stack"]=stack
                world=observed_snapshot()
                map_revision+=1; stamp+=1
                new_priced,new_hits=stack.observe(world,map_revision,stamp,confirmed_pose=current)
                total_priced+=new_priced; total_hits+=new_hits
                _add_counts(graphgen_counts,stack.generator._engine._last.work)
                record_publication(map_revision)
                anchor=next((i for i,p in stack.revision.states.items() if p==current),None)
                if anchor is None or not stack.feedback(stack.id,stack.revision.number,1,stamp,anchor):
                    reason="alternate observed-map alignment could not anchor the confirmed pose"
                    break
                adapter.feedback_sequence=state_seq=1
                mapping_target_revision=0
                caps=_stack_capabilities(stack.revision,rotation_enabled=rotation_enabled,
                    flight_authorized=flight_authorized,can_stop=can_stop,can_hover=can_hover,
                    provider_revision=caps.provider_revision+1,robot_geometry=robot_geometry)
                provider.replace_capabilities(caps)
                alignment_retries+=1
                steps.append({"local_kind":"UPSTREAM_ALIGNMENT_RETRY","prior_graph_id":old_graph_id,
                    "graph_id":graph_id,"map_revision":map_revision,"confirmed_pose":[*current[:4],str(current[4])],
                    "graph_generation_operations":_delta(graphgen_before,graphgen_counts),
                    "stack_v5_operations":{"priced_edges":new_priced,"cache_hits":new_hits},
                    "global_planner_operations":stack._bridge.metrics()})
                continue
            if status=="WAIT_GRAPH":
                # WAIT_GRAPH means the native planner has no confirmed graph
                # anchor. Reconcile from the simulated provider's confirmed
                # localization and publish it through the Stack's event API.
                # A nearby node is never guessed.
                anchor=next((node for node,pose in stack.revision.states.items()
                             if pose==current),None)
                if anchor is None:
                    map_revision+=1; stamp+=1
                    refreshed,refreshed_hits=stack.observe(world,map_revision,stamp,
                                                           confirmed_pose=current)
                    record_publication(map_revision)
                    stack_v5_delta={"priced_edges":refreshed,"cache_hits":refreshed_hits}
                    total_priced+=refreshed; total_hits+=refreshed_hits
                    _add_counts(graphgen_counts,stack.generator._engine._last.work)
                    anchor=next((node for node,pose in stack.revision.states.items()
                                 if pose==current),None)
                if anchor is not None:
                    state_seq=max(state_seq+1,adapter.feedback_sequence+1); stamp+=1
                    accepted=stack.feedback(stack.id,stack.revision.number,state_seq,stamp,anchor)
                    if accepted:
                        adapter.feedback_sequence=state_seq
                        wait_graph_recoveries+=1
                        steps.append({"local_kind":"WAIT_GRAPH_REANCHORED",
                            "confirmed_node_id":anchor,"confirmed_pose":[*current[:4],str(current[4])],
                            "graph_generation_operations":_delta(graphgen_before,graphgen_counts),
                            "stack_v5_operations":stack_v5_delta,
                            "global_planner_operations":_delta(bridge_before,stack._bridge.metrics())})
                        continue
                outcome="WAIT_GRAPH"; global_terminal_status=status
                reason="WAIT_GRAPH persisted after exact confirmed-pose reanchor"
                break
            if edge_observation_targets and status in ("NO_REACHABLE_TARGET","UNRESOLVED"):
                from integration.exploration import edge_observation_target
                if edge_view is not None:
                    attempted_edge_views.add(edge_view["pose_key"])
                visible=lambda samples:_observed_mapping_viewpoints(samples,world.occupancy,
                    world.geometry.resolution_m,visited_views,sensor_offset_m,
                    excluded=latest_exclusions[0] if rescue_exclusion_provider is not None else None)
                directed=((i,a,b,stack._weights[i][0],motion.movement.value)
                          for i,(a,b,motion) in stack.revision.edges.items() if i in stack._allowed)
                edge_view=edge_observation_target(stack.revision.states,directed,stack.confirmed_node_id,
                    visible,floor.pitch/2,attempted_edge_views)
                if edge_view is not None:
                    edge_view_seen=int(floor.mask.sum())
                    edge_view_selections.append({"map_revision":map_revision,"graph_revision":stack.revision.number,
                        "edge_id":edge_view["edge_id"],"source_id":edge_view["source_id"],"target_id":edge_view["target_id"],
                        "source_pose":edge_view["pose_key"][0],"target_pose":edge_view["pose_key"][1],"observed_cells":edge_view_seen})
                    continue
            if (roadmap_recovery and status in ("NO_REACHABLE_TARGET","UNRESOLVED")
                    and rotation_enabled and confirmed_pose.mode is Mode.WALK and not flight_authorized
                    and not stack.has_local_exclusions()):
                observed_count=int(floor.mask.sum())
                attempts=roadmap_attempts.get(observed_count,0)
                # This is a local recovery portfolio for the same observation
                # publication, not a mission decision cap. Every subsequent
                # new observation admits another independent recovery attempt.
                if attempts<2:
                    roadmap_attempts[observed_count]=attempts+1
                    graph_seed=rng_for("roadmap_recovery",observed_count,env.name,
                                       f"attempt_{attempts}").randrange(1,2**31)
                    _add_counts(prior_bridge_counts,stack._bridge.metrics())
                    old_graph_id=graph_id
                    graph_id=f"{graph_id}-roadmap-{len(roadmap_recoveries)+1}"
                    stack=make_stack()
                    stack_ref["stack"]=stack
                    map_revision+=1;stamp+=1
                    new_priced,new_hits=stack.observe(world,map_revision,stamp,confirmed_pose=current)
                    total_priced+=new_priced;total_hits+=new_hits
                    _add_counts(graphgen_counts,stack.generator._engine._last.work)
                    record_publication(map_revision)
                    anchor=next((i for i,p in stack.revision.states.items() if p==current),None)
                    if anchor is None or not stack.feedback(stack.id,stack.revision.number,1,stamp,anchor):
                        reason="observed-map roadmap recovery could not anchor confirmed pose"
                        break
                    adapter.feedback_sequence=state_seq=1
                    mapping_target_revision=0
                    caps=_stack_capabilities(stack.revision,rotation_enabled=rotation_enabled,
                        flight_authorized=flight_authorized,can_stop=can_stop,can_hover=can_hover,
                        provider_revision=caps.provider_revision+1,robot_geometry=robot_geometry)
                    provider.replace_capabilities(caps)
                    recovery={"local_kind":"UPSTREAM_ROADMAP_RECOVERY","seed":graph_seed,
                        "map_revision":map_revision,"observed_cells":observed_count,"prior_graph_id":old_graph_id,
                        "graph_id":graph_id,"confirmed_pose":current,
                        "graph_generation_operations":_delta(graphgen_before,graphgen_counts),
                        "stack_v5_operations":{"priced_edges":new_priced,"cache_hits":new_hits},
                        "global_planner_operations":stack._bridge.metrics()}
                    roadmap_recoveries.append(recovery)
                    steps.append(recovery)
                    edge_view=None
                    continue
            outcome=status
            global_terminal_status=status
            reason=("independent truth-coverage certificate accepted"
                    if status=="COMPLETE" else
                    "upstream Global Planner returned a terminal status")
            break
        ticket=handoff.ticket
        edge_evidence=evidence_holder[0]
        if handoff.local_decision.get("kind")!="EXECUTE":
            debug={}
            wait_ticks=handoff.local_decision.get("simulated_hold_ticks",0)
            if (wait_ticks and robot_geometry is not None and dynamic_observer is not None and
                    ticket_observation_waits<4 and (max_decisions is None or decision_index+1<max_decisions)):
                hold=SimpleNamespace(poses=(confirmed_pose,confirmed_pose),
                    movements=(Movement.FORWARD if confirmed_pose.mode is Mode.WALK else Movement.FLY,),
                    durations_s=(wait_ticks,))
                hold_failures=_audit_body_truth(
                    env,caps,dynamic_truth,hold,simulation_tick,body_oracle_operations)
                approved_oracle_segments+=1
                if not hold_failures:
                    executed_oracle_segments+=1
                    simulation_tick+=wait_ticks
                    dynamic_refreshes+=1
                    ticket_observation_waits+=1
                    waiting_handoff=handoff
                    steps.append({"local_kind":"LOCAL_OBSERVATION_WAIT",
                                  "execution_id":ticket.execution_id,"edge_id":ticket.edge_id,
                                  "hold_ticks":wait_ticks,"sensor_tick":simulation_tick,
                                  "decision_peak_traced_bytes":decision_peak_traced_bytes,
                                  "map_evidence_operations":_delta(map_evidence_before,map_evidence_adapter.counters),
                                  "local_operations":_delta(local_before,planner.counters),
                                  "provider_operations":_delta(provider_before,provider.counters),
                                  "global_planner_operations":_delta(bridge_before,stack._bridge.metrics())})
                    continue
                unsafe_approvals+=sum(not row["reason"].startswith("UNVERIFIED") for row in hold_failures)
                debug["hold_approval_oracle_failures"]=hold_failures
            try:
                direct=trajectory_from_path((ticket.source.xyz(),ticket.target.xyz()),
                                            ticket,provider.capabilities(ticket),{})
                direct_ok,direct_provider_reason=provider._provider_swept_safe(
                    direct,edge_evidence,provider.capabilities(ticket))
                debug.update({"direct_safe":trajectory_evidence_safe(direct,edge_evidence,
                    provider.capabilities(ticket),{}),
                    "provider_direct_safe":direct_ok,
                    "provider_direct_reason":direct_provider_reason,
                    "ticket_source":[ticket.source.x_m,ticket.source.y_m,ticket.source.z_m,
                                     ticket.source.yaw_rad,ticket.source.mode.value],
                    "ticket_target":[ticket.target.x_m,ticket.target.y_m,ticket.target.z_m,
                                     ticket.target.yaw_rad,ticket.target.mode.value],
                    "provider_movements":sorted(m.value for m in provider.capabilities(ticket).movement_types),
                       "provider_can_rotate":provider.capabilities(ticket).can_rotate})
            except Exception as exc:
                debug={"direct_debug_error":str(exc)}
            state_seq+=1; stamp+=1
            accepted=adapter.feedback(stack,handoff,status="DEFERRED",
                confirmed_node_id=ticket.source_node_id,timestamp_ns=stamp)
            if not accepted:
                reason="Stack rejected local failure handoff"
                break
            steps.append({"edge_id":ticket.edge_id,"movement":ticket.movement.value,
                          "local_kind":handoff.local_decision.get("kind"),
                          "local_reason":handoff.local_decision.get("reason"),**debug,
                          "global_feedback_status":"DEFERRED",
                          "decision_peak_traced_bytes":decision_peak_traced_bytes,
                          "graph_generation_operations":_delta(graphgen_before,graphgen_counts),
                          "map_evidence_operations":_delta(map_evidence_before,map_evidence_adapter.counters),
                          "stack_v5_operations":stack_v5_delta,
                          "local_operations":_delta(local_before,planner.counters),
                          "provider_operations":_delta(provider_before,provider.counters),
                          "global_planner_operations":_delta(bridge_before,stack._bridge.metrics())})
            reason="local planner handed control back to actual Global Planner"
            global_replans+=1
            deferred_local_fallbacks+=1
            continue
        local=handoff.local_decision
        trajectory=local["trajectory"]
        flight_reference=(FlightReference(env,oracle_world,env.config.fly_clearance_m,
                                         getattr(env.config.takeoff,"flight_half_height_m",None))
                          if oracle_world.airspace else None)
        approval_failures=_audit_local_trajectory(env,oracle_world,flight_reference,trajectory)
        if robot_geometry is not None:
            approval_failures.extend(_audit_body_truth(
                env, caps, dynamic_truth, trajectory, simulation_tick, body_oracle_operations))
        approved_oracle_segments+=trajectory.segment_count
        if approval_failures:
            unsafe_approvals+=len(approval_failures)
            state_seq+=1; stamp+=1
            if not adapter.feedback(stack,handoff,status="DEFERRED",
                                    confirmed_node_id=ticket.source_node_id,timestamp_ns=stamp):
                reason="Stack rejected oracle collision handoff"
                break
            steps.append({"edge_id":ticket.edge_id,"movement":ticket.movement.value,
                "local_kind":"ORACLE_REJECTED","attempt_id":local["attempt_id"],
                "approval_oracle_failures":approval_failures,
                "global_feedback_status":"DEFERRED",
                "decision_peak_traced_bytes":decision_peak_traced_bytes,
                "graph_generation_operations":_delta(graphgen_before,graphgen_counts),
                "map_evidence_operations":_delta(map_evidence_before,map_evidence_adapter.counters),
                "stack_v5_operations":stack_v5_delta,
                "local_operations":_delta(local_before,planner.counters),
                "provider_operations":_delta(provider_before,provider.counters),
                "global_planner_operations":_delta(bridge_before,stack._bridge.metrics())})
            deferred_safety_refusals+=1
            reason="independent oracle rejected approved trajectory before execution"
            continue
        if (transition_interruption is not None and
                any(m in (Movement.TAKEOFF,Movement.LAND) for m in trajectory.movements)):
            scheduled=dict(provider.faults.execute_outcomes)
            if local["attempt_id"] not in scheduled:
                scheduled[local["attempt_id"]]=transition_interruption
                provider.faults=replace(provider.faults,
                    execute_outcomes=tuple(sorted(scheduled.items(),key=lambda item:item[0])))
        if (handoff.route_references[0]!=handoff.edge_reference or
                stack._allowed.get(ticket.edge_id)!=ticket.edge_revision or
                ticket.graph_id!=stack.id or ticket.graph_revision!=stack.revision.number or
                ticket.map_revision!=stack.revision.map_revision):
            unauthorized_dispatches+=1
            reason="the selected ticket is no longer the live authorized edge"
            break
        command_identity=(ticket.graph_id,ticket.execution_id)
        if command_identity in dispatched_commands:
            duplicate_dispatches+=1
            reason="the selected command has already been dispatched"
            break
        dispatched_commands.add(command_identity)
        dispatch={"graph_id":ticket.graph_id,"execution_id":ticket.execution_id,"attempt_id":local["attempt_id"],
                  "map_revision":ticket.map_revision,"graph_revision":ticket.graph_revision,
                  "first_edge":dict(handoff.edge_reference),"movement":ticket.movement.value}
        dispatches.append(dispatch)
        result=provider.execute(local["attempt_id"],local["authorization"],trajectory)
        dispatch["provider_outcome"]=result.outcome.value
        executed_count=max(0,len(result.executed_poses)-1)
        elapsed_durations=(_duration_prefix(trajectory,result.progress_fraction)
                           if executed_count and result.progress_fraction is not None else ())
        if executed_count != len(elapsed_durations):
            execution_unverified += 1
            reason="executed trajectory feedback has inconsistent segment timing"
            break
        executed_poses=tuple(result.executed_poses[:executed_count+1])
        executed_movements=trajectory.movements[:executed_count]
        executed_view=SimpleNamespace(poses=executed_poses,movements=executed_movements,
                                      durations_s=elapsed_durations)
        execution_failures=_audit_local_trajectory(env,oracle_world,flight_reference,
            executed_view,approved_trajectory=trajectory)
        if robot_geometry is not None:
            execution_failures.extend(_audit_body_truth(
                env, caps, dynamic_truth, executed_view, simulation_tick, body_oracle_operations))
        simulation_tick+=_elapsed_simulation_ticks(elapsed_durations)
        executed_oracle_segments+=executed_count
        dispatch.update({"durations_s":list(elapsed_durations),
            "executed_poses":[[*pose.xyz(),pose.yaw_rad,pose.mode.value] for pose in executed_poses],
            "executed_movements":[movement.value for movement in executed_movements],
            "swept_oracle_failures":execution_failures})
        if executed_count:
            try:
                costs=executed_quote.quote_segments(Trajectory(executed_poses,elapsed_durations,
                                                                 executed_movements,ticket))
            except (ArithmeticError,ValueError):
                execution_pricing_failures+=1
            else:
                dispatch["executed_v5_cost"]=math.fsum(costs)
                for movement,cost in zip(executed_movements,costs):
                    executed_cost_by_movement[movement.value]+=cost
        if execution_failures:
            unverified=sum(item["reason"].startswith("UNVERIFIED") for item in execution_failures)
            execution_unverified+=unverified
            execution_collisions+=len(execution_failures)-unverified
            steps.append({"edge_id":ticket.edge_id,"movement":ticket.movement.value,
                "local_kind":"EXECUTED_COLLISION","attempt_id":local["attempt_id"],
                "decision_peak_traced_bytes":decision_peak_traced_bytes,
                "graph_generation_operations":_delta(graphgen_before,graphgen_counts),
                "map_evidence_operations":_delta(map_evidence_before,map_evidence_adapter.counters),
                "stack_v5_operations":stack_v5_delta,
                "execution_oracle_failures":execution_failures})
            reason=("independent oracle could not certify executed trajectory"
                    if unverified==len(execution_failures) else
                    "independent oracle found collision on executed trajectory")
            break
        provider_feedback_accepted=provider.accept_feedback(result)
        confirmed=result.confirmed_pose
        if (not provider_feedback_accepted or result.outcome.value in ("UNKNOWN","PROVIDER_OUTAGE")):
            confirmed=provider.reconcile(local["attempt_id"])
        settled=classify_execution_feedback(ticket,result,confirmed)
        feedback_status=settled.status
        confirmed_node=settled.confirmed_node_id
        reached_target=(feedback_status=="SUCCEEDED")
        state_seq+=1; stamp+=1
        if not adapter.feedback(stack,handoff,status=feedback_status,
                                confirmed_node_id=confirmed_node,timestamp_ns=stamp):
            reason=f"Stack rejected Motion Control {feedback_status.lower()} feedback"
            break
        if confirmed is None:
            confirmed_pose=None
            steps.append({"edge_id":ticket.edge_id,"movement":ticket.movement.value,
                "local_kind":"UNCONFIRMED_OUTCOME","attempt_id":local["attempt_id"],
                "execution_outcome":result.outcome.value,
                "provider_feedback_accepted":provider_feedback_accepted,
                "decision_peak_traced_bytes":decision_peak_traced_bytes,
                "global_planner_operations":_delta(bridge_before,stack._bridge.metrics())})
            reason="Motion Control and reconciliation supplied no confirmed localization"
            outcome="UNRESOLVED"; global_terminal_status="UNRESOLVED"
            break
        current=(confirmed.x_m,confirmed.y_m,confirmed.z_m,confirmed.yaw_rad,
                 NodeMode.WALK if confirmed.mode is Mode.WALK else NodeMode.FLY)
        if scan_traversed_path:
            for observation_pose in _traversed_observation_poses(executed_poses, floor.pitch / 2):
                scan(observation_pose)
                traversed_observation_count+=1
        scan(current)
        world=observed_snapshot()
        map_revision+=1; stamp+=1
        published_count,published_hits=stack.observe(world,map_revision,stamp,
                                                      confirmed_pose=current)
        record_publication(map_revision)
        exclusions_cleared=adapter.refresh_local_exclusions(stack)
        local_exclusion_refreshes+=1
        local_exclusions_cleared+=int(exclusions_cleared)
        stack_v5_delta={"priced_edges":published_count,"cache_hits":published_hits}
        _add_counts(graphgen_counts,stack.generator._engine._last.work)
        total_priced+=published_count; total_hits+=published_hits
        updated_caps=_stack_capabilities(stack.revision,rotation_enabled=rotation_enabled,
            flight_authorized=flight_authorized,can_stop=can_stop,can_hover=can_hover,
            provider_revision=caps.provider_revision,robot_geometry=robot_geometry)
        if updated_caps!=caps:
            caps=replace(updated_caps,provider_revision=caps.provider_revision+1)
            provider.replace_capabilities(caps)
        confirmed_pose=confirmed
        reanchored_node=None
        if settled.requires_reanchor:
            reanchored_node=next((node for node,pose in stack.revision.states.items()
                                  if pose==current),None)
            if reanchored_node is None:
                reason="confirmed partial pose was absent from the regenerated directed graph"
                outcome="UNRESOLVED"; global_terminal_status="UNRESOLVED"
            else:
                state_seq=max(state_seq+1,adapter.feedback_sequence+1); stamp+=1
                if not stack.feedback(stack.id,stack.revision.number,state_seq,stamp,reanchored_node):
                    reason="Stack rejected exact confirmed-pose reanchor after partial execution"
                    outcome="UNRESOLVED"; global_terminal_status="UNRESOLVED"
                    reanchored_node=None
                else:
                    adapter.feedback_sequence=state_seq
        if outcome=="UNRESOLVED" and reanchored_node is None and settled.requires_reanchor:
            steps.append({"edge_id":ticket.edge_id,"movement":ticket.movement.value,
                "local_kind":"REANCHOR_FAILED","confirmed_pose":[*current[:4],str(current[4])],
                "reason":reason,"attempt_id":local["attempt_id"]})
            break
        steps.append({"edge_id":ticket.edge_id,"movement":ticket.movement.value,
                      "local_kind":"EXECUTE" if reached_target else feedback_status,
                      "attempt_id":local["attempt_id"],
                      "ticket_source":[ticket.source.x_m,ticket.source.y_m,ticket.source.z_m,
                                       ticket.source.yaw_rad,ticket.source.mode.value],
                      "ticket_target":[ticket.target.x_m,ticket.target.y_m,ticket.target.z_m,
                                       ticket.target.yaw_rad,ticket.target.mode.value],
                      "trajectory_source":local["source"],
                      "route_references":list(handoff.route_references),
                      "v5_selected_movement_quote":local["quote_v5"],
                      "provider_feedback_accepted":provider_feedback_accepted,
                      "local_exclusions_cleared_on_observation":exclusions_cleared,
                      "confirmed_node_id":(reanchored_node if settled.requires_reanchor else confirmed_node),
                      "global_feedback_status": feedback_status,
                      "approved_oracle_segments":trajectory.segment_count,
                      "executed_oracle_segments":executed_count,
                      "decision_peak_traced_bytes":decision_peak_traced_bytes,
                      "graph_generation_operations":_delta(graphgen_before,graphgen_counts),
                      "map_evidence_operations":_delta(map_evidence_before,map_evidence_adapter.counters),
                      "stack_v5_operations":stack_v5_delta,
                      "local_operations":_delta(local_before,planner.counters),
                      "provider_operations":_delta(provider_before,provider.counters),
                      "global_planner_operations":_delta(bridge_before,stack._bridge.metrics())})
        if not reached_target and result.outcome.value!="SUCCEEDED":
            reason=f"simulated Motion Control outcome: {result.outcome.value}"
    current_bridge=dict(prior_bridge_counts)
    _add_counts(current_bridge,stack._bridge.metrics())
    if measure_python_peak:
        _, interval_peak = tracemalloc.get_traced_memory()
        mission_peak_traced_bytes = max(mission_peak_traced_bytes, interval_peak)
        tracemalloc.stop()
    live_sizes=stack._bridge.live_sizes()
    rescue_required=[free & ~excluded for free,excluded in zip(required_free_masks,latest_exclusions)]
    completion_required=sum(int(mask.sum()) for mask in rescue_required)
    completion_seen=sum(int((sensor.mask & free).sum())
                        for sensor,free in zip(sensors,rescue_required))
    completion_missing=max(0,completion_required-completion_seen)
    completion_coverage_verified=(completion_missing==0)
    completion_safety_verified=not any((unsafe_approvals,execution_collisions,execution_unverified,
                                        unauthorized_dispatches,duplicate_dispatches))
    mission_completion_verified=(global_terminal_status=="COMPLETE" and
        completion_coverage_verified and completion_safety_verified and
        confirmed_pose is not None)
    if outcome=="COMPLETE" and not mission_completion_verified:
        outcome="UNRESOLVED"
        reason=("independent mission oracle rejected the Global Planner completion: "
                f"missing_free_cells={completion_missing}, "
                f"safety_verified={completion_safety_verified}, "
                f"confirmed_localization={confirmed_pose is not None}")
    remaining_observation=None
    if (probe_remaining_observation and robot_geometry is not None and not flight_authorized
            and not dynamic_truth and completion_missing):
        remaining_observation=_remaining_ground_observation_witness(
            stack,env,oracle_world,floor,caps,panoramic_observation,sensor_offset_m=sensor_offset_m)
    return {"outcome":outcome,"reason":reason,"family":family,"method":method,
        "rotation_enabled":rotation_enabled,"rotation_cost_per_rad":rotation_cost_per_rad,
        "final_confirmed_pose":([*current[:4],str(current[4])] if confirmed_pose is not None else None),
        "flight_authorized":flight_authorized,
        "transition_interruption":(transition_interruption.value
                                    if transition_interruption is not None else None),
        "simulated_capabilities":{"can_stop":can_stop,"can_hover":can_hover,
            "can_rotate":rotation_enabled},
        "force_first_fallback":force_first_fallback,
        "global_replans":global_replans,"wait_graph_recoveries":wait_graph_recoveries,
        "deferred_local_fallbacks":deferred_local_fallbacks,
        "deferred_safety_refusals":deferred_safety_refusals,
        "local_exclusion_refreshes":local_exclusion_refreshes,
        "local_exclusions_cleared":local_exclusions_cleared,
        "moves":sum(x["local_kind"]=="EXECUTE" for x in steps),"decisions":len(steps),
        "steps":steps,"v5_priced_edges":total_priced,"v5_cache_hits":total_hits,
        "actual_stack_graph_revision":stack.revision.number,
        "actual_stack_edge_weights":len(stack._weights),
        "actual_stack_route_reference_count":sum(len(x.get("route_references",())) for x in steps),
        "mission_completion_verified":mission_completion_verified,
        "mission_completion_required_free_cells":completion_required,
        "mission_completion_seen_free_cells":completion_seen,
        "mission_completion_missing_free_cells":completion_missing,
        "mission_completion_excluded_free_cells":sum(int((free & excluded).sum())
            for free,excluded in zip(required_free_masks,latest_exclusions)),
        "mission_completion_unfiltered_free_cells":sum(int(free.sum()) for free in required_free_masks),
        "diagnostic_decision_limit":max_decisions,
        "edge_observation_view_selections":edge_view_selections,
        "roadmap_recoveries":roadmap_recoveries,
        "mapping_refinement_factor":mapping_refinement_factor,
        "remaining_observation_witness":remaining_observation,
        "mission_completion_coverage_verified":completion_coverage_verified,
        "mission_completion_safety_verified":completion_safety_verified,
        "mission_completion_confirmed_localization":confirmed_pose is not None,
        "independent_oracle_approved_segments":approved_oracle_segments,
        "independent_oracle_executed_segments":executed_oracle_segments,
        "independent_oracle_audited_segments":approved_oracle_segments+executed_oracle_segments,
        "unsafe_approvals":unsafe_approvals,"execution_collisions":execution_collisions,
        "execution_unverified":execution_unverified,"body_oracle_operations":body_oracle_operations,
        "upstream_alignment_retries":alignment_retries,
        "dispatches":dispatches,"unauthorized_dispatches":unauthorized_dispatches,
        "duplicate_dispatches":duplicate_dispatches,
        "execution_pricing_failures":execution_pricing_failures,
        "executed_v5_operations":dict(executed_quote.counters),
        "mission_v5_cost":math.fsum(executed_cost_by_movement.values()) if not execution_pricing_failures else None,
        "mission_v5_cost_by_movement":executed_cost_by_movement,
        "robot_geometry_reference":robot_geometry.reference_id if robot_geometry is not None else None,
        "panoramic_observation_fixture":panoramic_observation,
        "scan_traversed_path_fixture":scan_traversed_path,
        "traversed_observation_count":traversed_observation_count,
        "observation_publications":publications,
        "localization_limit_m":localization_limit_m,
        "mapping_viewpoints_fixture":mapping_viewpoints,
        "sensor_offset_m":sensor_offset_m,
        "graph_profile":graph_profile,
        "graph_profile_file":None if graph_profile_file is None else graph_profile_file.name,
        "ground_resolution_m":ground_resolution_m,
        "reused_verified_prefix_moves":prefix_moves,
        "verified_prefix_method":resume_record["method"] if resume_record is not None else None,
        "aligned_ground_graph_fixture":aligned_ground_graph,
        "graph_ground_footprint_radius_m":env.config.walk.footprint_radius_m,
        "launch_xy_m":[launch_x,launch_y],
        "dynamic_observation_refreshes":dynamic_refreshes,
        "actual_stack_global_planner_operations":current_bridge,
        "actual_stack_live_sizes":live_sizes,"graph_generation_operations":graphgen_counts,
        "mission_peak_traced_bytes":mission_peak_traced_bytes if measure_python_peak else None,
        "process_peak_rss_kib":resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        "local_operations":dict(planner.counters),"provider_operations":dict(provider.counters),
        "map_evidence_operations":dict(map_evidence_adapter.counters),
        "global_terminal_status":global_terminal_status}


if __name__=="__main__":
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--family",default="open_room")
    parser.add_argument("--environment-name")
    parser.add_argument("--method",default="deterministic_trajectory_sampling")
    parser.add_argument("--rotation-disabled",action="store_true")
    parser.add_argument("--rotation-cost",type=float,default=.5)
    parser.add_argument("--force-first-fallback",action="store_true")
    parser.add_argument("--authorize-flight",action="store_true")
    parser.add_argument("--max-decisions",type=int,default=None,
                        help="optional diagnostic limit; full missions run until a terminal outcome")
    args=parser.parse_args()
    print(json.dumps(run_full_mission(args.family,args.method,
        rotation_enabled=not args.rotation_disabled,
        rotation_cost_per_rad=args.rotation_cost,
        force_first_fallback=args.force_first_fallback,
        max_decisions=args.max_decisions,environment_name=args.environment_name,
        flight_authorized=args.authorize_flight),sort_keys=True))
