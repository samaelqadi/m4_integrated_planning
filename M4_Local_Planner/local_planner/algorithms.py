"""Fresh local trajectory alternatives with explicit, accurate method names."""
from __future__ import annotations

from itertools import product
from functools import lru_cache
import hashlib
import heapq
import math
import random
from types import MappingProxyType, SimpleNamespace

from .contracts import (Box, Capabilities, CostQuoteProvider, GlobalEdgeTicket, Mode,
                        Movement, ObservationEvidence, ObservationManeuverRequest, Pose, Trajectory)
from .geometry import (add, distance, dot, norm, norm2, scale, segment_box_distance_sq,
                       segment_evidence_safe, sub, trajectory_digest,
                       trajectory_evidence_safe, SweepEvidenceCache, fixed_heading_crawl_safe)
from .motion_models import MotionControlInput, MotionModelProvider


def _yaw(a: Pose, b: Pose) -> float:
    yaw=math.atan2(b.y_m - a.y_m, b.x_m - a.x_m)
    return -math.pi if yaw==math.pi else yaw


def _delta_yaw(a: float, b: float) -> float:
    return math.remainder(b - a, math.tau)


def _direct_path(ticket: GlobalEdgeTicket) -> tuple[tuple[float, float, float], ...]:
    return ticket.source.xyz(), ticket.target.xyz()


def _direct_hits_observed_static_obstacle(trajectory: Trajectory | None,
                                          evidence: ObservationEvidence,
                                          capabilities: Capabilities) -> bool:
    if trajectory is None or not evidence.observed_obstacles:
        return False
    for a, b in zip(trajectory.poses, trajectory.poses[1:]):
        radii=tuple(capabilities.radius(mode) for mode in {a.mode,b.mode})
        if any(radius is None for radius in radii):
            continue
        margin=(max(radii)+max(evidence.localization_sigma_m)+
                evidence.obstacle_uncertainty_m)
        if any(segment_box_distance_sq(a.xyz(),b.xyz(),obstacle)<=margin*margin
               for obstacle in evidence.observed_obstacles):
            return True
    return False


def _prefix_cross_track_deviation(trajectory: Trajectory,
                                  direct_path: tuple[tuple[float, float, float], ...]) -> float:
    """Largest distance of a prefix from the selected direct segment."""
    start, goal = direct_path
    direction = sub(goal, start)
    length_sq = norm2(direction)
    if length_sq <= 1e-12:
        return 0.0
    maximum = 0.0
    for pose in trajectory.poses:
        progress = min(1.0, max(0.0, dot(sub(pose.xyz(), start), direction)/length_sq))
        projected = add(start, scale(direction, progress))
        maximum = max(maximum, distance(pose.xyz(), projected))
    return maximum


def _remove_duplicates(points):
    out = []
    for p in points:
        if not out or distance(out[-1], p) > 1e-9:
            out.append(tuple(float(x) for x in p))
    return out


def trajectory_from_path(points, ticket: GlobalEdgeTicket, capabilities: Capabilities,
                         counters: dict[str, int], *, complete: bool = True,
                         observation_translation: bool = False) -> Trajectory:
    """Turn a geometric path into a timed trajectory using provider capabilities."""
    points = _remove_duplicates(points)
    if ticket.movement in (Movement.TAKEOFF, Movement.LAND) or (ticket.movement is Movement.ROTATE and not observation_translation):
        points = [ticket.source.xyz(), ticket.target.xyz()]
        movement = ticket.movement
    else:
        if len(points) < 2:
            raise ValueError("candidate path has no translation")
        movement = Movement.FORWARD if ticket.source.mode is Mode.WALK else Movement.FLY
    speed = capabilities.speed(ticket.source.mode)
    if speed is None or speed <= 0:
        raise ValueError("provider supplied no positive movement speed")
    acceleration = capabilities.acceleration(ticket.source.mode)
    if acceleration is None or acceleration <= 0:
        raise ValueError("provider supplied no positive movement acceleration")
    def duration_for(length):
        return max(length/speed,2.0*math.sqrt(length/acceleration)) if length else 1e-9
    poses = [ticket.source]
    durations = []
    movements = []
    if movement is Movement.ROTATE:
        yaw = abs(_delta_yaw(ticket.source.yaw_rad, ticket.target.yaw_rad))
        omega = capabilities.yaw_rate(ticket.source.mode) or 0.0
        if not capabilities.can_rotate or omega <= 0:
            raise ValueError("rotation is unavailable")
        return Trajectory((ticket.source, ticket.target), (yaw/omega,), (Movement.ROTATE,), ticket)

    if movement in (Movement.TAKEOFF, Movement.LAND):
        transition_speeds=(capabilities.speed(ticket.source.mode),
                           capabilities.speed(ticket.target.mode))
        transition_accelerations=(capabilities.acceleration(ticket.source.mode),
                                  capabilities.acceleration(ticket.target.mode))
        if any(value is None or value<=0 for value in (*transition_speeds,
                                                        *transition_accelerations)):
            raise ValueError("provider supplied incomplete transition kinematics")
        length=distance(ticket.source.xyz(),ticket.target.xyz())
        transition_speed=min(transition_speeds)
        transition_acceleration=min(transition_accelerations)
        transition_duration=max(length/transition_speed,
                                2.0*math.sqrt(length/transition_acceleration)) if length else 1e-9
        turn=abs(_delta_yaw(ticket.source.yaw_rad,ticket.target.yaw_rad))
        yaw_rates=(capabilities.yaw_rate(ticket.source.mode),
                   capabilities.yaw_rate(ticket.target.mode))
        omega=min(yaw_rates) if all(value is not None for value in yaw_rates) else 0.0
        if (turn>1e-8 and capabilities.can_rotate and
                Movement.ROTATE in capabilities.movement_types and omega>0):
            # Keep the authorized transition on its exact directed edge, then
            # perform an explicitly supported in-place yaw change at the target.
            transition_pose=Pose(ticket.target.x_m,ticket.target.y_m,ticket.target.z_m,
                                 ticket.source.yaw_rad,ticket.target.mode)
            counters["transition_post_rotation_segments"] = counters.get(
                "transition_post_rotation_segments",0)+1
            return Trajectory((ticket.source,transition_pose,ticket.target),
                              (transition_duration,turn/omega),
                              (movement,Movement.ROTATE),ticket)
        return Trajectory((ticket.source, ticket.target),(transition_duration,),
                          (movement,), ticket)

    if ticket.source.mode is Mode.WALK and not capabilities.can_rotate:
        destination=ticket.target.xyz() if complete else points[-1]
        if complete and abs(_delta_yaw(ticket.source.yaw_rad,ticket.target.yaw_rad))>1e-8:
            raise ValueError("rotation-disabled crawl cannot change heading")
        endpoints=_remove_duplicates((*points,destination))
        for xyz in endpoints[1:]:
            end=ticket.target if complete and xyz==destination else Pose(*xyz,ticket.source.yaw_rad,Mode.WALK)
            if not fixed_heading_crawl_safe(poses[-1],end):
                raise ValueError("rotation-disabled crawl requires a fixed forward heading")
            durations.append(duration_for(distance(poses[-1].xyz(),xyz)))
            poses.append(end)
            movements.append(Movement.FORWARD)
        return Trajectory(tuple(poses),tuple(durations),tuple(movements),ticket)

    directions = [_yaw(Pose(*points[i], 0.0, ticket.source.mode),
                       Pose(*points[i+1], 0.0, ticket.source.mode))
                  for i in range(len(points)-1)]
    final_xyz=ticket.target.xyz() if complete else points[-1]
    final_yaw=ticket.target.yaw_rad if complete else directions[-1]
    current = ticket.source
    omega = capabilities.yaw_rate(ticket.source.mode) or 0.0
    rotation_supported=(capabilities.can_rotate and Movement.ROTATE in capabilities.movement_types)
    if rotation_supported:
        first_yaw = directions[0]
        turn = _delta_yaw(current.yaw_rad, first_yaw)
        if abs(turn) > 1e-8:
            if omega <= 0:
                raise ValueError("provider has no angular rate for a required turn")
            next_pose = Pose(current.x_m, current.y_m, current.z_m, first_yaw, current.mode)
            poses.append(next_pose); durations.append(abs(turn)/omega); movements.append(Movement.ROTATE)
            current = next_pose
    for index, endpoint in enumerate(points[1:]):
        heading = directions[index]
        target_pose = Pose(*endpoint, heading, ticket.source.mode)
        length = distance(current.xyz(), target_pose.xyz())
        if length > 1e-9:
            duration=duration_for(length)
            moving_turn=abs(_delta_yaw(current.yaw_rad,heading))
            if not rotation_supported and (omega<=0 or moving_turn/duration>omega+1e-9):
                raise ValueError("turn exceeds provider moving-yaw capability")
            poses.append(target_pose); durations.append(duration); movements.append(movement)
            current = target_pose
        if index < len(directions)-1:
            next_heading = directions[index+1]
            turn = _delta_yaw(current.yaw_rad, next_heading)
            if abs(turn) > 1e-8:
                if rotation_supported:
                    if omega <= 0:
                        raise ValueError("provider has no angular rate for a required turn")
                    next_pose = Pose(*endpoint, next_heading, ticket.source.mode)
                    poses.append(next_pose); durations.append(abs(turn)/omega); movements.append(Movement.ROTATE)
                    current = next_pose
    final_turn = _delta_yaw(current.yaw_rad, final_yaw)
    if distance(current.xyz(), final_xyz) > 1e-8:
        end = Pose(*final_xyz, directions[-1], ticket.source.mode)
        length = distance(current.xyz(), end.xyz())
        poses.append(end); durations.append(duration_for(length)); movements.append(movement)
        current = end
    if abs(final_turn) > 1e-6:
        if rotation_supported:
            if omega <= 0:
                raise ValueError("provider has no angular rate for a required final turn")
            end = Pose(*final_xyz, final_yaw, ticket.source.mode)
            poses.append(end); durations.append(abs(final_turn)/omega); movements.append(Movement.ROTATE)
        else:
            if not durations or omega<=0:
                raise ValueError("final yaw is not reachable with provider capabilities")
            p = poses[-1]
            final_segment_turn=abs(_delta_yaw(poses[-2].yaw_rad,final_yaw))
            if final_segment_turn/durations[-1]>omega+1e-9:
                raise ValueError("final yaw is not reachable with provider capabilities")
            poses[-1] = Pose(p.x_m, p.y_m, p.z_m, final_yaw, p.mode)
    else:
        p = poses[-1]
        if distance(p.xyz(), ticket.target.xyz()) < 1e-8:
            poses[-1] = Pose(p.x_m, p.y_m, p.z_m, final_yaw, p.mode)
    if not durations:
        raise ValueError("candidate trajectory contains no movement")
    return Trajectory(tuple(poses), tuple(durations), tuple(movements), ticket)


def _corners(box):
    return tuple((x, y, z) for x in (box.low[0], box.high[0])
                 for y in (box.low[1], box.high[1]) for z in (box.low[2], box.high[2]))


def _obstruction_records(request, capabilities, counters):
    a, b = request.confirmed_pose.xyz(), request.ticket.target.xyz()
    direction = sub(b, a); length = norm(direction)
    if length <= 1e-9:
        return []
    unit = scale(direction, 1/length)
    radius = capabilities.radius(request.confirmed_pose.mode) or 0.0
    margin = radius + max(request.evidence.localization_sigma_m)
    result = []
    for box in request.evidence.observed_obstacles:
        counters["obstacle_projection_checks"] = counters.get("obstacle_projection_checks", 0) + 1
        projections = [dot(sub(c, a), unit) for c in _corners(box)]
        low, high = min(projections), max(projections)
        if segment_box_distance_sq(a, b, box) <= margin * margin:
            result.append((box, max(0.0, (low-margin)/length), min(1.0, (high+margin)/length)))
    for track in request.evidence.dynamic_tracks:
        # A stale track cannot define a maneuver. Motion Control fails closed on it.
        if track.valid_through_tick < request.evidence.sensor_tick + 1:
            continue
        center = add(track.position, scale(track.velocity_mps,
                                            request.evidence.sensor_tick-track.observed_at_tick))
        r = radius + track.radius_m + track.uncertainty_m + margin
        pseudo = Box(
            tuple(x-r for x in center), tuple(x+r for x in center), track.track_id
        )
        if segment_box_distance_sq(a, b, pseudo) <= r*r:
            projections = [dot(sub(c, a), unit) for c in _corners(pseudo)]
            result.append((pseudo, max(0.0, (min(projections)-margin)/length),
                           min(1.0, (max(projections)+margin)/length)))
    return sorted(result, key=lambda item: (item[1], item[2], item[0].source_id))


def deterministic_sample_paths(request, capabilities, counters):
    obstacles = _obstruction_records(request, capabilities, counters)
    if not obstacles:
        return []
    a, b = request.confirmed_pose.xyz(), request.ticket.target.xyz()
    travel = sub(b, a); length = norm(travel)
    unit = scale(travel, 1/length)
    if request.confirmed_pose.mode is Mode.WALK and length > 1e-9:
        normal = (-unit[1], unit[0], 0.0)
        if norm(normal) < 1e-9:
            normal = (1.0, 0.0, 0.0)
        normals = [normal, scale(normal, -1.0)]
    else:
        horizontal=math.hypot(unit[0],unit[1])
        lateral=((-unit[1]/horizontal,unit[0]/horizontal,0.0) if horizontal>1e-9
                 else (1.0,0.0,0.0))
        normals=[lateral,scale(lateral,-1.0)]
        if capabilities.can_hover:
            trial=(0.0,0.0,1.0) if abs(unit[2])<.8 else (0.0,1.0,0.0)
            vertical=sub(trial,scale(unit,dot(trial,unit)))
            vertical=scale(vertical,1/max(norm(vertical),1e-9))
            normals += [vertical,scale(vertical,-1.0)]
    radius = capabilities.radius(request.confirmed_pose.mode) or 0.0
    loc = max(request.evidence.localization_sigma_m)
    paths = []
    # Enumerate combinations around at most three first blockers; all starts and
    # goal remain bound to the selected directed edge.
    picked = obstacles[:3]
    offsets = getattr(request,"sample_offsets",(0.10,0.25,0.45))
    for combo in product(range(len(normals)), repeat=len(picked)):
        for gap in offsets:
            points = [a]
            for (box, enter, leave), normal_index in zip(picked, combo):
                normal = normals[normal_index]
                side_extent = max(abs(dot(sub(c, tuple((x+y)/2 for x, y in zip(box.low, box.high))), normal))
                                  for c in _corners(box))
                offset = side_extent + radius + loc + gap
                t1 = max(0.0, enter - .03)
                t2 = min(1.0, leave + .03)
                points.extend((add(add(a, scale(travel, t1)), scale(normal, offset)),
                               add(add(a, scale(travel, t2)), scale(normal, offset))))
            points.append(b)
            counters["sampled_paths"] = counters.get("sampled_paths", 0) + 1
            paths.append(tuple(points))
    return paths


def _continuous_sample_rng(request, counters):
    """Create a repeatable, per-arm/per-ticket continuous-sampling stream."""
    ticket=request.ticket
    evidence=request.evidence
    context=(
        "M4LP-continuous-sampling-v1",
        int(getattr(request,"master_seed",433455)),
        str(getattr(request,"continuous_rng_arm","continuous_trajectory_sampling")),
        ticket.graph_id,ticket.frame_id,ticket.graph_revision,ticket.map_revision,
        ticket.execution_id,ticket.edge_id,ticket.edge_revision,
        (ticket.source.x_m,ticket.source.y_m,ticket.source.z_m,
         ticket.source.yaw_rad,ticket.source.mode.value),
        (ticket.target.x_m,ticket.target.y_m,ticket.target.z_m,
         ticket.target.yaw_rad,ticket.target.mode.value),
        evidence.obstacle_revision,evidence.localization_revision,evidence.sensor_tick,
    )
    digest=hashlib.sha256("|".join(map(str,context)).encode("utf-8")).digest()
    seed=int.from_bytes(digest[:8],"big")
    counters["continuous_rng_streams"]=counters.get("continuous_rng_streams",0)+1
    return random.Random(seed)


def continuous_sample_paths(request, capabilities, counters):
    """Draw bounded continuous waypoint detours from an arm/ticket RNG stream.

    The draws use only current observed blockers/tracks. Unknown-space handling
    remains in the common trajectory validator and simulated Motion Control.
    """
    obstacles=_obstruction_records(request,capabilities,counters)
    if not obstacles:
        return []
    start,goal=request.confirmed_pose.xyz(),request.ticket.target.xyz()
    travel=sub(goal,start); length=norm(travel)
    if length<=1e-9:
        return []
    unit=scale(travel,1/length)
    mode=request.confirmed_pose.mode
    if mode is Mode.WALK:
        normal=(-unit[1],unit[0],0.0)
        if norm(normal)<1e-9:
            normal=(1.0,0.0,0.0)
        normal=scale(normal,1/max(norm(normal),1e-9))
        basis=(normal,)
        side_count=2
    else:
        horizontal=math.hypot(unit[0],unit[1])
        lateral=((-unit[1]/horizontal,unit[0]/horizontal,0.0)
                 if horizontal>1e-9 else (1.0,0.0,0.0))
        lateral=scale(lateral,1/max(norm(lateral),1e-9))
        if capabilities.can_hover:
            trial=(0.0,0.0,1.0) if abs(unit[2])<.8 else (0.0,1.0,0.0)
            vertical=sub(trial,scale(unit,dot(trial,unit)))
            vertical=scale(vertical,1/max(norm(vertical),1e-9))
            basis=(lateral,vertical)
            side_count=4
        else:
            basis=(lateral,)
            side_count=2

    radius=capabilities.radius(mode) or 0.0
    localization=max(request.evidence.localization_sigma_m)
    min_offset=radius+localization+request.evidence.obstacle_uncertainty_m+.05
    spread=max(.05,float(getattr(request,"continuous_spread_m",.65)))
    sample_count=max(1,int(getattr(request,"continuous_sample_count",32)))
    picked=obstacles[:3]
    counters["continuous_sampled_obstacles"]=counters.get(
        "continuous_sampled_obstacles",0)+len(picked)
    rng=_continuous_sample_rng(request,counters)
    paths=[]
    seen=set()
    for _ in range(sample_count):
        points=[start]
        for box,enter,leave in picked:
            if len(basis)==1:
                side=-1.0 if rng.randrange(side_count)==0 else 1.0
                jitter=rng.uniform(-.28,.28) if mode is Mode.WALK else 0.0
                base=basis[0]
                normal=(base[0]*math.cos(jitter)-base[1]*math.sin(jitter),
                        base[0]*math.sin(jitter)+base[1]*math.cos(jitter),base[2])
                normal=scale(normal,side)
            else:
                angle=rng.uniform(0.0,math.tau)
                side=-1.0 if rng.randrange(2)==0 else 1.0
                normal=scale(add(scale(basis[0],math.cos(angle)),
                                 scale(basis[1],math.sin(angle))),side)
            offset=min_offset+rng.uniform(0.0,spread)
            before=max(0.0,enter-rng.uniform(.02,.06))
            after=min(1.0,leave+rng.uniform(.02,.06))
            midpoint=tuple((lo+hi)*.5 for lo,hi in zip(box.low,box.high))
            side_extent=max(abs(dot(sub(c,midpoint),normal)) for c in _corners(box))
            offset+=side_extent
            points.extend((add(add(start,scale(travel,before)),scale(normal,offset)),
                           add(add(start,scale(travel,after)),scale(normal,offset))))
        points.append(goal)
        key=tuple(tuple(round(value,8) for value in point) for point in points)
        counters["continuous_seeded_samples"]=counters.get("continuous_seeded_samples",0)+1
        if key in seen:
            counters["continuous_duplicate_paths"]=counters.get(
                "continuous_duplicate_paths",0)+1
            continue
        seen.add(key)
        paths.append(tuple(points))
    counters["continuous_output_paths"]=counters.get("continuous_output_paths",0)+len(paths)
    return paths


def motion_primitive_paths(request, capabilities, counters):
    """Bounded A* over metric translation primitives for the current ticket.

    WALK uses eight forward ground-plane primitives; FLY uses 26 directed 3D
    displacement primitives. Search remains local to a bounded tube around the
    selected edge and returns complete paths to that edge's exact target.
    """
    counters["primitive_search_calls"]=counters.get("primitive_search_calls",0)+1
    mode=request.confirmed_pose.mode
    movement=Movement.FORWARD if mode is Mode.WALK else Movement.FLY
    if (movement not in capabilities.movement_types or
            capabilities.speed(mode) is None or capabilities.acceleration(mode) is None):
        counters["primitive_capability_rejects"]=counters.get(
            "primitive_capability_rejects",0)+1
        return []
    step=max(.10,float(getattr(request,"primitive_step_m",.40)))
    max_detour=max(step,float(getattr(request,"primitive_max_detour_m",1.20)))
    max_expansions=max(1,int(getattr(request,"primitive_max_expansions",1600)))
    max_candidates=max(1,int(getattr(request,"primitive_max_candidates",4)))
    start_pose=request.confirmed_pose
    goal_pose=request.ticket.target
    start,goal=start_pose.xyz(),goal_pose.xyz()
    direct=sub(goal,start); direct_length=norm(direct)
    if direct_length<=1e-9:
        return []
    direction=scale(direct,1/direct_length)
    speed=capabilities.speed(mode) or 0.
    accel=capabilities.acceleration(mode) or 0.
    rotate=capabilities.can_rotate and Movement.ROTATE in capabilities.movement_types
    yaw_rate=capabilities.yaw_rate(mode) or 0.
    horizontal_sq=direct[0]*direct[0]+direct[1]*direct[1]
    if mode is Mode.WALK:
        actions=tuple((dx,dy,0) for dx,dy in product((-1,0,1),repeat=2)
                      if dx or dy)
        connector_limit=step*1.25
    else:
        actions=tuple((dx,dy,dz) for dx,dy,dz in product((-1,0,1),repeat=3)
                      if dx or dy or dz)
        connector_limit=step*1.5

    @lru_cache(maxsize=4096)
    def grid_point(ix,iy,iz):
        x=start[0]+ix*step
        y=start[1]+iy*step
        if mode is Mode.WALK:
            progress=(0.0 if horizontal_sq<=1e-12 else
                      min(1.0,max(0.0,((x-start[0])*direct[0]+
                                       (y-start[1])*direct[1])/horizontal_sq)))
            z=start[2]+progress*(goal[2]-start[2])
        else:
            z=start[2]+iz*step
        return (x,y,z)

    def point_for(state):
        return grid_point(*state[:3])

    @lru_cache(maxsize=4096)
    def within_tube(point):
        delta=sub(point,start)
        progress=dot(delta,direction)
        if progress < -step or progress > direct_length+step:
            return False
        nearest=add(start,scale(direction,progress))
        return distance(point,nearest)<=max_detour+1e-9

    def direction_yaw(dx,dy,current_yaw):
        return current_yaw if math.hypot(dx,dy)<=1e-12 else math.atan2(dy,dx)

    action_headings=tuple((dx,dy,dz,None if dx==dy==0 else math.atan2(dy,dx))
                          for dx,dy,dz in actions)

    # Evidence and capabilities are immutable for this search. Static sweeps
    # do not depend on arrival time; dynamic sweeps retain their exact times.
    time_dependent = bool(request.evidence.dynamic_tracks) or any(
        box.source_id == "untracked_dynamic" for box in request.evidence.unknown_regions)
    sweep_cache = {}
    body = capabilities.robot_geometry.for_mode(mode) if capabilities.robot_geometry is not None else None
    sweep_reuse = SweepEvidenceCache(request.evidence, body) if body is not None else None

    def checked_sweep(a, b, duration, start_s):
        key = (a, b, duration, start_s) if time_dependent else (a, b)
        if key in sweep_cache:
            counters["primitive_sweep_cache_hits"] = counters.get("primitive_sweep_cache_hits", 0) + 1
            return sweep_cache[key]
        if sweep_reuse is None:
            result = segment_evidence_safe(a, b, duration, request.evidence,
                                           capabilities, counters, start_s=start_s)
        else:
            result = segment_evidence_safe(a, b, duration, request.evidence,
                                           capabilities, counters, start_s=start_s, sweep_reuse=sweep_reuse)
        if len(sweep_cache) < 4096:
            sweep_cache[key] = result
        return result

    def safe_connector(source_pose, end_xyz, elapsed_s):
        dx,dy,dz=(q-p for p,q in zip(source_pose.xyz(),end_xyz))
        dist=math.sqrt(dx*dx+dy*dy+dz*dz)
        if dist<=1e-9:
            return True
        if speed<=0 or accel<=0:
            return False
        duration=max(dist/speed,2.0*math.sqrt(dist/accel))
        yaw=direction_yaw(dx,dy,source_pose.yaw_rad)
        turn=abs(_delta_yaw(source_pose.yaw_rad,yaw))
        turn_time=(turn/yaw_rate if rotate and turn>1e-8 and yaw_rate>0 else 0.0)
        if rotate and turn>1e-8 and yaw_rate<=0:
            return False
        translation_source = source_pose
        if rotate and turn_time>0:
            turned=Pose(source_pose.x_m,source_pose.y_m,source_pose.z_m,yaw,mode)
            if not checked_sweep(source_pose,turned,turn_time,
                                 request.evidence.sensor_tick+elapsed_s):
                counters["primitive_edges_rejected"]=counters.get(
                    "primitive_edges_rejected",0)+1
                return False
            translation_source = turned
        endpoint=Pose(*end_xyz,yaw,mode)
        counters["primitive_edges_checked"]=counters.get("primitive_edges_checked",0)+1
        return checked_sweep(translation_source,endpoint,duration,
                             request.evidence.sensor_tick+elapsed_s+turn_time)

    # A state includes discrete position and incoming horizontal heading. This
    # preserves distinct turning states while keeping the search finite.
    root=(0,0,0,start_pose.yaw_rad)
    frontier=[]
    serial=0
    heapq.heappush(frontier,(direct_length,0.0,serial,root))
    best_cost={root:0.0}
    elapsed={root:0.0}
    parents={root:None}
    popped=0
    paths=[]
    seen_paths=set()
    goal_states=set()
    while frontier and popped<max_expansions and len(paths)<max_candidates:
        _,cost,_,state=heapq.heappop(frontier)
        if cost>best_cost.get(state,math.inf)+1e-10:
            continue
        popped+=1
        counters["primitive_state_expansions"]=counters.get(
            "primitive_state_expansions",0)+1
        xyz=point_for(state)
        yaw=state[3]
        current=Pose(*xyz,yaw,mode)
        connector=distance(xyz,goal)
        if connector<=connector_limit+1e-9 and connector>1e-8:
            if safe_connector(current,goal,elapsed[state]):
                chain=[]
                cursor=state
                while cursor is not None:
                    chain.append(point_for(cursor))
                    cursor=parents[cursor]
                chain.reverse()
                candidate=tuple(_remove_duplicates((*chain,goal)))
                key=tuple(tuple(round(value,8) for value in point) for point in candidate)
                if key not in seen_paths:
                    seen_paths.add(key)
                    paths.append(candidate)
                    goal_states.add(state)
                    counters["primitive_goal_candidates"]=counters.get(
                        "primitive_goal_candidates",0)+1
                    counters["primitive_output_paths"]=counters.get(
                        "primitive_output_paths",0)+1
        for dx,dy,dz,heading in action_headings:
            nxt=(state[0]+dx,state[1]+dy,state[2]+dz,0)
            point=point_for(nxt)
            if not within_tube(point):
                continue
            old_point=xyz
            length=distance(old_point,point)
            if length<=1e-9:
                continue
            next_yaw=yaw if heading is None else heading
            nxt=(nxt[0],nxt[1],nxt[2],next_yaw)
            # The search keeps one geometric-cost label per state. Reject
            # dominated labels before repeating swept-volume validation.
            next_cost=cost+length
            if next_cost+1e-10>=best_cost.get(nxt,math.inf):
                counters["primitive_dominated_edges"] = counters.get("primitive_dominated_edges", 0) + 1
                continue
            duration=max(length/(speed or 1e-9),2.0*math.sqrt(length/(accel or 1e-9)))
            turn=abs(_delta_yaw(yaw,next_yaw))
            turn_time=0.0
            if rotate and turn>1e-8:
                if yaw_rate<=0:
                    counters["primitive_edges_rejected"]=counters.get(
                        "primitive_edges_rejected",0)+1
                    continue
                turn_time=turn/yaw_rate
                turned=Pose(*old_point,next_yaw,mode)
                if not checked_sweep(current,turned,turn_time,
                                     request.evidence.sensor_tick+elapsed[state]):
                    counters["primitive_edges_checked"]=counters.get(
                                               "primitive_edges_checked",0)+1
                    counters["primitive_edges_rejected"]=counters.get(
                        "primitive_edges_rejected",0)+1
                    continue
            endpoint=Pose(*point,next_yaw,mode)
            counters["primitive_edges_checked"]=counters.get(
                "primitive_edges_checked",0)+1
            if not checked_sweep(
                    (Pose(*old_point,yaw,mode) if not rotate else Pose(*old_point,next_yaw,mode)),
                    endpoint,duration,request.evidence.sensor_tick+elapsed[state]+turn_time):
                counters["primitive_edges_rejected"]=counters.get(
                    "primitive_edges_rejected",0)+1
                continue
            # Geometric search order only. Complete candidate selection and
            # movement pricing remain the upstream V5 quote's responsibility.
            best_cost[nxt]=next_cost
            elapsed[nxt]=elapsed[state]+turn_time+duration
            parents[nxt]=state
            serial+=1
            heuristic=distance(point,goal)
            heapq.heappush(frontier,(next_cost+heuristic,next_cost,serial,nxt))
            counters["primitive_heap_pushes"]=counters.get(
                "primitive_heap_pushes",0)+1
    counters["primitive_expansion_limit_hits"]=counters.get(
        "primitive_expansion_limit_hits",0)+(1 if frontier and popped>=max_expansions else 0)
    return paths


def _teb_objective(points, request, counters):
    """Geometric elastic-band objective: length, bend and observed clearance.

    This is a geometric elastic-band optimizer, not a timed elastic-band or
    time-expanded graph search. It does not claim equivalence to ROS TEB.
    """
    length = sum(distance(a, b) for a, b in zip(points, points[1:]))
    bend = 0.0
    for a, b, c in zip(points, points[1:], points[2:]):
        u, v = sub(b, a), sub(c, b)
        bend += norm2(sub(scale(u, 1/max(norm(u), 1e-9)), scale(v, 1/max(norm(v), 1e-9))))
    clearance = 0.0
    for obstacle in request.evidence.observed_obstacles:
        for a, b in zip(points, points[1:]):
            counters["teb_obstacle_terms"] = counters.get("teb_obstacle_terms", 0) + 1
            d = math.sqrt(segment_box_distance_sq(a, b, obstacle))
            if d < .5:
                clearance += (.5-d)**2
    # Unitless smoothness terms guide optimization; V5 remains the sole price.
    return length + .12*bend + 4.0*clearance


def teb_paths(request, counters):
    seeds = deterministic_sample_paths(request, request.capabilities, counters)
    if not seeds:
        return []
    optimized = []
    for seed in seeds[:16]:
        points = [tuple(p) for p in seed]
        current = _teb_objective(points, request, counters)
        step = .20
        for iteration in range(getattr(request,"teb_iterations",18)):
            counters["teb_iterations"] = counters.get("teb_iterations", 0) + 1
            changed = False
            for i in range(1, len(points)-1):
                original = points[i]
                for delta in ((step,0,0),(-step,0,0),(0,step,0),(0,-step,0),
                              (0,0,step),(0,0,-step)):
                    trial = list(points); trial[i] = add(original, delta)
                    value = _teb_objective(trial, request, counters)
                    if value + 1e-12 < current:
                        points, current, changed = trial, value, True
            if not changed:
                step *= .5
                if step < .0125:
                    break
        counters["teb_bands"] = counters.get("teb_bands", 0) + 1
        optimized.append(tuple(points))
    return optimized


def _cross(a, b): return a[0]*b[1]-a[1]*b[0]


def _orca_line(position, self_velocity, other_position, other_velocity,
               combined_radius, horizon, responsibility, timestep, counters):
    rel_pos = sub(other_position, position)
    rel_vel = sub(self_velocity, other_velocity)
    dist_sq, radius_sq = norm2(rel_pos), combined_radius*combined_radius
    if dist_sq > radius_sq:
        inv_h = 1.0 / horizon
        w = sub(rel_vel, scale(rel_pos, inv_h))
        w2 = norm2(w); dot1 = dot(w, rel_pos)
        if dot1 < 0.0 and dot1*dot1 > radius_sq*w2:
            wl = math.sqrt(w2)
            unit = scale(w, 1/max(wl, 1e-12))
            direction = (unit[1], -unit[0])
            correction = scale(unit, combined_radius*inv_h-wl)
        else:
            leg = math.sqrt(max(0.0, dist_sq-radius_sq))
            if _cross(rel_pos, w) > 0.0:
                direction = ((rel_pos[0]*leg-rel_pos[1]*combined_radius)/dist_sq,
                             (rel_pos[0]*combined_radius+rel_pos[1]*leg)/dist_sq)
            else:
                direction = (-(rel_pos[0]*leg+rel_pos[1]*combined_radius)/dist_sq,
                             -(-rel_pos[0]*combined_radius+rel_pos[1]*leg)/dist_sq)
            correction = sub(scale(direction, dot(rel_vel, direction)), rel_vel)
    else:
        inv_dt = 1.0 / max(timestep, 1e-6)
        w = sub(rel_vel, scale(rel_pos, inv_dt))
        wl = norm(w)
        unit = scale(w, 1/max(wl, 1e-12))
        direction = (unit[1], -unit[0])
        correction = scale(unit, combined_radius*inv_dt-wl)
    counters["orca_constraints"] = counters.get("orca_constraints", 0) + 1
    line_point = add(self_velocity, scale(correction, responsibility))
    return line_point, direction


def _line_feasible(v, line):
    point, direction = line
    return _cross(direction, sub(v, point)) >= -1e-9


def _intersection(a, b):
    det = _cross(a[1], b[1])
    if abs(det) < 1e-12:
        return None
    t = _cross(sub(b[0], a[0]), b[1]) / det
    return add(a[0], scale(a[1], t))


def _vo_candidate_clear_3d(start, own_velocity, horizon, track, now, radius, counters):
    """Check one 3D velocity-obstacle horizon against an observed track."""
    if track.valid_through_tick < now + horizon:
        return False
    other_start = add(track.position, scale(track.velocity_mps,
        now-track.observed_at_tick))
    relative_position = sub(other_start, start)
    relative_velocity = sub(track.velocity_mps, own_velocity)
    speed_sq = norm2(relative_velocity)
    closest_t = (0.0 if speed_sq <= 1e-12 else
        min(horizon, max(0.0, -dot(relative_position, relative_velocity)/speed_sq)))
    closest = add(relative_position, scale(relative_velocity, closest_t))
    uncertainty = (track.uncertainty_m +
        track.velocity_uncertainty_mps*horizon +
        .5*track.acceleration_uncertainty_mps2*horizon*horizon)
    counters["vo_flight_track_constraints"] = counters.get("vo_flight_track_constraints", 0) + 1
    return norm2(closest) > (radius + track.radius_m + uncertainty)**2


def orca_paths(request, counters):
    """2D ORCA half-plane constraints plus full 3D swept-path revalidation.

    Static observed boxes use full avoidance responsibility; moving tracks use
    reciprocal half responsibility. The output is a set of short velocity
    choices joined to the selected edge target, never a global route.
    """
    start, goal = request.confirmed_pose.xyz(), request.ticket.target.xyz()
    mode = request.confirmed_pose.mode
    if mode is not Mode.WALK:
        # Deterministic 3D velocity-obstacle candidates for a selected FLY edge.
        # Directed transitions and capability checks remain owned by the common
        # trajectory builder and Motion Control contract.
        speed = request.capabilities.speed(mode) or 0.0
        delta = sub(request.ticket.target.xyz(), start)
        length = norm(delta)
        if speed <= 0 or length <= 1e-9:
            return deterministic_sample_paths(request, request.capabilities, counters)
        preferred = scale(delta, speed/length)
        horizon = min(.75, max(.20, length/(2*speed)))
        directions = []
        for x in (-1, 0, 1):
            for y in (-1, 0, 1):
                for z in (-1, 0, 1):
                    vector = (float(x), float(y), float(z))
                    magnitude = norm(vector)
                    if magnitude > 0:
                        directions.append(scale(vector, speed/magnitude))
        candidates = [preferred, *directions]
        if request.capabilities.can_hover:
            candidates.append((0.0, 0.0, 0.0))
        radius = (request.capabilities.radius(mode) or 0.0) + max(
            request.evidence.localization_sigma_m)
        feasible = []
        for velocity in candidates:
            counters["vo_flight_velocity_checks"] = counters.get(
                "vo_flight_velocity_checks", 0) + 1
            if all(_vo_candidate_clear_3d(start, velocity, horizon, track,
                    request.evidence.sensor_tick, radius, counters)
                    for track in request.evidence.dynamic_tracks):
                feasible.append(velocity)
        feasible.sort(key=lambda v: (norm2(sub(v, preferred)), v))
        paths = []
        for velocity in feasible:
            point = add(start, scale(velocity, horizon))
            if distance(point, start) > 1e-6:
                paths.append((start, point, request.ticket.target.xyz()))
        paths.extend(deterministic_sample_paths(request, request.capabilities, counters))
        return paths
    speed = request.capabilities.speed(mode) or 0.0
    if speed <= 0:
        return []
    delta = (goal[0]-start[0], goal[1]-start[1])
    length = math.hypot(*delta)
    if length <= 1e-9:
        return []
    preferred = (speed*delta[0]/length, speed*delta[1]/length)
    own = (0.0, 0.0)
    constraints = []
    radius = request.capabilities.radius(mode) or 0.0
    horizon = getattr(request,"orca_horizon_s",2.0)
    for box in request.evidence.observed_obstacles:
        center = ((box.low[0]+box.high[0])/2, (box.low[1]+box.high[1])/2)
        half_diag = math.hypot((box.high[0]-box.low[0])/2,
                               (box.high[1]-box.low[1])/2)
        constraints.append(_orca_line(start[:2], own, center, (0.0,0.0),
                                      radius+half_diag+max(request.evidence.localization_sigma_m),
                                      horizon, 1.0, .25, counters))
    for track in request.evidence.dynamic_tracks:
        center = (track.position[0], track.position[1])
        velocity = (track.velocity_mps[0], track.velocity_mps[1])
        constraints.append(_orca_line(start[:2], own, center, velocity,
                                      radius+track.radius_m+track.uncertainty_m,
                                      horizon, .5, .25, counters))
    candidates = [preferred]
    for line in constraints:
        point, direction = line
        t = dot(sub(preferred, point), direction)
        candidates.append(add(point, scale(direction, t)))
    for i in range(len(constraints)):
        for j in range(i+1, len(constraints)):
            if point := _intersection(constraints[i], constraints[j]):
                candidates.append(point)
    for i in range(32):
        angle = math.tau*i/32
        candidates.append((speed*math.cos(angle), speed*math.sin(angle)))
    feasible = []
    for velocity in candidates:
        counters["orca_velocity_checks"] = counters.get("orca_velocity_checks", 0) + 1
        if norm(velocity) <= speed+1e-9 and all(_line_feasible(velocity, line) for line in constraints):
            feasible.append(velocity)
    feasible.sort(key=lambda v: (norm2(sub(v, preferred)), v[0], v[1]))
    paths = []
    horizon_step = min(.75, max(.20, length/(2*speed)))
    for vx, vy in feasible[:10]:
        point = (start[0]+vx*horizon_step, start[1]+vy*horizon_step, start[2])
        if distance(point, start) > 1e-6:
            paths.append((start, point, goal))
    # A velocity-obstacle cone can remain infeasible for an already-overlapping
    # static obstacle. Add its geometric tangent escapes, then keep only paths
    # that pass the same full swept-volume validator used by every arm.
    tangent_paths = deterministic_sample_paths(request, request.capabilities, counters)
    counters["orca_tangent_candidates"] = counters.get("orca_tangent_candidates", 0) + len(tangent_paths)
    paths.extend(tangent_paths)
    return paths


def dwa_paths(request, counters):
    """Dynamic Window Approach over speed and yaw-rate controls for one handoff."""
    start, goal = request.confirmed_pose, request.ticket.target
    mode = start.mode
    speed_max = request.capabilities.speed(mode) or 0.0
    accel = request.capabilities.acceleration(mode) or 0.0
    yaw_max = request.capabilities.yaw_rate(mode) or 0.0
    if speed_max <= 0 or accel < 0:
        return []
    # Provider capabilities bound the dynamic window; no assumed stopping or reverse.
    speed_levels = sorted({speed_max, max(0.0, speed_max-.5*accel), max(0.0, speed_max-accel)})
    yaw_levels = sorted({-yaw_max, 0.0, yaw_max})
    horizon, steps = getattr(request,"dwa_horizon_s",.9), getattr(request,"dwa_steps",9)
    paths = []
    for velocity, yaw_rate in product(speed_levels, yaw_levels):
        if velocity <= 0 and not request.capabilities.can_stop:
            continue
        if mode is Mode.FLY:
            paths.extend(deterministic_sample_paths(request, request.capabilities, counters)[:8])
            break
        points = [start.xyz()]
        x, y, yaw = start.x_m, start.y_m, start.yaw_rad
        dt = horizon/steps
        for _ in range(steps):
            yaw = math.remainder(yaw+yaw_rate*dt, math.tau)
            x += velocity*math.cos(yaw)*dt
            y += velocity*math.sin(yaw)*dt
            points.append((x,y,start.z_m))
            counters["dwa_simulated_steps"] = counters.get("dwa_simulated_steps", 0) + 1
        points.append(goal.xyz())
        counters["dwa_controls"] = counters.get("dwa_controls", 0) + 1
        paths.append(tuple(points))
    if request.capabilities.can_rotate:
        # The dynamic window includes zero translational velocity with bounded
        # angular velocity. Turn-then-translate candidates are included when
        # the provider reports pivot capability; final paths are still checked
        # as complete trajectories and ranked only by the V5 quote provider.
        turn_paths = deterministic_sample_paths(request, request.capabilities, counters)
        counters["dwa_turn_then_translate"] = counters.get("dwa_turn_then_translate", 0) + len(turn_paths)
        paths.extend(turn_paths)
    return paths


def hybrid_portfolio_paths(request, capabilities, counters):
    """Collect bounded candidates from every available local strategy.

    Dynamic evidence prioritizes VO and window methods for generation; static
    or unknown evidence prioritizes elastic-band and geometric samples. All
    generated paths remain in the candidate pool and compete only after full
    evidence validation through the unchanged V5 quote provider.
    """
    if request.evidence.dynamic_tracks:
        order=("orca_vo","dynamic_window","teb_style_elastic_band",
               "deterministic_trajectory_sampling")
    elif request.evidence.observed_obstacles:
        order=("teb_style_elastic_band","deterministic_trajectory_sampling",
               "orca_vo","dynamic_window")
    else:
        order=("deterministic_trajectory_sampling","dynamic_window",
               "teb_style_elastic_band","orca_vo")
    factories={
        "teb_style_elastic_band":lambda:teb_paths(request,counters),
        "deterministic_trajectory_sampling":lambda:deterministic_sample_paths(
            request,capabilities,counters),
        "orca_vo":lambda:orca_paths(request,counters),
        "dynamic_window":lambda:dwa_paths(request,counters),
    }
    result=[]; seen=set()
    for name in order:
        generated=factories[name]()
        counters["hybrid_generator_calls"]=counters.get("hybrid_generator_calls",0)+1
        counters[f"hybrid_{name}_paths"]=counters.get(f"hybrid_{name}_paths",0)+len(generated)
        for path in generated:
            key=tuple(tuple(round(value,9) for value in point) for point in path)
            if key in seen:
                counters["hybrid_duplicate_paths"]=counters.get("hybrid_duplicate_paths",0)+1
                continue
            seen.add(key); result.append(path)
    counters["hybrid_unique_paths"]=counters.get("hybrid_unique_paths",0)+len(result)
    return result


def adaptive_strategy_order(request):
    """Choose a deterministic evidence- and mode-conditioned strategy order."""
    dynamic=bool(request.evidence.dynamic_tracks)
    static=bool(request.evidence.observed_obstacles)
    if request.confirmed_pose.mode is Mode.FLY:
        if dynamic:
            return ("orca_vo","deterministic_trajectory_sampling",
                    "dynamic_window","teb_style_elastic_band")
        if static:
            return ("orca_vo","deterministic_trajectory_sampling",
                    "teb_style_elastic_band","dynamic_window")
        return ("deterministic_trajectory_sampling","orca_vo",
                "teb_style_elastic_band","dynamic_window")
    if dynamic:
        return ("orca_vo","dynamic_window","teb_style_elastic_band",
                "deterministic_trajectory_sampling")
    if static:
        return ("teb_style_elastic_band","deterministic_trajectory_sampling",
                "dynamic_window","orca_vo")
    return ("deterministic_trajectory_sampling","teb_style_elastic_band",
            "dynamic_window","orca_vo")


def strategy_paths(name, request, capabilities, counters):
    """Generate candidates for one named strategy."""
    if name=="teb_style_elastic_band":
        return teb_paths(request,counters)
    if name=="deterministic_trajectory_sampling":
        return deterministic_sample_paths(request,capabilities,counters)
    if name=="continuous_trajectory_sampling":
        return continuous_sample_paths(request,capabilities,counters)
    if name=="motion_primitive_search":
        return motion_primitive_paths(request,capabilities,counters)
    if name=="receding_horizon_kinematic_mpc":
        return receding_horizon_kinematic_mpc_paths(request,capabilities,counters)
    if name=="orca_vo":
        return orca_paths(request,counters)
    if name=="dynamic_window":
        return dwa_paths(request,counters)
    raise ValueError(f"unknown local strategy: {name}")


def _mpc_segment_duration(a, b, capabilities, mode, floor_s):
    """Conservative capability-bounded time for one predicted model segment."""
    length=distance(a.xyz(),b.xyz())
    speed=capabilities.speed(mode) or 0.0
    acceleration=capabilities.acceleration(mode) or 0.0
    yaw_rate=capabilities.yaw_rate(mode) or 0.0
    if speed<=0 or acceleration<=0:
        return math.inf
    duration=max(floor_s,length/speed,2.0*math.sqrt(length/acceleration))
    yaw=abs(_delta_yaw(a.yaw_rad,b.yaw_rad))
    if yaw>1e-9:
        if yaw_rate<=0:
            return math.inf
        duration=max(duration,yaw/yaw_rate)
    return duration


def _mpc_controls(mode, limits, capabilities, target_direction):
    """Small bounded control alphabet for deterministic MPC beam expansion."""
    controls=[]
    if mode is Mode.WALK:
        accel_values=(0.0,limits.max_acceleration_mps2)
        if capabilities.can_reverse:
            accel_values=(-limits.max_acceleration_mps2,)+accel_values
        yaw_values=((-limits.max_yaw_rate_radps,0.0,limits.max_yaw_rate_radps)
                    if limits.max_yaw_rate_radps>0 else (0.0,))
        for acceleration in accel_values:
            for yaw_rate in yaw_values:
                controls.append(MotionControlInput((acceleration,0.0,0.0),yaw_rate))
    else:
        # Axes, diagonals and zero form a deterministic, bounded 3D alphabet.
        directions=[(x,y,z) for x in (-1,0,1) for y in (-1,0,1)
                    for z in (-1,0,1) if (x,y,z)!=(0,0,0)]
        yaw_values=((-limits.max_yaw_rate_radps,0.0,limits.max_yaw_rate_radps)
                    if limits.max_yaw_rate_radps>0 else (0.0,))
        accel=limits.max_acceleration_mps2
        for direction in directions:
            magnitude=math.sqrt(sum(x*x for x in direction))
            vector=tuple(accel*x/magnitude for x in direction)
            for yaw_rate in yaw_values:
                controls.append(MotionControlInput(vector,yaw_rate))
        controls.append(MotionControlInput((0.0,0.0,0.0),0.0))
    return tuple(controls)


def receding_horizon_kinematic_mpc_paths(request, capabilities, counters):
    """Generate first-step actions from bounded synthetic kinematic MPC rollouts.

    The provider predicts each control sequence from the confirmed pose. A
    deterministic beam search keeps distinct first actions by terminal distance
    at the model horizon. Its objective only creates a bounded proposal set;
    all proposed action trajectories pass the common full-evidence gate and
    exact V5 quote/ranking before Motion Control authorization.
    """
    counters["mpc_search_calls"]=counters.get("mpc_search_calls",0)+1
    ticket=request.ticket
    mode=ticket.source.mode
    if (ticket.movement in (Movement.TAKEOFF,Movement.LAND,Movement.ROTATE) or
            mode not in capabilities.modes):
        counters["mpc_capability_rejects"]=counters.get("mpc_capability_rejects",0)+1
        return []
    provider=getattr(request,"motion_model_provider",None)
    if provider is None:
        counters["mpc_provider_missing"]=counters.get("mpc_provider_missing",0)+1
        return []
    if (Movement.FORWARD if mode is Mode.WALK else Movement.FLY) not in capabilities.movement_types:
        counters["mpc_capability_rejects"]=counters.get("mpc_capability_rejects",0)+1
        return []
    variant=str(getattr(request,"mpc_model_variant","nominal"))
    try:
        limits=provider.limits(mode,capabilities,variant)
    except (ValueError,TypeError):
        counters["mpc_model_variant_rejects"]=counters.get("mpc_model_variant_rejects",0)+1
        return []
    if limits.max_speed_mps<=0 or limits.max_acceleration_mps2<=0:
        counters["mpc_capability_rejects"]=counters.get("mpc_capability_rejects",0)+1
        return []
    dt=max(.10,float(getattr(request,"mpc_dt_s",1.2)))
    horizon=max(1,int(getattr(request,"mpc_horizon_steps",6)))
    beam_width=max(1,int(getattr(request,"mpc_beam_width",18)))
    output_limit=max(1,int(getattr(request,"mpc_output_candidates",8)))
    alphabet=_mpc_controls(mode,limits,capabilities,
                           sub(ticket.target.xyz(),ticket.source.xyz()))
    counters["mpc_control_alphabet_size"]=counters.get(
        "mpc_control_alphabet_size",0)+len(alphabet)
    # Each beam item is a control sequence and its provider-authored prediction.
    beam=[((),None,0.0)]
    best_safe_beam=[]
    for depth in range(1,horizon+1):
        expanded=[]
        for controls,previous,unused in beam:
            for control in alphabet:
                sequence=controls+(control,)
                counters["mpc_control_sequences"]=counters.get(
                    "mpc_control_sequences",0)+1
                counters["mpc_model_rollouts"]=counters.get(
                    "mpc_model_rollouts",0)+1
                try:
                    prediction=provider.rollout(ticket,capabilities,sequence,
                                                dt_s=dt,variant=variant)
                except (ValueError,TypeError):
                    counters["mpc_model_rejects"]=counters.get("mpc_model_rejects",0)+1
                    continue
                counters["mpc_model_steps"]=counters.get("mpc_model_steps",0)+len(sequence)
                if prediction.parent_ticket != ticket:
                    counters["mpc_ticket_binding_rejects"]=counters.get(
                        "mpc_ticket_binding_rejects",0)+1
                    continue
                prior=prediction.poses[-2]
                predicted=prediction.poses[-1]
                duration=_mpc_segment_duration(prior,predicted,capabilities,mode,dt)
                if not math.isfinite(duration):
                    counters["mpc_capability_rejects"]=counters.get(
                        "mpc_capability_rejects",0)+1
                    continue
                start_s=(request.evidence.sensor_tick+
                         math.fsum(_mpc_segment_duration(a,b,capabilities,mode,dt)
                             for a,b in zip(prediction.poses[:-2],
                                            prediction.poses[1:-1])))
                counters["mpc_rollout_swept_checks"]=counters.get(
                    "mpc_rollout_swept_checks",0)+1
                if not segment_evidence_safe(prior,predicted,duration,request.evidence,
                        capabilities,counters,start_s=start_s):
                    counters["mpc_rollout_swept_rejects"]=counters.get(
                        "mpc_rollout_swept_rejects",0)+1
                    continue
                traveled=math.fsum(distance(a.xyz(),b.xyz())
                                   for a,b in zip(prediction.poses,prediction.poses[1:]))
                terminal_distance=distance(predicted.xyz(),ticket.target.xyz())
                objective=(terminal_distance,traveled)
                first=prediction.poses[1]
                first_key=tuple(round(value,5) for value in
                                (*first.xyz(),first.yaw_rad))
                counters["mpc_terminal_evaluations"]=counters.get(
                    "mpc_terminal_evaluations",0)+1
                expanded.append((sequence,prediction,objective,first_key))
        if not expanded:
            counters["mpc_horizon_truncated"]=counters.get(
                "mpc_horizon_truncated",0)+1
            break
        # Keep the best horizon continuation per distinct first control effect;
        # exact submitted actions are still ranked later by V5.
        distinct={}
        for item in sorted(expanded,key=lambda value:(value[2][0],value[2][1],value[3])):
            distinct.setdefault(item[3],item)
        beam=[(item[0],item[1],item[2]) for item in
              sorted(distinct.values(),key=lambda value:(value[2][0],value[2][1],value[3]))
              [:beam_width]]
        counters["mpc_beam_states_retained"]=counters.get(
            "mpc_beam_states_retained",0)+len(beam)
        best_safe_beam=list(beam)
    beam=best_safe_beam
    candidates=[]
    seen=set()
    for controls,prediction,objective in sorted(
            beam,key=lambda value:(value[2][0],value[2][1])):
        first=prediction.poses[1]
        try:
            # Execute the first predicted sample only. This prefix is
            # deliberately incomplete with respect to the original ticket;
            # feedback causes a fresh observation and a new ticket/horizon.
            duration=prediction.sample_times_s[1]
            if distance(ticket.source.xyz(),first.xyz())<=1e-9:
                turn=abs(_delta_yaw(ticket.source.yaw_rad,first.yaw_rad))
                if (turn<=1e-9 or not capabilities.can_rotate or
                        Movement.ROTATE not in capabilities.movement_types):
                    counters["mpc_empty_first_actions"]=counters.get(
                        "mpc_empty_first_actions",0)+1
                    continue
                trajectory=Trajectory((ticket.source,first),(duration,),
                                      (Movement.ROTATE,),ticket)
            else:
                movement=Movement.FORWARD if mode is Mode.WALK else Movement.FLY
                trajectory=Trajectory((ticket.source,first),(duration,),
                                      (movement,),ticket)
        except ValueError:
            counters["mpc_candidate_conversion_rejects"]=counters.get(
                "mpc_candidate_conversion_rejects",0)+1
            continue
        key=trajectory_digest(trajectory)
        if key in seen:
            counters["mpc_duplicate_first_actions"]=counters.get(
                "mpc_duplicate_first_actions",0)+1
            continue
        seen.add(key)
        counters["mpc_first_action_candidates"]=counters.get(
            "mpc_first_action_candidates",0)+1
        candidates.append(trajectory)
        if len(candidates)>=output_limit:
            break
    return candidates


def _reobserve_prefixes(paths, ticket, capabilities, counters, *, step_m: float = 0.25):
    """Return safe, stoppable prefixes so the caller can refresh evidence.

    A prefix is an execution outcome, never an assertion that the remaining
    route is clear. It is available only when Motion Control explicitly says
    the platform can stop. The complete swept prefix is still checked by the
    normal evidence gate before authorization.
    """
    if not capabilities.can_stop:
        return []
    prefixes = []
    seen = set()
    for route_index, route in enumerate(paths):
        points = _remove_duplicates(route)
        if len(points) < 2:
            continue
        walked = [points[0]]
        for a, b in zip(points, points[1:]):
            length = distance(a, b)
            steps = max(1, math.ceil(length / step_m))
            for i in range(1, steps + 1):
                t = i / steps
                point = tuple(x + t * (y - x) for x, y in zip(a, b))
                key = tuple(round(v, 8) for v in point)
                if key in seen:
                    continue
                seen.add(key)
                if distance(point, ticket.target.xyz()) <= 1e-6:
                    continue
                candidate = tuple(walked + [point])
                try:
                    trajectory = trajectory_from_path(candidate, ticket, capabilities,
                                                       counters, complete=False)
                except ValueError:
                    continue
                prefixes.append((route_index, trajectory, sum(distance(x.xyz(),y.xyz())
                    for x,y in zip(trajectory.poses,trajectory.poses[1:]))))
                counters["reobserve_prefix_candidates"] = counters.get(
                    "reobserve_prefix_candidates", 0) + 1
            walked.append(b)
    return prefixes


def _reobserve_rotations(paths, ticket, capabilities, counters, evidence):
    """Turn in place toward a candidate corridor, then require fresh sensing."""
    if (not capabilities.can_stop or not capabilities.can_rotate or
            Movement.ROTATE not in capabilities.movement_types):
        return []
    # A full-circle sensor already observes every horizontal bearing at the
    # current position. A standalone turn cannot reveal a new angular sector;
    # allowing it here can win the V5 comparison as a cheap action and repeat
    # forever while an occluded region remains. Full trajectories may still
    # rotate before translating when their route requires a heading change.
    if evidence.sensor_fov_rad >= math.tau-1e-9:
        counters["reobserve_full_fov_suppressed"] = counters.get(
            "reobserve_full_fov_suppressed", 0) + 1
        return []
    omega=capabilities.yaw_rate(ticket.source.mode) or 0.0
    if omega<=0:
        return []
    targets=[]
    for route in paths:
        points=_remove_duplicates(route)
        if len(points)>=2:
            dx=points[1][0]-points[0][0]
            dy=points[1][1]-points[0][1]
            if math.hypot(dx,dy)>1e-9:
                targets.append(math.atan2(dy,dx))
    # A dropped or occluded beam can make the route unverifiable without a
    # detected obstacle to seed a geometric detour. Rotate to independent
    # views so the next observation can resolve the uncertainty.
    if evidence.unknown_regions:
        for heading in (ticket.source.yaw_rad+math.pi/2,
                        ticket.source.yaw_rad-math.pi/2,
                        ticket.source.yaw_rad+math.pi):
            targets.append(math.remainder(heading,math.tau))
        counters["reobserve_unknown_triggers"] = counters.get(
            "reobserve_unknown_triggers",0) + 1
        counters["reobserve_heading_candidates"] = counters.get(
            "reobserve_heading_candidates",0) + 3
    result=[]
    seen=set()
    for heading in targets:
        heading=math.remainder(heading,math.tau)
        if abs(math.remainder(heading-ticket.source.yaw_rad,math.tau))<1e-6:
            continue
        key=round(heading,7)
        if key in seen:
            continue
        seen.add(key)
        end=Pose(ticket.source.x_m,ticket.source.y_m,ticket.source.z_m,heading,
                 ticket.source.mode)
        angle=abs(math.remainder(heading-ticket.source.yaw_rad,math.tau))
        result.append(Trajectory((ticket.source,end),(angle/omega,),
                                 (Movement.ROTATE,),ticket))
        counters["reobserve_rotation_candidates"]=counters.get(
            "reobserve_rotation_candidates",0)+1
    return result


def _local_viewpoint_steps(ticket, capabilities, counters):
    """Bounded geometric recovery proposals near the current directed ticket.

    Endpoints are local maneuvers only. Mapping supplies any subsequent
    observations and the Global Planner retains the destination.
    """
    mode=ticket.source.mode
    if not capabilities.can_stop or (mode is Mode.FLY and not capabilities.can_hover):
        return ()
    start=ticket.source.xyz()
    radius=capabilities.radius(mode)
    if radius is None:
        return ()
    length=max(.2,min(.5,radius))
    bearing=math.atan2(ticket.target.y_m-ticket.source.y_m,
                       ticket.target.x_m-ticket.source.x_m)
    directions=[(math.cos(bearing+k*math.pi/4),math.sin(bearing+k*math.pi/4),0.)
                for k in range(8)]
    if mode is Mode.FLY:
        directions.extend(((0.,0.,1.),(0.,0.,-1.)))
    proposals=[]
    for factor in (2.,1.):
        for direction in directions:
            end=add(start,scale(direction,factor*length))
            if distance(end,ticket.target.xyz())<1e-8:
                continue
            try:
                trajectory=trajectory_from_path((start,end),ticket,capabilities,counters,complete=False)
            except ValueError:
                continue
            counters["local_viewpoint_step_candidates"]=counters.get("local_viewpoint_step_candidates",0)+1
            proposals.append(trajectory)
    return proposals


class LocalPlanner:
    """One strategy instance. The executor and quote adapter remain replaceable."""
    METHODS = ("teb_style_elastic_band", "deterministic_trajectory_sampling",
               "orca_vo", "dynamic_window", "hybrid_portfolio",
               "adaptive_switching", "global_replan_only",
               "motion_primitive_search", "continuous_trajectory_sampling",
               "primitive_then_continuous_sampling",
               "continuous_sampling_then_primitive",
               "receding_horizon_kinematic_mpc",
               "deterministic_sampling_then_primitive",
               "primitive_then_deterministic_sampling")
    M4_PARAMETERS = MappingProxyType({"reuse_segment_checks":True,
                                     "longest_prefix_first":True,
                                     "dynamic_wait_enabled":True})

    @classmethod
    def for_m4(cls, motion_control, quote_provider: CostQuoteProvider) -> LocalPlanner:
        """Use the selected shared WALK/FLY strategy with the caller's providers."""
        return cls("motion_primitive_search", motion_control, quote_provider,
                   params=cls.M4_PARAMETERS)

    def __init__(self, method: str, motion_control, quote_provider: CostQuoteProvider, *,
                 params=None, motion_model_provider: MotionModelProvider | None = None):
        if method not in self.METHODS:
            raise ValueError(f"unknown local planner method: {method}")
        self.method = method
        self.motion_control = motion_control
        self.quote_provider = quote_provider
        self.motion_model_provider=motion_model_provider
        self.params=dict(params or {})
        self._next_attempt = 1
        self.counters: dict[str, int] = {}

    def _count(self, key, n=1):
        self.counters[key] = self.counters.get(key, 0) + n

    def _price_and_authorize(self, candidates, ticket, evidence, confirmed_pose):
        """Rank candidates with V5 and try each until Motion Control accepts one."""
        priced=[]
        for trajectory,source in candidates:
            try:
                self._count("v5_quote_requests")
                quote=self.quote_provider.quote(trajectory)
                self._count("v5_priced_segments",trajectory.segment_count)
            except Exception as exc:
                return None,f"V5 quote provider unavailable: {type(exc).__name__}"
            if not math.isfinite(quote) or quote<=0:
                return None,"V5 returned invalid quote"
            priced.append((quote,trajectory_digest(trajectory),trajectory,source))
        if not priced:
            return None,None
        priced.sort(key=lambda item:(item[0],item[1]))
        self._count("candidate_quote_comparisons",max(0,len(priced)-1))
        last_reason=""
        for quote,_,trajectory,source in priced:
            self._count("authorization_queries")
            try:
                authorization=self.motion_control.authorize(
                    ticket,trajectory,evidence,confirmed_pose)
            except Exception as exc:
                self._count("authorization_provider_errors")
                return None, f"Motion Control authorization provider unavailable: {type(exc).__name__}"
            if not authorization.accepted:
                self._count("authorization_rejections")
                last_reason=authorization.reason
                continue
            attempt=self._next_attempt
            self._next_attempt+=1
            self._count("authorized_attempts")
            return {"kind":"EXECUTE","attempt_id":attempt,
                    "trajectory":trajectory,"authorization":authorization,
                    "quote_v5":quote,"source":source},None
        return None,("Motion Control rejected all safe local candidates"+
                     (f": {last_reason}" if last_reason else ""))

    def _rotation_recovery(self, ticket, evidence, capabilities, candidate_safe, confirmed_pose):
        """Try a directed alternate turn or a safe stopped escape heading."""
        if (ticket.source.mode is not Mode.WALK or Mode.FLY in capabilities.modes or not capabilities.can_rotate
                or not capabilities.modified_trajectory_authorized):
            return None, None
        turn=_delta_yaw(ticket.source.yaw_rad,ticket.target.yaw_rad)
        omega=capabilities.yaw_rate(Mode.WALK)
        if not omega or abs(turn)<=1e-8:
            return None, None
        # Every alternate turn contains the confirmed initial orientation.
        # If the current evidence cannot certify it, further rotation search
        # cannot establish a safe trajectory without a new observation.
        if not segment_evidence_safe(ticket.source,ticket.source,1e-9,evidence,capabilities,
                                     self.counters,start_s=evidence.sensor_tick):
            self._count("rotation_recovery_start_rejects")
            return None,None
        complement=turn-math.copysign(math.tau,turn)

        def rotation(delta, complete):
            count=max(1,math.ceil(abs(delta)/(math.pi*.75)))
            poses=[ticket.source]
            for i in range(1,count+1):
                yaw=math.remainder(ticket.source.yaw_rad+delta*i/count,math.tau)
                if yaw==math.pi:
                    yaw=-math.pi
                poses.append(ticket.target if complete and i==count else Pose(*ticket.source.xyz(),yaw,Mode.WALK))
            return Trajectory(tuple(poses),(abs(delta)/(count*omega),)*count,
                              (Movement.ROTATE,)*count,ticket)

        alternate=rotation(complement,True)
        if candidate_safe(alternate):
            self._count("alternate_rotation_candidates")
            decision,error=self._price_and_authorize([(alternate,"alternate_directed_rotation")],
                                                     ticket,evidence,confirmed_pose)
            if decision is not None or error:
                return decision,error
        if not capabilities.can_stop or capabilities.robot_geometry is None:
            return None,None
        body=capabilities.robot_geometry.rolling
        step=min(body.high_m[0]-body.low_m[0],body.high_m[1]-body.low_m[1])/3.
        speed,acceleration=capabilities.speed(Mode.WALK),capabilities.acceleration(Mode.WALK)
        if step<=0. or not speed or not acceleration:
            return None,None
        duration=max(step/speed,2.*math.sqrt(step/acceleration))
        candidates=[]
        # Offer only partial turns that expose a clear forward departure in
        # the same observed evidence. The departure itself is not dispatched:
        # confirmed feedback reanchors the Global Planner at the new heading.
        for arc in (turn,complement):
            for fraction in (.125,.25,.375,.5,.625,.75,.875):
                partial=rotation(arc*fraction,False)
                if not candidate_safe(partial):
                    continue
                p=partial.poses[-1]
                forward=Pose(p.x_m+step*math.cos(p.yaw_rad),p.y_m+step*math.sin(p.yaw_rad),
                             p.z_m,p.yaw_rad,Mode.WALK)
                if segment_evidence_safe(p,forward,duration,evidence,capabilities,self.counters,
                                         start_s=evidence.sensor_tick+math.fsum(partial.durations_s)):
                    candidates.append((partial,"rotation_escape_prefix"))
        self._count("rotation_escape_candidates",len(candidates))
        return self._price_and_authorize(candidates,ticket,evidence,confirmed_pose)

    def plan(self, ticket: GlobalEdgeTicket, evidence: ObservationEvidence,
             confirmed_pose: Pose, *, observation_waypoint=None):
        self._count("decisions")
        self._count("capability_queries")
        try:
            capabilities = self.motion_control.capabilities(ticket)
        except Exception as exc:
            self._count("capability_provider_errors")
            return {"kind": "GLOBAL_REPLAN",
                    "reason": f"Motion Control capability provider unavailable: {type(exc).__name__}"}
        request = SimpleNamespace()
        request.ticket, request.evidence, request.confirmed_pose = ticket, evidence, confirmed_pose
        request.capabilities = capabilities
        request.sample_offsets=tuple(self.params.get("sample_offsets",(.10,.25,.45)))
        request.teb_iterations=int(self.params.get("teb_iterations",18))
        request.orca_horizon_s=float(self.params.get("orca_horizon_s",2.0))
        request.dwa_horizon_s=float(self.params.get("dwa_horizon_s",.9))
        request.dwa_steps=int(self.params.get("dwa_steps",9))
        request.master_seed=int(self.params.get("master_seed",433455))
        request.planner_method=self.method
        request.continuous_rng_arm="continuous_trajectory_sampling"
        request.continuous_sample_count=int(self.params.get("continuous_sample_count",32))
        request.continuous_spread_m=float(self.params.get("continuous_spread_m",.65))
        request.primitive_step_m=float(self.params.get("primitive_step_m",.40))
        request.primitive_max_detour_m=float(self.params.get("primitive_max_detour_m",1.20))
        request.primitive_max_expansions=int(self.params.get("primitive_max_expansions",1600))
        request.primitive_max_candidates=int(self.params.get("primitive_max_candidates",4))
        request.motion_model_provider=self.motion_model_provider
        request.mpc_model_variant=str(self.params.get("mpc_model_variant","nominal"))
        request.mpc_dt_s=float(self.params.get("mpc_dt_s",1.2))
        request.mpc_horizon_steps=int(self.params.get("mpc_horizon_steps",6))
        request.mpc_beam_width=int(self.params.get("mpc_beam_width",18))
        request.mpc_output_candidates=int(self.params.get("mpc_output_candidates",8))
        if (ticket.graph_id != evidence.graph_id or ticket.frame_id != evidence.frame_id or
                confirmed_pose.mode != ticket.source.mode or
                distance(confirmed_pose.xyz(), ticket.source.xyz()) > 1e-6):
            return {"kind":"GLOBAL_REPLAN", "reason":"ticket, frame, evidence or confirmed pose mismatch"}
        if evidence.stale:
            return {"kind":"WAIT_FOR_EVIDENCE", "reason":"observation evidence is stale"}
        # Cache belongs to this decision and immutable input snapshot only.
        # No collision result can survive a new evidence/capability query.
        segment_cache = {} if self.params.get("reuse_segment_checks", False) else None
        def candidate_safe(trajectory):
            return trajectory_evidence_safe(trajectory, evidence, capabilities, self.counters,
                                            segment_cache=segment_cache)
        if observation_waypoint is not None:
            # This is an explicit Global Planner request to stop for Mapping
            # observations inside the local maneuvering region. The parent
            # ticket remains the actual native directed edge.
            if (ticket.movement not in (Movement.FORWARD,Movement.ROTATE) or ticket.source.mode is not Mode.WALK
                    or not capabilities.can_stop or not capabilities.modified_trajectory_authorized
                    or not capabilities.can_rotate or Mode.FLY in capabilities.modes):
                return {"kind":"GLOBAL_REPLAN","reason":"local observation maneuver is not authorized"}
            try:
                intent=observation_waypoint if isinstance(observation_waypoint,ObservationManeuverRequest) else None
                requested=((*intent.viewpoint.xyz(),intent.viewpoint.yaw_rad) if intent is not None else
                           tuple(float(x) for x in observation_waypoint))
                waypoint=requested[:3]
                if (len(requested) not in (3,4) or not all(math.isfinite(x) for x in requested)
                        or not 1e-6 < distance(ticket.source.xyz(),waypoint) <= request.primitive_max_detour_m):
                    raise ValueError("observation waypoint outside local maneuvering region")
                points=(ticket.source.xyz(),waypoint)
                if intent is not None and intent.departure is not None:
                    if (intent.viewpoint.mode is not Mode.WALK or intent.departure.mode is not Mode.WALK
                            or distance(*points)+distance(waypoint,intent.departure.xyz())>request.primitive_max_detour_m):
                        raise ValueError("observation departure outside local maneuvering region")
                    points=(*points,intent.departure.xyz())
                observation=trajectory_from_path(points,ticket,capabilities,self.counters,complete=False,
                                                 observation_translation=True)
                if len(requested)==4:
                    end=observation.poses[-1]
                    final_yaw=intent.departure.yaw_rad if intent is not None and intent.departure is not None else requested[3]
                    requested_yaw=math.remainder(final_yaw,math.tau)
                    if requested_yaw==math.pi:
                        requested_yaw=-math.pi
                    delta=_delta_yaw(end.yaw_rad,requested_yaw)
                    omega=capabilities.yaw_rate(Mode.WALK)
                    if abs(delta)>1e-8:
                        if not omega or Movement.ROTATE not in capabilities.movement_types:
                            raise ValueError("observation departure heading cannot be reached")
                        departed=Pose(*end.xyz(),requested_yaw,Mode.WALK)
                        observation=Trajectory((*observation.poses,departed),(*observation.durations_s,abs(delta)/omega),
                                               (*observation.movements,Movement.ROTATE),ticket)
            except (TypeError,ValueError):
                return {"kind":"GLOBAL_REPLAN","reason":"invalid observation waypoint"}
            if candidate_safe(observation):
                decision,error=self._price_and_authorize([(observation,"requested_observation_waypoint")],
                    ticket,evidence,confirmed_pose)
                if decision is not None:
                    return decision
                return {"kind":"GLOBAL_REPLAN","reason":error or "observation maneuver rejected"}
            return {"kind":"GLOBAL_REPLAN","reason":"requested observation maneuver lacks clear evidence"}
        try:
            direct = trajectory_from_path(_direct_path(ticket), ticket, capabilities, self.counters)
        except ValueError as exc:
            direct = None
            direct_error = str(exc)
        direct_rejection=None
        direct_safe=(direct is not None and candidate_safe(direct))
        if direct_safe:
            decision,error=self._price_and_authorize(
                [(direct,"original_directed_movement")],ticket,evidence,confirmed_pose)
            if decision is not None:
                return decision
            if not (error and error.startswith(
                    "Motion Control rejected all safe local candidates")):
                return {"kind":"GLOBAL_REPLAN","reason":error or
                        "Motion Control rejected the directed movement"}
            direct_rejection=error
        if self.method=="global_replan_only":
            if direct_rejection:
                return {"kind":"GLOBAL_REPLAN","reason":direct_rejection}
            return {"kind":"GLOBAL_REPLAN","reason":"original directed movement is unsafe"}
        if (self.method=="receding_horizon_kinematic_mpc" and
                self.motion_model_provider is None):
            self._count("mpc_provider_missing")
            return {"kind":"GLOBAL_REPLAN",
                    "reason":"receding-horizon motion-model provider is absent"}
        if self.method=="receding_horizon_kinematic_mpc" and not capabilities.can_stop:
            self._count("mpc_stop_capability_rejects")
            return {"kind":"GLOBAL_REPLAN",
                    "reason":"receding-horizon prefix requires supplied stop capability"}
        if ticket.movement is Movement.ROTATE:
            if Mode.FLY in capabilities.modes:
                return {"kind":"GLOBAL_REPLAN","reason":direct_rejection or
                        "directed transition or rotation has no local detour"}
            decision,error=self._rotation_recovery(ticket,evidence,capabilities,candidate_safe,confirmed_pose)
            if decision is not None:
                return decision
            return {"kind":"GLOBAL_REPLAN","reason":error or direct_rejection or "directed rotation has no safe recovery"}
        if ticket.movement in (Movement.TAKEOFF,Movement.LAND):
            return {"kind":"GLOBAL_REPLAN",
                    "reason":direct_rejection or
                    "directed transition or rotation has no local detour"}

        fixed_heading = ticket.source.mode is Mode.WALK and not capabilities.can_rotate
        if fixed_heading:
            # There is no alternative spatial route around a blocker without
            # steering. Keep straight prefixes, authorized waits and global fallback.
            strategies=()
            self._count("fixed_heading_detour_search_skipped")
        elif self.method=="adaptive_switching":
            strategies=adaptive_strategy_order(request)
        elif self.method=="hybrid_portfolio":
            strategies=("hybrid_portfolio",)
        elif self.method=="primitive_then_continuous_sampling":
            strategies=("motion_primitive_search","continuous_trajectory_sampling")
        elif self.method=="continuous_sampling_then_primitive":
            strategies=("continuous_trajectory_sampling","motion_primitive_search")
        elif self.method=="deterministic_sampling_then_primitive":
            strategies=("deterministic_trajectory_sampling","motion_primitive_search")
        elif self.method=="primitive_then_deterministic_sampling":
            strategies=("motion_primitive_search","deterministic_trajectory_sampling")
        else:
            strategies=(self.method,)
        ordered_fallback=self.method in (
            "primitive_then_continuous_sampling",
            "continuous_sampling_then_primitive",
            "deterministic_sampling_then_primitive",
            "primitive_then_deterministic_sampling")
        rejected_paths=[_direct_path(ticket)] if direct_rejection else []
        any_safe=False
        last_error=direct_rejection
        for strategy in strategies:
            self._count("strategy_generator_calls")
            if ordered_fallback:
                self._count("fallback_stage_calls")
            if self.method=="adaptive_switching":
                self._count("adaptive_strategy_"+strategy+"_calls")
                paths=strategy_paths(strategy,request,capabilities,self.counters)
            elif strategy=="hybrid_portfolio":
                paths=hybrid_portfolio_paths(request,capabilities,self.counters)
            else:
                paths=strategy_paths(strategy,request,capabilities,self.counters)
            candidates=[]
            for points in paths:
                try:
                    if isinstance(points,Trajectory):
                        trajectory=points
                        if trajectory.parent_ticket != ticket:
                            raise ValueError("candidate prediction is bound to a different ticket")
                    else:
                        trajectory=trajectory_from_path(points,ticket,capabilities,self.counters)
                except ValueError:
                    self._count("candidate_kinematic_rejects")
                    continue
                self._count("candidate_trajectories")
                if candidate_safe(trajectory):
                    candidates.append((trajectory,"local_alternative:"+strategy))
                else:
                    self._count("candidate_evidence_rejects")
                    rejected_paths.append(points)
            if not candidates:
                if ordered_fallback:
                    self._count("fallback_stage_empty")
                continue
            any_safe=True
            decision,error=self._price_and_authorize(
                candidates,ticket,evidence,confirmed_pose)
            if decision is not None:
                if self.method=="adaptive_switching":
                    self._count("adaptive_selected_"+strategy)
                if ordered_fallback:
                    self._count("fallback_selected_"+strategy)
                return decision
            if error and not error.startswith("Motion Control rejected all safe local candidates"):
                return {"kind":"GLOBAL_REPLAN","reason":error}
            last_error=error or last_error
            if ordered_fallback:
                self._count("fallback_stage_provider_rejected")
            if self.method!="adaptive_switching" and not ordered_fallback:
                break

        if not any_safe:
            direct_static_blocked = _direct_hits_observed_static_obstacle(direct,evidence,capabilities)
            # A safe prefix is a bounded local action that ends at a confirmed,
            # stoppable pose. New evidence is required before planning the rest.
            prefix_routes=list(rejected_paths)+[_direct_path(ticket)]
            candidates=[]
            rotations=_reobserve_rotations(prefix_routes,ticket,capabilities,
                                            self.counters,evidence)
            candidates.extend((traj,"local_rotation_to_reobserve") for traj in rotations
                              if candidate_safe(traj))
            prefixes=_reobserve_prefixes(prefix_routes,ticket,capabilities,self.counters)
            best_prefix={}
            if self.params.get("longest_prefix_first", False):
                # The previous policy validates every prefix and retains the
                # longest safe one per route. Descending stable order can
                # establish the same choice after fewer full sweep checks.
                prefixes.sort(key=lambda item: (item[0], -item[2]))
            for route_index,trajectory,progress in prefixes:
                if self.params.get("longest_prefix_first", False) and route_index in best_prefix:
                    self._count("shorter_prefix_checks_skipped")
                    continue
                if candidate_safe(trajectory):
                    if (route_index not in best_prefix or
                            progress>best_prefix[route_index][0]):
                        best_prefix[route_index]=(progress,trajectory)
            if direct_static_blocked and not fixed_heading:
                direct_path=_direct_path(ticket)
                material_deviation=max(evidence.localization_sigma_m)
                alternative_routes=[route_index for route_index in best_prefix
                    if prefix_routes[route_index] != direct_path and
                    _prefix_cross_track_deviation(best_prefix[route_index][1],direct_path)>
                    material_deviation]
                # If the ticket crosses a measured static obstacle, a shorter
                # prefix that follows that line within localization uncertainty
                # cannot improve the view. Keep certified prefixes that create
                # a resolvable cross-track viewpoint on generated detours;
                # V5 still prices and ranks every offered trajectory.
                safe_prefixes=[(best_prefix[index][1],"local_prefix_to_reobserve")
                               for index in alternative_routes]
                self._count("reobserve_static_direct_blocked")
                self._count("reobserve_alternative_prefix_candidates",
                            len(safe_prefixes))
            else:
                safe_prefixes=[(item[1],"local_prefix_to_reobserve")
                               for item in best_prefix.values()]
            candidates.extend(safe_prefixes)
            self._count("local_prefixes_to_reobserve",len(safe_prefixes))
            if candidates:
                decision,error=self._price_and_authorize(
                    candidates,ticket,evidence,confirmed_pose)
                if decision is not None:
                    return decision
                if error:
                    last_error=error
            if (not fixed_heading and not last_error and self.params.get("local_viewpoint_steps",False)
                    and evidence.unknown_regions):
                steps=[trajectory for trajectory in _local_viewpoint_steps(ticket,capabilities,self.counters)
                       if candidate_safe(trajectory)]
                if steps:
                    # Static occlusion needs a change of viewpoint away from
                    # the blocked line. Otherwise prefer progress toward the
                    # unchanged target. Compare prices within a common class
                    # of maximum achieved progress before authorizing.
                    if direct_static_blocked:
                        measure=lambda trajectory: _prefix_cross_track_deviation(trajectory,_direct_path(ticket))
                    else:
                        measure=lambda trajectory: distance(ticket.source.xyz(),ticket.target.xyz())-distance(
                            trajectory.poses[-1].xyz(),ticket.target.xyz())
                    best=max(measure(trajectory) for trajectory in steps)
                    resolution=max(evidence.localization_sigma_m)
                    eligible=[(trajectory,"local_viewpoint_step") for trajectory in steps
                              if measure(trajectory)>=best-resolution-1e-9]
                    decision,error=self._price_and_authorize(eligible,ticket,evidence,confirmed_pose)
                    if decision is not None:
                        self._count("local_viewpoint_steps_selected")
                        return decision
                    last_error=error or last_error
        # Optional bounded observation recovery. The controller must support
        # a stationary hold explicitly. The caller schedules the next
        # observation and owns termination/cancellation of that hold.
        if (not any_safe and not last_error and self.params.get("dynamic_wait_enabled", False)
                and capabilities.can_stop and (confirmed_pose.mode is Mode.WALK or capabilities.can_hover)
                and any(norm2(track.velocity_mps) > 0 for track in evidence.dynamic_tracks)):
            authorize_hold = getattr(self.motion_control, "authorize_hold", None)
            if callable(authorize_hold):
                for ticks in (4, 2, 1):
                    if not segment_evidence_safe(confirmed_pose, confirmed_pose, ticks, evidence,
                                                 capabilities, self.counters,
                                                 start_s=evidence.sensor_tick):
                        continue
                    self._count("hold_authorization_queries")
                    try:
                        accepted = authorize_hold(ticket, evidence, confirmed_pose, ticks)
                    except Exception:
                        self._count("hold_provider_errors")
                        break
                    if accepted:
                        self._count("dynamic_observation_waits")
                        return {"kind":"WAIT_FOR_EVIDENCE","reason":"authorized stationary observation interval",
                                "simulated_hold_ticks":ticks}
        if any_safe:
            return {"kind":"GLOBAL_REPLAN","reason":last_error or
                    "Motion Control rejected all safe local candidates"}
        if last_error:
            return {"kind":"GLOBAL_REPLAN","reason":
                    f"{last_error}; bounded local alternatives exhausted"}
        return {"kind":"GLOBAL_REPLAN","reason":"bounded local alternatives exhausted"}

