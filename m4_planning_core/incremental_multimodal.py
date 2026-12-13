"""Atomic multimodal updates with local safety and calibration reuse."""

from dataclasses import dataclass, replace


import math
import numpy as np

from .flight_calibration import estimate_flight_volume, fit_flight_shape
from .flight_graph import build_flight_graph, flight_query_links, flight_pose_key
from .multimodal_heading import Publisher, SafetyReuse, compose, motion, ground_pose
from .graph import NodeMode, MovementType
from .heading_validation import HeadingGroundState, HeadingGroundValidator, shortest_turn
from .heading_lattice import HeadingMotion, connect_heading_poses
from .walk_graph import DeterministicWalkBuilder
from .prm import _candidates


def attach_ground(world, ground, anchor, rotation_enabled, limit):
    """Keep the exact confirmed pose. Connect only checked directed primitives."""
    if not anchor or anchor[4] != NodeMode.WALK:
        return (), (), 0
    start = HeadingGroundState(*anchor)
    walk = DeterministicWalkBuilder(ground.config)
    validator = HeadingGroundValidator(ground.config, walk=walk, rotation_enabled=rotation_enabled)
    if not validator.check_state(world, start):
        return (), (), 0
    poses = [anchor]
    links = []
    checks = 0
    if rotation_enabled:
        # Prefer an existing state, otherwise reuse the validated launch connector.
        near = []
        for i, q in ground.states.items():
            if q == start and ground.outgoing.get(i):
                return (), (), 0
            d = math.dist(anchor[:3], ground_pose(q)[:3])
            if q != start and d <= limit:
                near.append((d, abs(shortest_turn(start.yaw_rad,q.yaw_rad)), i))
        for _, _, i in sorted(near):
            checks += 1
            target = ground.states[i]
            steps = connect_heading_poses(world,validator,start,target,max_distance_m=limit)
            if not steps or steps[-1].target != target:
                continue
            for step in steps:
                turn = shortest_turn(step.source.yaw_rad,step.target.yaw_rad) if step.motion == HeadingMotion.ROTATE else 0.
                poses.append(ground_pose(step.target))
                links.append(motion(ground_pose(step.source),poses[-1],step.motion,turn))
            return poses, links, checks
    # PRM samples need not be collinear with a confirmed heading. Probe the
    # observed ray at map resolution. Stop before the first unsupported step.
    yaw = start.yaw_rad
    pitch = world.geometry.resolution_m
    dx, dy = pitch*math.cos(yaw), pitch*math.sin(yaw)
    prev = start
    for j in range(1,world.geometry.rows+world.geometry.cols+1):
        x,y = start.x_m+j*dx, start.y_m+j*dy
        state = walk.check_state(world,x,y)
        checks += 1
        if not state.valid:
            break
        q = HeadingGroundState(x,y,state.ground_z_m,yaw)
        if not validator.check_forward(world,prev,q):
            break
        links.append(motion(poses[-1],ground_pose(q),HeadingMotion.FORWARD))
        poses.append(links[-1].target)
        prev = q
    return poses, links, checks


def flight_context(world, clearance, previous=None, dirty=None):
    """Match the frozen Mission 5 probe pitch and vertical-span calculation."""
    if world.airspace is None:
        volume=estimate_flight_volume(world,clearance)
        return volume,fit_flight_shape(volume),0.,0.
    if previous is not None and dirty is not None and not dirty.any():
        return previous
    g=world.airspace.geometry
    h=g.upper_xyz_m[2]-g.origin_xyz_m[2]
    pitch=g.resolution_m/2 if h<=.75 else g.resolution_m
    volume=estimate_flight_volume(world,clearance,probe_spacing_m=pitch,
                                  previous=previous[0] if previous else None,dirty_voxels=dirty)
    if previous is not None and np.array_equal(volume.valid_xyz,previous[0].valid_xyz):
        return previous
    shape=fit_flight_shape(volume)
    runs=np.count_nonzero(volume.valid_xyz,axis=2)
    span=float(np.quantile(runs[runs>0],.25)*volume.pitch_xyz_m[2]) if runs.any() else 0.
    return volume,shape,span,None


@dataclass(frozen=True)
class CombinedUpdate:
    revision: object
    graph: object
    ground: object
    flight: object
    context: tuple
    timings: dict
    work: dict


class MultimodalMaintainer:
    def __init__(self, ground, flight_method, resolve_flight, policy):
        self.ground=ground
        self.method=flight_method
        self.resolve_flight=resolve_flight
        self.policy=policy
        self.publisher=Publisher()
        self._world=None
        self._last=None
        self._context=None
        self._safety={}
        self._streams={}
        self._limits=None

    @property
    def snapshot(self):
        return self.publisher.current

    def update(self, world, walk, clearance, takeoff, land, *, map_revision, anchor=None):
        with self.publisher.lock:
            self.publisher.begin(map_revision)
            limits=(walk,clearance,takeoff,land)
            times={}
            cache=SafetyReuse(world,self._world,self._safety)
            clean=cache.ground is not None and not cache.ground.any() and (cache.air is None or not cache.air.any())
            unchanged=self._last is not None and clean and limits==self._limits
            if unchanged and (anchor is None or anchor in self._last.graph.poses):
                revision=self.publisher.commit(self._last.graph,map_revision,unchanged=True)
                self._last=replace(self._last,revision=revision,timings=times,work={"noop":True})
                return self._last
            old=self._context if self._limits is not None and self._limits[1]==clearance else None
            context=flight_context(world,clearance,old,cache.air)
            config=self.resolve_flight(world,context,clearance)
            # Fork only the internal ground checkpoint. Commit it after the
            # complete revision succeeds, so retries cannot see a partial pair.
            staged=self.ground.fork(self.ground.resolve)
            ground=staged.update(world,walk)
            streams=self._streams.copy()

            def stream(method,count,seed,lower,upper):
                # One deterministic prefix per sampler and fixed seed. Mission
                # 5's generator is recreated from that seed only on extension.
                key=(method,config.seed,lower,upper)
                current=streams.get(key,())
                if len(current)<count:
                    current=tuple(_candidates(method,count,seed,lower,upper))
                    streams[key]=current
                return iter(current[:count])

            air_unchanged=cache.air is None or not cache.air.any()
            flight_reused=self._last is not None and air_unchanged and self._last.flight.config==config
            if flight_reused:
                flight=replace(self._last.flight,world=world)
            else:
                flight=build_flight_graph(world,config,self.method,position_check=cache.position,
                                          motion_check=cache.flight,sample_stream=stream)
            attachment,links,checks=attach_ground(world,ground.graph,anchor,
                                                    staged.rotation_enabled,self.policy.attachment_m)
            airborne=anchor and anchor[4] == NodeMode.FLY
            if airborne and self._last:
                # Recheck a staging site lost when the tile representative changes.
                for pad in self._last.graph.pads:
                    if pad.fly == anchor:
                        checker=HeadingGroundValidator(walk)
                        attachment=tuple(q for q in pad.ground if checker.check_state(world,HeadingGroundState(*q)))
                        break
            graph=compose(world,ground.graph,flight,self.policy,takeoff,land,fly_check=cache.flight,
                          transition_check=cache.transition,attachment=attachment,links=links)
            if airborne and anchor not in graph.poses and cache.position(world,anchor[:3],clearance).valid:
                # A resampled flight roadmap must not teleport the confirmed robot.
                candidates=flight_query_links(flight,anchor[:3],outgoing=True)
                outgoing=tuple(motion(anchor,flight_pose_key(flight.graph.nodes[i]),MovementType.FLY)
                               for i,_,check in candidates if check and check.valid)
                graph=replace(graph,poses=graph.poses+(anchor,),motions=graph.motions+outgoing)
                checks+=len(candidates)
            revision=self.publisher.commit(graph,map_revision)
            # An unchanged flight component does not walk its validation
            # trace. Drop entries not touched by this revision instead of
            # carrying potentially stale data.
            self._world,self._context,self._safety,self._streams,self._limits=world,context,cache.entries,streams,limits
            self.ground=staged
            self._last=CombinedUpdate(revision,graph,ground.graph,flight,context,times, dict(
                noop=False, ground_checks=ground.work.validated_motions,attachment_checks=checks,
                air_changed=int(cache.air.sum()) if cache.air is not None else 0,
                ground_changed=int(cache.ground.sum()) if cache.ground is not None else 0,
                reused_safety=cache.hits,new_safety=cache.misses,flight_graph_reused=flight_reused,
                flight_calibration_reused=context is old))
            return self._last
