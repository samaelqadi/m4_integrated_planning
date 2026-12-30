"""Atomic multimodal updates with local safety and calibration reuse."""

from dataclasses import dataclass, replace
import math

import numpy as np

from .flight_calibration import estimate_flight_volume, fit_flight_shape
from .flight_graph import build_flight_graph, flight_pose_key, flight_query_links
from .graph import MovementType, NodeMode
from .heading_lattice import HeadingMotion, connect_heading_poses
from .heading_validation import HeadingGroundState, HeadingGroundValidator, shortest_turn
from .landing_search import LandingSearch
from .multimodal_heading import Publisher, SafetyReuse, compose, ground_pose, motion
from .overhead import OverheadWalk
from .prm import _candidates


def attach_ground(world, ground, anchor, validator, walk, limit):
    """Attach a confirmed ground pose using the same swept checks as the roadmap."""
    if anchor is None or anchor[4] != NodeMode.WALK:
        return (), (), 0
    start = HeadingGroundState(*anchor)
    if not validator.check_state(world, start):
        return (), (), 0
    poses, links = [anchor], []
    checks = 0
    if validator.rotation_enabled:
        nearby = []
        for i, q in ground.states.items():
            if q == start and ground.outgoing.get(i):
                return (), (), 0
            distance = math.dist(anchor[:3], ground_pose(q)[:3])
            if q != start and distance <= limit:
                nearby.append((distance, abs(shortest_turn(start.yaw_rad, q.yaw_rad)), i))
        for _, _, i in sorted(nearby):
            checks += 1
            target = ground.states[i]
            steps = connect_heading_poses(world, validator, start, target, max_distance_m=limit)
            if not steps or steps[-1].target != target:
                continue
            for step in steps:
                turn = (shortest_turn(step.source.yaw_rad, step.target.yaw_rad)
                        if step.motion == HeadingMotion.ROTATE else 0.)
                poses.append(ground_pose(step.target))
                links.append(motion(ground_pose(step.source), poses[-1], step.motion, turn))
            return poses, links, checks
    pitch = world.geometry.resolution_m
    yaw = start.yaw_rad
    dx, dy = pitch * math.cos(yaw), pitch * math.sin(yaw)
    prev = start
    for j in range(1, world.geometry.rows + world.geometry.cols + 1):
        x, y = start.x_m + j * dx, start.y_m + j * dy
        state = walk.check_state(world, x, y)
        checks += 1
        if not state.valid:
            break
        q = HeadingGroundState(x, y, state.ground_z_m, yaw)
        if not validator.check_forward(world, prev, q):
            break
        poses.append(ground_pose(q))
        links.append(motion(poses[-2], poses[-1], HeadingMotion.FORWARD))
        prev = q
    return poses, links, checks


def flight_context(world, clearance, previous=None, dirty=None, *, half_height_m=None, max_probes=100_000):
    """Match the frozen Mission 5 probe pitch and vertical-span calculation."""
    if world.airspace is None:
        volume=estimate_flight_volume(world,clearance,half_height_m=half_height_m,max_probes=max_probes)
        return volume,fit_flight_shape(volume),0.,0.
    if previous is not None and dirty is not None and not dirty.any():
        return previous
    g=world.airspace.geometry
    h=g.upper_xyz_m[2]-g.origin_xyz_m[2]
    pitch=g.resolution_m/2 if h<=.75 else g.resolution_m
    volume=estimate_flight_volume(world,clearance,probe_spacing_m=pitch,
                                  previous=previous[0] if previous else None,dirty_voxels=dirty,
                                  half_height_m=half_height_m,max_probes=max_probes)
    if previous is not None and np.array_equal(volume.valid_xyz,previous[0].valid_xyz):
        return previous
    shape=fit_flight_shape(volume)
    runs=np.count_nonzero(volume.valid_xyz,axis=2)
    span=float(np.quantile(runs[runs>0],.25)*volume.pitch_xyz_m[2]) if runs.any() else 0.
    return volume,shape,span,None


def _grew_in_fixed_frame(old, new):
    a, b = old.geometry, new.geometry
    if old.frame_id != new.frame_id or (a.resolution_m,a.origin_x_m,a.origin_y_m) != (
            b.resolution_m,b.origin_x_m,b.origin_y_m) or a.rows > b.rows or a.cols > b.cols:
        return False
    if old.airspace is None or new.airspace is None:
        return old.airspace is new.airspace and a != b
    lo, hi = old.airspace.geometry, new.airspace.geometry
    return ((a != b or lo != hi) and lo.origin_xyz_m == hi.origin_xyz_m
            and lo.resolution_m == hi.resolution_m
            and all(x <= y for x,y in zip(lo.shape_zyx,hi.shape_zyx)))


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
    def __init__(self, ground, flight_method, resolve_flight, policy, *, rebuild_on_growth=False, max_probes=100_000,
                 landing_search=None):
        self.landing_search=landing_search
        self._heading=None
        self.ground=ground
        self.method=flight_method
        self.resolve_flight=resolve_flight
        self.policy=policy
        self.rebuild_on_growth = rebuild_on_growth
        self.max_probes = max_probes
        self.publisher=Publisher()
        self._world=None
        self._last=None
        self._context=None
        self._safety={}
        self._streams={}
        self._limits=None

    def _search(self, world, graph, staged, takeoff, land):
        walk = OverheadWalk(graph.config, staged.height, staged.overhead_policy)
        validator = HeadingGroundValidator(graph.config, walk=walk, rotation_enabled=staged.rotation_enabled)
        heading = None if staged.rotation_enabled else (self._heading or 0.)

        def attach(pose):
            poses, links, _ = attach_ground(world, graph, pose, validator, walk, self.policy.attachment_m)
            return poses, links

        lowest = max(max(t.min_staging_height_m, t.airborne_half_height_m + t.lift_gap_m) for t in (takeoff, land))
        return LandingSearch(self.landing_search, heading, walk, attach, lowest)

    @property
    def snapshot(self):
        return self.publisher.current

    def update(self, world, walk, clearance, takeoff, land, *, map_revision, anchor=None):
        with self.publisher.lock:
            self.publisher.begin(map_revision)
            limits=(walk,clearance,takeoff,land)
            times={}
            grew = (self.rebuild_on_growth and self._world is not None
                    and _grew_in_fixed_frame(self._world, world))
            cache = SafetyReuse(world, None if grew else self._world, {} if grew else self._safety)
            clean=cache.ground is not None and not cache.ground.any() and (cache.air is None or not cache.air.any())
            unchanged=self._last is not None and clean and limits==self._limits
            if unchanged and (anchor is None or anchor in self._last.graph.poses):
                revision=self.publisher.commit(self._last.graph,map_revision,unchanged=True)
                self._last=replace(self._last,revision=revision,timings=times,work={"noop":True})
                return self._last
            half_height = takeoff.flight_half_height_m if takeoff is not None else None
            old = self._context if (not grew and self._limits is not None and self._limits[1] == clearance
                                    and self._limits[2] == takeoff) else None
            context = flight_context(world,clearance,old,cache.air,half_height_m=half_height,max_probes=self.max_probes) if clearance is not None else None
            config = self.resolve_flight(world,context,clearance) if context is not None else None
            if config is not None and half_height is not None:
                config = replace(config, half_height_m=half_height)
            # Fork only the internal ground checkpoint. Commit it after the
            # complete revision succeeds, so retries cannot see a partial pair.
            staged=self.ground.fork(self.ground.resolve)
            ground = staged.update(world, walk, geometry_reset=grew)
            streams = {} if grew else self._streams.copy()

            def stream(method,count,seed,lower,upper):
                # One deterministic prefix per sampler and fixed seed. Mission
                # 5's generator is recreated from that seed only on extension.
                key=(method,config.seed,lower,upper)
                current=streams.get(key,())
                if len(current)<count:
                    current=tuple(_candidates(method,count,seed,lower,upper))
                    streams[key]=current
                return iter(current[:count])

            air_unchanged = not grew and (cache.air is None or not cache.air.any())
            flight_reused = (self._last is not None and self._last.flight is not None
                             and air_unchanged and self._last.flight.config == config)
            if config is None:
                flight = None
            elif flight_reused:
                flight=replace(self._last.flight,world=world)
            else:
                flight=build_flight_graph(world,config,self.method,position_check=cache.position,
                                          motion_check=cache.flight,sample_stream=stream)
            attachment, links, checks = (), (), 0
            airborne = anchor is not None and anchor[4] == NodeMode.FLY
            if anchor is not None:
                ground_walk = OverheadWalk(ground.graph.config, staged.height, staged.overhead_policy)
                validator = HeadingGroundValidator(ground.graph.config, walk=ground_walk,
                                                   rotation_enabled=staged.rotation_enabled)
                attachment, links, checks = attach_ground(world, ground.graph, anchor, validator,
                                                          ground_walk, self.policy.attachment_m)
                if airborne and self._last:
                    for pad in self._last.graph.pads:
                        if pad.fly == anchor:
                            attachment = tuple(q for q in pad.ground
                                               if validator.check_state(world, HeadingGroundState(*q)))
                            break
            if anchor is not None and not airborne:
                self._heading = anchor[3]
            search = None
            if self.landing_search is not None and flight is not None and takeoff is not None:
                search = self._search(world, ground.graph, staged, takeoff, land)
            graph=compose(world,ground.graph,flight,self.policy,takeoff,land,fly_check=cache.flight,
                          transition_check=cache.transition,attachment=attachment,links=links,search=search)
            if (airborne and flight is not None and anchor not in graph.poses
                    and cache.position(world, anchor[:3], clearance, half_height_m=half_height).valid):
                candidates = flight_query_links(flight, anchor[:3], outgoing=True)
                outgoing = tuple(motion(anchor, flight_pose_key(flight.graph.nodes[i]), MovementType.FLY)
                                 for i, _, check in candidates if check is not None and check.valid)
                graph = replace(graph, poses=graph.poses+(anchor,), motions=graph.motions+outgoing)
                checks += len(candidates)
            revision=self.publisher.commit(graph,map_revision)
            # An unchanged flight component does not walk its validation
            # trace. Drop entries not touched by this revision instead of
            # carrying potentially stale data.
            self._world,self._context,self._safety,self._streams,self._limits=world,context,cache.entries,streams,limits
            self.ground=staged
            self._last=CombinedUpdate(revision,graph,ground.graph,flight,context,times, dict(
                noop=False, geometry_growth=grew, ground_checks=ground.work.validated_motions, attachment_checks=checks,
                air_changed=int(cache.air.sum()) if cache.air is not None else 0,
                ground_changed=int(cache.ground.sum()) if cache.ground is not None else 0,
                reused_safety=cache.hits,new_safety=cache.misses,flight_graph_reused=flight_reused,
                flight_calibration_reused=context is old))
            return self._last
