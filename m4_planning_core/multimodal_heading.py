"""Heading-aware multimodal composition and fixed-frame publication.

The existing graph and Cost schemas remain separate. This internal view uses
the established heading states and geometric motion fields for all five modes.
"""

from collections import defaultdict
from dataclasses import dataclass
import math
from threading import RLock
from types import MappingProxyType
from typing import Mapping

import numpy as np

from .flight_graph import flight_pose_key
from .fly_validation import check_fly_motion
from .graph import MovementType, NodeMode
from .heading_lattice import HeadingMotion
from .incremental_ground import changed_cells
from .multimodal import _xyz
from .transition_validation import check_land, check_takeoff


Pose = tuple[float, float, float, float, NodeMode]


@dataclass(frozen=True)
class TransitionPolicy:
    tile_m: float = .8
    height_m: float = .875
    attachment_m: float = .85
    checks: int = 6

    def __post_init__(self):
        if any(not math.isfinite(x) or x <= 0 for x in (self.tile_m,self.height_m,self.attachment_m)):
            raise ValueError("transition distances must be finite and positive")
        if type(self.checks) is not int or self.checks < 1:
            raise ValueError("transition check cap must be a positive integer")


@dataclass(frozen=True)
class Motion:
    source: Pose
    target: Pose
    movement: HeadingMotion | MovementType
    length_m: float
    horizontal_length_m: float
    delta_z_m: float
    slope_rad: float
    turn_rad: float


@dataclass(frozen=True)
class Pad:
    ground: tuple[Pose, ...]
    fly: Pose
    takeoff: object
    land: object
    attachments: tuple[tuple[Pose, object, object], ...]


@dataclass(frozen=True)
class MultimodalGraph:
    poses: tuple[Pose, ...]
    motions: tuple[Motion, ...]
    pads: tuple[Pad, ...]


def ground_pose(p):
    return p.x_m,p.y_m,p.z_m,p.yaw_rad,p.mode


def fly_pose(xyz):
    return (*xyz,0.,NodeMode.FLY)


def motion(a,b,kind,turn=0.):
    horizontal=math.dist(a[:2],b[:2])
    dz=b[2]-a[2]
    return Motion(a,b,kind,math.dist(a[:3],b[:3]),horizontal,dz,math.atan2(dz,horizontal),turn)


def aircraft_check(world,a,b,radius,**shape):
    return check_fly_motion(world,a,b,radius,**shape)


def compose(world, ground, flight, policy, takeoff, land, *, fly_check=aircraft_check,
            transition_check=None, attachment=(), links=(), search=None):
    """Choose the tile-center-nearest ground position, then check both directions."""
    g={i:ground_pose(p) for i,p in ground.states.items()}
    f={} if flight is None else {i:flight_pose_key(n) for i,n in flight.graph.nodes.items()}
    poses=set(g.values())|set(f.values())
    moves={motion(g[i],g[e.target_id],e.motion,e.turn_rad) for i,arcs in ground.outgoing.items() for e in arcs}
    poses.update(attachment)
    moves.update(links)
    if flight is None:
        return MultimodalGraph(tuple(sorted(poses)),tuple(sorted(moves,key=motion_key)),())
    moves.update(motion(f[e.source_id],f[e.target_id],MovementType.FLY) for e in flight.graph.edges.values())
    pads=[]
    if takeoff.clearance_m != flight.config.clearance_m or land.clearance_m != flight.config.clearance_m:
        raise ValueError("staging and flight must use the same horizontal clearance")
    half_height = flight.config.half_height_m
    if any(limits.flight_half_height_m != half_height for limits in (takeoff, land)):
        raise ValueError("staging and flight must use the same flight shape")
    shape = {} if half_height is None else {"half_height_m": half_height}
    if world.airspace is None or not world.airspace.has_known_free:
        return MultimodalGraph(tuple(sorted(poses)),tuple(sorted(moves,key=motion_key)),())
    by_position=defaultdict(list)
    for p in poses:
        if p[4] == NodeMode.WALK:
            by_position[p[:3]].append(p)
    x0,y0=world.geometry.origin_x_m,world.geometry.origin_y_m
    size=policy.tile_m
    tiles={}
    for p in by_position:
        cell=tuple(math.floor((p[j]-o)/size) for j,o in enumerate((x0,y0)))
        center=tuple(o+(i+.5)*size for i,o in zip(cell,(x0,y0)))
        rank=(math.dist(p[:2],center),p)
        if cell not in tiles or rank < tiles[cell]:
            tiles[cell]=rank
    selected = {v[1] for v in tiles.values()}
    if attachment:
        selected.add(attachment[0][:3])
    def check(a, b, kind):
        if transition_check is not None:
            limits = takeoff if kind is MovementType.TAKEOFF else land
            return transition_check(world,a,b,ground.config,limits,kind)
        if kind is MovementType.TAKEOFF:
            return check_takeoff(world,a,b,walk_config=ground.config,limits=takeoff)
        return check_land(world,b,a,walk_config=ground.config,limits=land)

    def nearest(b, q):
        choices=sorted((d,i,p) for i,p in f.items() if p!=q and
                       (d:=math.dist(b,p[:3]))<=policy.attachment_m)
        return [p for _,_,p in choices[:policy.checks]]

    def add_pad(a, group, height):
        # WALK XYZ is the supported base, not the flight sphere center.
        b=(*a[:2],a[2]+height)
        q=fly_pose(b)
        up=check(a,b,MovementType.TAKEOFF)
        down=check(a,b,MovementType.LAND)
        attachments=[]
        if up.valid or down.valid:
            poses.add(q)
            for p in group:
                if up.valid:
                    moves.add(motion(p,q,MovementType.TAKEOFF))
                if down.valid:
                    moves.add(motion(q,p,MovementType.LAND))
            for p in nearest(b, q):
                out=fly_check(world,b,p[:3],flight.config.clearance_m,**shape)
                inc=fly_check(world,p[:3],b,flight.config.clearance_m,**shape)
                attachments.append((p,out,inc))
                if out.valid:
                    moves.add(motion(q,p,MovementType.FLY))
                if inc.valid:
                    moves.add(motion(p,q,MovementType.FLY))
        pads.append(Pad(group,q,up,down,tuple(attachments)))

    for a in sorted(selected):
        add_pad(a, tuple(sorted(by_position[a])), policy.height_m)
    if search is not None:
        def usable(pose, height):
            a = pose[:3]
            b = (*a[:2], a[2]+height)
            return check(a,b,MovementType.LAND).valid and any(
                fly_check(world,p[:3],b,flight.config.clearance_m,**shape).valid
                for p in nearest(b, fly_pose(b)))
        for pose, height, more, extra in search.spots(world, list(pads), size, policy.height_m,
                                                      land.support_radius_m, usable, moves):
            poses.update(more)
            moves.update(extra)
            add_pad(pose[:3], (pose,), height)
    return MultimodalGraph(tuple(sorted(poses)),tuple(sorted(moves,key=motion_key)),tuple(pads))


def motion_key(edge):
    return edge.source,edge.target,edge.movement.value


@dataclass(frozen=True)
class Revision:
    number: int
    map_revision: int
    states: Mapping[int, Pose]
    edges: Mapping[int, tuple[int,int,Motion]]


class Publisher:
    """An attempted newer map invalidates public access until it is committed."""

    def __init__(self):
        self.lock=RLock()
        self.current=None
        self.latest=-1
        self._last=None
        self._nodes={}
        self._edges={}
        self._next=[0,0]

    def begin(self, map_revision):
        if type(map_revision) is not int or map_revision <= self.latest:
            raise ValueError("map revision must increase")
        self.latest=map_revision
        self.current=None

    def commit(self, graph, map_revision, *, unchanged=False):
        if self.latest != map_revision or self.current is not None:
            raise ValueError("no pending publication for this revision")
        if unchanged and self._last:
            last=self._last
            result=Revision(last.number,map_revision,last.states,last.edges)
        else:
            counters=self._next.copy()

            def retain(previous,key,i):
                if key in previous:
                    return previous[key]
                ident=counters[i]
                counters[i]+=1
                return ident

            nodes={p:retain(self._nodes,p,0) for p in graph.poses}
            edges={motion_key(e):retain(self._edges,motion_key(e),1) for e in graph.motions}
            result=Revision((self._last.number if self._last else 0)+1,map_revision,
                            MappingProxyType({i:p for p,i in nodes.items()}),
                            MappingProxyType({edges[motion_key(e)]:(nodes[e.source],nodes[e.target],e)
                                              for e in graph.motions}))
            self._next,self._nodes,self._edges=counters,nodes,edges
        self._last=self.current=result
        return result


def air_changes(before,after):
    if (before.airspace is None)!=(after.airspace is None):
        raise ValueError("airspace geometry changed; create a new graph instance")
    if before.airspace is None:
        return None
    if before.airspace.geometry != after.airspace.geometry:
        raise ValueError("airspace geometry changed; create a new graph instance")
    return before.airspace.occupancy != after.airspace.occupancy


def window(coords, origin, counts, resolution, expand):
    result=[]
    for j,(lo,n) in enumerate(zip(origin,counts)):
        low=math.floor((min(p[j] for p in coords)-lo-expand)/resolution)-1
        high=math.floor((max(p[j] for p in coords)-lo+expand)/resolution)+2
        result.append(slice(max(0,min(n,low)),max(0,min(n,high))))
    return tuple(reversed(result))


class SafetyReuse:
    """Copy-forward only live verdicts, keyed by exact features and limits."""

    def __init__(self, world, previous, old=None):
        self.world=world
        self.old={} if old is None else old
        self.entries={}
        self.ground=None if previous is None else changed_cells(previous,world)
        self.air=None if previous is None else air_changes(previous,world)
        self.hits=self.misses=0

    def read(self,key, ground, air, compute):
        if key in self.entries:
            self.hits+=1
            return self.entries[key]
        if (key in self.old and not (ground is not None and self.ground[ground].any())
                and not (air is not None and self.air[air].any())):
            result=self.old[key]
            self.hits+=1
        else:
            result=compute()
            self.misses+=1
        self.entries[key]=result
        return result

    def flight(self,world,a,b,radius,*,half_height_m=None):
        shape = {"half_height_m": half_height_m}
        extent = max(radius, half_height_m or 0.)
        air=world.airspace
        if air is None:
            return check_fly_motion(world,a,b,radius,**shape)
        g=air.geometry
        scale=max(extent,g.resolution_m,*(abs(x) for p in (a,b,g.origin_xyz_m,g.upper_xyz_m) for x in p))
        bounds=window((a,b),g.origin_xyz_m,g.shape_zyx[::-1],g.resolution_m,extent+max(1e-9,8*math.ulp(scale)))
        return self.read(("flight",a,b,radius,half_height_m),None,bounds,lambda:check_fly_motion(world,a,b,radius,**shape))

    def position(self,world,p,radius,**shape):
        return self.flight(world,p,p,radius,**shape)

    def transition(self,world,a,b,walk,limits,kind):
        g=world.geometry
        ag=world.airspace.geometry
        scale=max(g.resolution_m,ag.resolution_m,*(abs(x) for p in (a,b,ag.origin_xyz_m,ag.upper_xyz_m) for x in p))
        tol=max(1e-9,8*math.ulp(scale))
        ground=window((a,), (g.origin_x_m,g.origin_y_m),(g.cols,g.rows),g.resolution_m,
                      max(limits.support_radius_m,walk.footprint_radius_m)+tol)
        top=(a[0],a[1],a[2]+limits.lift_gap_m+limits.contact_body_height_m)
        air=window((a,b,top),ag.origin_xyz_m,ag.shape_zyx[::-1],ag.resolution_m,
                   max(limits.airborne_half_height_m,limits.contact_radius_m)+tol)
        def compute():
            if kind is MovementType.TAKEOFF:
                return check_takeoff(world,a,b,walk_config=walk,limits=limits)
            return check_land(world,b,a,walk_config=walk,limits=limits)
        return self.read(("transition",a,b,walk,limits,kind),ground,air,compute)
