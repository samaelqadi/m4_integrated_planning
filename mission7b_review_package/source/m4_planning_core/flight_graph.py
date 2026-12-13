"""Standalone observed-space flight candidates using the existing FLY graph schema."""

from dataclasses import asdict, dataclass
from enum import StrEnum
import math

import numpy as np

from .airspace import Point3
from .fly_validation import check_fly_motion, check_fly_position
from .graph import DirectedGraph, MovementType, Node, NodeMode
from .multimodal import FlyMotion, FlySample, _edge, _lattice, _snapshot, _xyz, _zyx
from .prm import PrmMethod, _candidates, checked_neighbors, neighbor_candidates
from .world import WorldModel


class FlightMethod(StrEnum):
    DIRECT = "direct"
    LATTICE = "local_lattice"
    UNIFORM_RADIUS = "uniform_radius"
    UNIFORM_KNN = "uniform_knn"
    UNIFORM_BACKFILL = "uniform_backfill"
    HALTON_RADIUS = "halton_radius"
    HALTON_KNN = "halton_knn"
    HALTON_BACKFILL = "halton_backfill"


@dataclass(frozen=True)
class FlightConfig:
    clearance_m: float
    spacing_m: float = .5
    radius_m: float = 1.0
    k: int = 8
    check_budget: int = 16
    attempts: int = 240
    accepted_target: int = 80
    seed: int = 7
    attachment_radius_m: float = .85

    def __post_init__(self):
        for name in ("clearance_m", "spacing_m", "radius_m", "attachment_radius_m"):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        for name in ("attempts", "accepted_target", "seed", "k", "check_budget"):
            value = getattr(self, name)
            if type(value) is not int or value < (1 if name == "k" else 0):
                raise ValueError(f"invalid {name}")


def flight_pose_key(node: Node):
    """Canonical identity of a position-only spherical FLY state.

    Zero yaw is a bookkeeping component for an unconstrained orientation,
    not a commanded heading or an added field in the shared schema.
    """
    if node.mode is not NodeMode.FLY:
        raise ValueError("expected FLY mode")
    return node.x_m, node.y_m, node.z_m, 0., node.mode


@dataclass(frozen=True)
class FlightBuild:
    graph: DirectedGraph
    method: FlightMethod
    config: FlightConfig
    samples: tuple[FlySample, ...]
    motions: tuple[FlyMotion, ...]
    endpoints: tuple[Point3, Point3] | None
    world: WorldModel

    def snapshot(self, *, graph_revision, map_id=None, map_revision=None):
        air = self.world.airspace
        return _snapshot(self.graph, self.world.geometry, air.geometry if air else None,
                         self.world.frame_id, bool(air and air.has_known_free), asdict(self.config), self.method.value,
                         graph_revision=graph_revision, map_id=map_id, map_revision=map_revision,
                         sampling_metadata={"scope": "flight_only", "orientation": "spherical_unconstrained"})


def flight_policy(method, config):
    backfill = method.value.endswith("_backfill")
    k = config.k if backfill or method.value.endswith("_knn") else None
    # Radius traverses all candidates. B is a backfill work cap.
    return k, config.check_budget if backfill else None, backfill


def _checked_samples(world, method, config, endpoints, position_check, sample_stream):
    air = world.airspace
    if method is FlightMethod.DIRECT:
        points, target = dict.fromkeys(endpoints), None
    elif air is None or not air.has_known_free:
        return (), set()
    elif method is FlightMethod.LATTICE:
        points, target = _lattice(air.geometry, config.spacing_m), None
    else:
        sampler = PrmMethod.HALTON if method.value.startswith("halton") else PrmMethod.UNIFORM
        stream = np.random.SeedSequence(config.seed).spawn(2)[1]
        target = config.accepted_target
        points = sample_stream(sampler, config.attempts if target else 0, stream,
                               air.geometry.origin_xyz_m, air.geometry.upper_xyz_m)
    trace, accepted = [], set()
    for point in points:
        check = position_check(world, point, config.clearance_m)
        trace.append(FlySample(point, check))
        if check.valid:
            accepted.add(point)
            if target is not None and len(accepted) == target:
                break
    return tuple(trace), accepted


def build_flight_graph(world, config, method, *, endpoints=None, position_check=check_fly_position,
                       motion_check=check_fly_motion, sample_stream=None):
    """Build a direct query graph or a query-independent observed-airspace roadmap."""
    method = FlightMethod(method)
    if method is FlightMethod.DIRECT:
        if endpoints is None or len(endpoints) != 2:
            raise ValueError("direct flight needs exactly two XYZ endpoints")
        endpoints = tuple(tuple(p) for p in endpoints)
    elif endpoints is not None:
        raise ValueError("roadmap endpoints are attached at query time")
    samples, positions = _checked_samples(world, method, config, endpoints, position_check, sample_stream or _candidates)
    nodes = tuple(Node(i, *p, NodeMode.FLY) for i, p in enumerate(sorted(positions, key=_zyx)))
    if method is FlightMethod.DIRECT:
        arcs = ((nodes[0], nodes[1]),) if len(nodes) == 2 else ()
        if arcs and _xyz(nodes[0]) != endpoints[0]:
            arcs = ((nodes[1], nodes[0]),)
        k, backfill = None, False
    else:
        k, budget, backfill = flight_policy(method, config)
        arcs = neighbor_candidates(nodes, config.radius_m, k=k, budget=budget, backfill=backfill)
        if method is FlightMethod.LATTICE and nodes:
            origin = world.airspace.geometry.origin_xyz_m
            cells = {node.id: tuple(round((v - lo) / config.spacing_m - .5)
                                    for v, lo in zip(_xyz(node), origin)) for node in nodes}
            arcs = ((a, b) for a, b in arcs if max(abs(u-v) for u,v in zip(cells[a.id], cells[b.id])) <= 1)
    motions, edges = [], []
    for a, b, check in checked_neighbors(
            arcs, lambda a, b: motion_check(world, _xyz(a), _xyz(b), config.clearance_m),
            k=k, backfill=backfill, is_valid=lambda verdict: verdict.valid):
        motions.append(FlyMotion(a.id, b.id, check))
        if check.valid:
            edges.append(_edge(len(edges), a, b, MovementType.FLY))
    return FlightBuild(DirectedGraph.from_records(nodes, edges), method, config, samples, tuple(motions),
                       endpoints, world)


def flight_query_links(build, point, *, outgoing):
    """Return a validated endpoint's directed candidates, including rejected sweeps."""
    if not check_fly_position(build.world, point, build.config.clearance_m).valid:
        return ()
    point = tuple(point)
    links = []
    for node in build.graph.nodes.values():
        xyz = _xyz(node)
        if point == xyz:
            links.append((node.id, 0., None))
            continue
        if build.method is FlightMethod.DIRECT:
            continue
        length = math.dist(point, xyz)
        if length <= build.config.attachment_radius_m:
            a, b = (point, xyz) if outgoing else (xyz, point)
            links.append((node.id, length, check_fly_motion(build.world, a, b, build.config.clearance_m)))
    return tuple(links)
