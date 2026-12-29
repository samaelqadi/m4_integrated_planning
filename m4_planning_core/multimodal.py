"""Deterministic multimodal lattice built with the shared motion validators."""

from collections import defaultdict
from collections.abc import Iterable, Iterator
from dataclasses import asdict, dataclass
from itertools import product
import math
from numbers import Real
from typing import Protocol

from .airspace import Point3, VoxelGeometry
from .capabilities import capabilities_for
from .fly_validation import FlyClearanceCheck, check_fly_motion, check_fly_position
from .graph import DirectedGraph, Edge, MovementType, Node, NodeMode, validate_graph
from .graph_snapshot import GraphSnapshot
from .overhead import OverheadWalk
from .transition_validation import TransitionCheck, TransitionLimits, check_land, check_takeoff
from .walk_graph import DeterministicWalkBuilder, WalkBuildConfig, WalkGraph
from .walk_graph_conversion import from_walk_graph
from .world import GridGeometry, WorldModel


class _MotionSettings(Protocol):
    walk: WalkBuildConfig
    fly_neighbor_radius_m: float
    fly_clearance_m: float | None
    staging_height_m: float
    takeoff: TransitionLimits | None
    land: TransitionLimits | None


def _positive_float(name: str, value: object) -> float:
    if (isinstance(value, bool) or not isinstance(value, Real)
            or not math.isfinite(value) or value <= 0):
        raise ValueError(f"{name} must be a finite positive number")
    return float(value)


def _validate_motion_settings(config: _MotionSettings) -> None:
    if not isinstance(config.walk, WalkBuildConfig):
        raise TypeError("walk must be a WalkBuildConfig")
    if config.fly_clearance_m is None:
        if config.takeoff is not None or config.land is not None:
            raise ValueError("takeoff and land require fly_clearance_m")
        return
    if (isinstance(config.takeoff, TransitionLimits) and isinstance(config.land, TransitionLimits)
            and config.takeoff.flight_half_height_m != config.land.flight_half_height_m):
        raise ValueError("takeoff and landing must use the same flight shape")
    for name, limits in (("takeoff", config.takeoff), ("land", config.land)):
        if not isinstance(limits, TransitionLimits):
            raise TypeError(f"{name} must be a TransitionLimits when flight is configured")
        if limits.clearance_m != config.fly_clearance_m:
            raise ValueError(f"{name}.clearance_m must match fly_clearance_m")
        if limits.contact_radius_m < config.walk.footprint_radius_m:
            raise ValueError(f"{name}.contact_radius_m must cover walk.footprint_radius_m")


def _motion_settings(config: _MotionSettings) -> dict:
    walk = {key: float(value) for key, value in asdict(config.walk).items()
            if key != "node_stride_cells"}
    walk["node_stride_cells"] = int(config.walk.node_stride_cells)
    return {
        "walk": walk, "fly_neighbor_radius_m": config.fly_neighbor_radius_m,
        "fly_clearance_m": config.fly_clearance_m, "staging_height_m": config.staging_height_m,
        "takeoff": {key: float(value) for key, value in asdict(config.takeoff).items() if value is not None} if config.takeoff is not None else None,
        "land": {key: float(value) for key, value in asdict(config.land).items() if value is not None} if config.land is not None else None,
    }


@dataclass(frozen=True)
class MultimodalBuildConfig:
    walk: WalkBuildConfig
    fly_spacing_m: float
    fly_neighbor_radius_m: float
    fly_clearance_m: float | None
    staging_height_m: float
    takeoff: TransitionLimits | None
    land: TransitionLimits | None

    rolling_height_m: float | None = None
    overhead_policy: str = "off"

    def __post_init__(self) -> None:
        for name in ("fly_spacing_m", "fly_neighbor_radius_m", "staging_height_m"):
            object.__setattr__(self, name, _positive_float(name, getattr(self, name)))
        if self.fly_clearance_m is not None:
            object.__setattr__(self, "fly_clearance_m", _positive_float("fly_clearance_m", self.fly_clearance_m))
        if self.overhead_policy not in ("off", "occupied", "known_free"):
            raise ValueError("overhead_policy must be off, occupied or known_free")
        if self.rolling_height_m is not None or self.overhead_policy != "off":
            _positive_float("rolling_height_m", self.rolling_height_m)
        _validate_motion_settings(self)
        for name, limits in (("takeoff", self.takeoff), ("land", self.land)):
            if limits is not None and self.rolling_height_m is not None:
                if limits.contact_body_height_m < self.rolling_height_m:
                    raise ValueError(f"{name}.contact_body_height_m must cover rolling_height_m")

    @property
    def flight_half_height_m(self):
        return None if self.takeoff is None else self.takeoff.flight_half_height_m

    def settings(self) -> dict:
        return _motion_settings(self) | {"fly_spacing_m": self.fly_spacing_m}


@dataclass(frozen=True)
class FlySample:
    xyz_m: Point3
    check: FlyClearanceCheck


@dataclass(frozen=True)
class FlyMotion:
    source_id: int
    target_id: int
    check: FlyClearanceCheck


@dataclass(frozen=True)
class StagingPair:
    walk_id: int
    xyz_m: Point3
    position: FlyClearanceCheck
    takeoff: TransitionCheck
    land: TransitionCheck

    @property
    def usable(self) -> bool:
        return self.position.valid and (self.takeoff.valid or self.land.valid)


@dataclass(frozen=True)
class MultimodalBuild:
    graph: DirectedGraph
    walk_graph: WalkGraph
    fly_samples: tuple[FlySample, ...]
    fly_motions: tuple[FlyMotion, ...]
    staging_pairs: tuple[StagingPair, ...]
    config: MultimodalBuildConfig
    frame_id: str | None
    airspace_geometry: VoxelGeometry | None
    fly_available: bool

    def snapshot(
        self, *, graph_revision: str | int, map_id: str | None = None,
        map_revision: str | int | None = None,
    ) -> GraphSnapshot:
        return _snapshot(
            self.graph, self.walk_graph.geometry, self.airspace_geometry, self.frame_id,
            self.fly_available, self.config.settings(), "deterministic_multimodal_lattice",
            graph_revision=graph_revision, map_id=map_id, map_revision=map_revision,
            sampling_metadata={"fly_lattice_anchor": "origin_plus_half_spacing"},
        )


def _snapshot(
    graph: DirectedGraph, grid: GridGeometry, airspace: VoxelGeometry | None,
    frame_id: str | None, fly_available: bool, configuration: dict, algorithm: str,
    *, graph_revision: str | int, map_id: str | None, map_revision: str | int | None,
    sampling_metadata: dict,
) -> GraphSnapshot:
    return GraphSnapshot(
        graph, graph_revision=graph_revision, map_id=map_id, map_revision=map_revision,
        algorithm=algorithm,
        settings={
            "config": configuration, "frame_id": frame_id,
            "ground_grid": {
                "shape_yx": [int(grid.rows), int(grid.cols)],
                "origin_xy_m": [float(grid.origin_x_m), float(grid.origin_y_m)],
                "resolution_m": float(grid.resolution_m),
            },
            "airspace_grid": asdict(airspace) if airspace else None,
            "fly_available": fly_available, "transition_path": "vertical", **sampling_metadata,
        },
    )


def _xyz(node: Node) -> Point3:
    return node.x_m, node.y_m, node.z_m


def _zyx(point: Point3) -> Point3:
    return point[2], point[1], point[0]


def _axis_samples(lower: float, upper: float, spacing: float, phase=.5) -> Iterator[float]:
    count = (upper - lower) / spacing
    if not math.isfinite(count) or lower + spacing * phase <= lower:
        raise ValueError("FLY lattice spacing is not representable for this airspace")
    for index in range(math.ceil(count)):
        value = lower + (index + phase) * spacing
        if value >= upper:
            break
        yield value


def _lattice(geometry: VoxelGeometry, spacing: float, phase=(.5, .5, .5)) -> Iterator[Point3]:
    xs, ys, zs = (tuple(_axis_samples(lo, hi, spacing, offset))
                  for lo, hi, offset in zip(geometry.origin_xyz_m, geometry.upper_xyz_m, phase))
    for z, y, x in product(zs, ys, xs):
        yield x, y, z


def _coincident_lattice_point(
    point: Point3, geometry: VoxelGeometry, spacing: float,
) -> Point3 | None:
    """Find a lattice point represented differently only by roundoff."""
    coordinates = []
    for value, lo, hi in zip(point, geometry.origin_xyz_m, geometry.upper_xyz_m):
        index = round((value - lo) / spacing - 0.5)
        sample = lo + (index + 0.5) * spacing
        allowance = min(spacing / 4, 8 * math.ulp(max(abs(value), abs(lo), abs(hi), spacing)))
        if index < 0 or sample >= hi or abs(value - sample) > allowance:
            return None
        coordinates.append(sample)
    return tuple(coordinates)


def _nearby_pairs(nodes: tuple[Node, ...], radius: float) -> Iterator[tuple[Node, Node]]:
    """Find unordered radius neighbours with a spatial hash and exact metric filter."""
    # Keys use exact floors for the stored floats, including at translated bin faces.
    numerator, denominator = radius.as_integer_ratio()

    def bin_index(value: float) -> int:
        coord_num, coord_den = value.as_integer_ratio()
        return (coord_num * denominator) // (2 * coord_den * numerator)

    bins = defaultdict(list)
    keys = {}
    for node in nodes:
        key = tuple(bin_index(value) for value in _xyz(node))
        bins[key].append(node)
        keys[node.id] = key

    offsets = tuple(product((-1, 0, 1), repeat=3))
    for source in nodes:
        x, y, z = keys[source.id]
        candidates = [
            target for dx, dy, dz in offsets
            for target in bins.get((x + dx, y + dy, z + dz), ())
            if target.id > source.id and math.dist(_xyz(source), _xyz(target)) <= radius
        ]
        for target in sorted(candidates, key=lambda node: node.id):
            yield source, target


def _fly_motions(
    world: WorldModel, nodes: tuple[Node, ...], radius: float, clearance: float, half_height_m=None,
) -> Iterator[FlyMotion]:
    for source, target in _nearby_pairs(nodes, radius):
        for start, end in ((source, target), (target, source)):
            yield FlyMotion(start.id, end.id, check_fly_motion(world, _xyz(start), _xyz(end), clearance, half_height_m=half_height_m))


def _staging_pairs(
    world: WorldModel, nodes: tuple[Node, ...], config: _MotionSettings,
) -> Iterator[StagingPair]:
    for node in nodes:
        walk = _xyz(node)
        stage = (node.x_m, node.y_m, node.z_m + config.staging_height_m)
        position = check_fly_position(world, stage, config.fly_clearance_m, half_height_m=config.flight_half_height_m)
        if not position.valid:
            blocked = TransitionCheck("fly_state", position.reason, position.blocking_voxel_zyx)
            yield StagingPair(node.id, stage, position, blocked, blocked)
            continue
        takeoff = check_takeoff(world, walk, stage, walk_config=config.walk, limits=config.takeoff)
        land = check_land(world, stage, walk, walk_config=config.walk, limits=config.land)
        yield StagingPair(node.id, stage, position, takeoff, land)


def _edge(edge_id: int, source: Node, target: Node, movement: MovementType) -> Edge:
    a, b = _xyz(source), _xyz(target)
    horizontal = math.dist(a[:2], b[:2])
    dz = b[2] - a[2]
    # These transitions have a single, monotone vertical centreline.
    return Edge(edge_id, source.id, target.id, movement, math.dist(a, b),
                horizontal, dz, math.atan2(dz, horizontal))


def build_multimodal_graph(world: WorldModel, config: MultimodalBuildConfig) -> MultimodalBuild:
    """Build and validate a deterministic WALK/FLY graph for one static world."""
    walk_builder = (DeterministicWalkBuilder(config.walk) if config.overhead_policy == "off" else
                    OverheadWalk(config.walk, config.rolling_height_m, config.overhead_policy))
    walk_graph = walk_builder.build(world)
    converted = from_walk_graph(walk_graph)
    walk_nodes = tuple(converted.nodes.values())
    by_walk_id = {node.id: node for node in walk_graph.nodes}
    # The legacy builder checked the forward traversal. Check a reverse traversal
    # before adding the converter's corresponding directed edge.
    edges = [
        edge for edge in converted.edges.values()
        if edge.id % 2 == 0 or walk_builder.check_motion(
            world, by_walk_id[edge.source_id], by_walk_id[edge.target_id],
        )
    ]
    geometry = world.airspace.geometry if world.airspace is not None else None
    candidates = _lattice(geometry, config.fly_spacing_m) if geometry is not None else ()
    assembled = _assemble_roadmap(
        world, config, walk_nodes, edges, candidates,
        next_edge_id=max(converted.edges, default=-1) + 1, lattice_spacing=config.fly_spacing_m,
    )
    return MultimodalBuild(
        assembled.graph, walk_graph, assembled.fly_samples, assembled.fly_motions,
        assembled.staging_pairs, config, world.frame_id, geometry, assembled.fly_available,
    )


@dataclass(frozen=True)
class _RoadmapAssembly:
    graph: DirectedGraph
    fly_samples: tuple[FlySample, ...]
    fly_motions: tuple[FlyMotion, ...]
    staging_pairs: tuple[StagingPair, ...]
    fly_available: bool


def _assemble_roadmap(
    world: WorldModel, config: _MotionSettings, walk_nodes: tuple[Node, ...],
    walk_edges: list[Edge], fly_candidates: Iterable[Point3], *, next_edge_id: int,
    lattice_spacing: float | None = None,
) -> _RoadmapAssembly:
    """Validate aerial samples, share staging nodes and assemble the directed graph."""
    fly_available = config.fly_clearance_m is not None and capabilities_for(world).fly_clearance
    edges = list(walk_edges)
    samples, motions, staging = (), (), ()
    fly_nodes = ()

    if fly_available:
        samples = tuple(FlySample(point, check_fly_position(world, point, config.fly_clearance_m, half_height_m=config.flight_half_height_m))
                        for point in fly_candidates)
        staging = tuple(_staging_pairs(world, walk_nodes, config))
        stages = {pair.xyz_m for pair in staging if pair.usable}
        coincident = (
            {_coincident_lattice_point(point, world.airspace.geometry, lattice_spacing)
             for point in stages} if lattice_spacing is not None else set()
        )
        fly_points = {sample.xyz_m for sample in samples
                      if sample.check.valid and sample.xyz_m not in coincident} | stages
        start_id = max((node.id for node in walk_nodes), default=-1) + 1
        fly_nodes = tuple(Node(start_id + index, *point, NodeMode.FLY)
                          for index, point in enumerate(sorted(fly_points, key=_zyx)))
        fly_by_xyz = {_xyz(node): node for node in fly_nodes}
        fly_by_id = {node.id: node for node in fly_nodes}
        motions = tuple(_fly_motions(world, fly_nodes, config.fly_neighbor_radius_m,
                                    config.fly_clearance_m, config.flight_half_height_m))
        next_id = next_edge_id
        walk_by_id = {node.id: node for node in walk_nodes}
        for motion in motions:
            if motion.check.valid:
                edges.append(_edge(next_id, fly_by_id[motion.source_id],
                                   fly_by_id[motion.target_id], MovementType.FLY))
                next_id += 1
        for pair in staging:
            if not pair.usable:
                continue
            walk, fly = walk_by_id[pair.walk_id], fly_by_xyz[pair.xyz_m]
            if pair.takeoff.valid:
                edges.append(_edge(next_id, walk, fly, MovementType.TAKEOFF))
                next_id += 1
            if pair.land.valid:
                edges.append(_edge(next_id, fly, walk, MovementType.LAND))
                next_id += 1

    graph = DirectedGraph.from_records((*walk_nodes, *fly_nodes), edges)
    validate_graph(graph)
    return _RoadmapAssembly(graph, samples, motions, staging, fly_available)
