"""Uniform and scrambled-Halton sampling for the shared multimodal roadmap."""

from collections import Counter
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from enum import StrEnum
import math
from numbers import Integral

import numpy as np
from scipy.stats import qmc

from .sampling_options import BridgeOptions, BridgeReport, bridge_points, ground_blockers, neighbor_count
from .airspace import VoxelGeometry
from .graph import DirectedGraph, Edge, MovementType, Node, NodeMode
from .graph_snapshot import GraphSnapshot
from .multimodal import (
    FlyMotion, FlySample, StagingPair, _assemble_roadmap, _edge, _motion_settings,
    _nearby_pairs, _positive_float, _snapshot, _validate_motion_settings, _xyz,
)
from .transition_validation import TransitionLimits
from .walk_graph import DeterministicWalkBuilder, WalkBuildConfig, WalkNode, WalkStateCheck
from .world import GridGeometry, WorldModel


class PrmMethod(StrEnum):
    UNIFORM = "uniform_random_mm_prm"
    HALTON = "halton_mm_prm"


@dataclass(frozen=True)
class PrmBuildConfig:
    walk: WalkBuildConfig
    walk_attempts: int
    fly_attempts: int
    walk_neighbor_radius_m: float
    fly_neighbor_radius_m: float
    fly_clearance_m: float | None
    staging_height_m: float
    takeoff: TransitionLimits | None
    land: TransitionLimits | None
    seed: int
    walk_max_candidate_neighbors: int | None = None
    walk_backfill: bool = False
    walk_candidate_check_budget: int | None = None
    walk_target_positions: int | None = None
    bridge: BridgeOptions | None = None
    k_growth: float | None = None

    def __post_init__(self) -> None:
        neighbor_count(1, 2, self.k_growth)
        if self.k_growth is not None and self.walk_max_candidate_neighbors is None:
            raise ValueError("k_growth requires a configured walk_max_candidate_neighbors")
        if self.bridge is not None and not isinstance(self.bridge, BridgeOptions):
            raise TypeError("bridge must be BridgeOptions")
        for name in ("walk_attempts", "fly_attempts", "seed"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, Integral) or value < 0:
                raise ValueError(f"{name} must be a nonnegative integer")
            object.__setattr__(self, name, int(value))
        for name in ("walk_neighbor_radius_m", "fly_neighbor_radius_m",
                     "staging_height_m"):
            object.__setattr__(self, name, _positive_float(name, getattr(self, name)))
        for name, minimum in (("walk_max_candidate_neighbors", 1),
                              ("walk_candidate_check_budget", 0), ("walk_target_positions", 0)):
            value = getattr(self, name)
            if value is not None:
                if isinstance(value, bool) or not isinstance(value, Integral) or value < minimum:
                    raise ValueError(f"{name} must be an integer >= {minimum} or None")
                object.__setattr__(self, name, int(value))
        if type(self.walk_backfill) is not bool or (self.walk_backfill and self.walk_max_candidate_neighbors is None):
            raise ValueError("walk_backfill requires a boolean and an explicit K")
        if self.fly_clearance_m is not None:
            object.__setattr__(self, "fly_clearance_m", _positive_float("fly_clearance_m", self.fly_clearance_m))
        _validate_motion_settings(self)

    @property
    def flight_half_height_m(self):
        return None if self.takeoff is None else self.takeoff.flight_half_height_m

    def settings(self) -> dict:
        settings = _motion_settings(self)
        # PRM density uses the attempt budget. The WALK stride only controls the lattice.
        del settings["walk"]["node_stride_cells"]
        for name in ("walk_max_candidate_neighbors", "walk_candidate_check_budget", "walk_target_positions"):
            if (value := getattr(self, name)) is not None:
                settings[name] = value
        if self.walk_backfill:
            settings["walk_backfill"] = True
        return settings | {
            "walk_attempts": self.walk_attempts, "fly_attempts": self.fly_attempts,
            "walk_neighbor_radius_m": self.walk_neighbor_radius_m, "seed": self.seed,
        }


@dataclass(frozen=True)
class WalkSample:
    xy_m: tuple[float, float]
    check: WalkStateCheck


@dataclass(frozen=True)
class WalkMotion:
    source_id: int
    target_id: int
    valid: bool


@dataclass(frozen=True)
class PrmBuild:
    graph: DirectedGraph
    walk_samples: tuple[WalkSample, ...]
    walk_motions: tuple[WalkMotion, ...]
    fly_samples: tuple[FlySample, ...]
    fly_motions: tuple[FlyMotion, ...]
    staging_pairs: tuple[StagingPair, ...]
    fly_available: bool
    config: PrmBuildConfig
    method: PrmMethod
    ground_geometry: GridGeometry
    airspace_geometry: VoxelGeometry | None
    frame_id: str | None

    def snapshot(
        self, *, graph_revision: str | int, map_id: str | None = None,
        map_revision: str | int | None = None,
    ) -> GraphSnapshot:
        return _snapshot(
            self.graph, self.ground_geometry, self.airspace_geometry, self.frame_id,
            self.fly_available, self.config.settings(), self.method.value,
            graph_revision=graph_revision, map_id=map_id, map_revision=map_revision,
            sampling_metadata={
                "sampling": "scrambled_halton" if self.method is PrmMethod.HALTON else "uniform",
                "seed_streams": {"walk": 0, "fly": 1},
            },
        )


def _candidates(
    method: PrmMethod, count: int, seed: np.random.SeedSequence,
    lower: tuple[float, ...], upper: tuple[float, ...],
) -> Iterator[tuple[float, ...]]:
    if count == 0:
        return
    rng = np.random.default_rng(seed)
    dimension = len(lower)
    if method is PrmMethod.HALTON:
        samples = qmc.Halton(d=dimension, scramble=True, rng=rng).random(count)
    else:
        samples = rng.random((count, dimension))
    origin = np.asarray(lower, dtype=float)
    width = np.asarray(upper, dtype=float) - origin
    for point in origin + samples * width:
        yield tuple(map(float, point))


def _walk_nodes(
    world: WorldModel, accepted: dict[tuple[float, float], float],
) -> tuple[WalkNode, ...]:
    ordered = sorted(accepted, key=lambda xy: (xy[1], xy[0]))
    nodes = []
    for node_id, xy in enumerate(ordered):
        row, col = world.geometry.xy_to_cell(*xy)
        nodes.append(WalkNode(node_id, row, col, *xy, accepted[xy]))
    return tuple(nodes)


@dataclass(frozen=True)
class WalkSampling:
    world: WorldModel
    walk: WalkBuildConfig
    method: PrmMethod
    seed: int
    samples: tuple[WalkSample, ...]
    nodes: tuple[WalkNode, ...]
    rejected: int
    duplicates: int
    status: str
    bridge: BridgeReport = BridgeReport()


def sample_walk_to_target(world: WorldModel, walk: WalkBuildConfig, method: PrmMethod | str,
                          seed: int, *, target: int, attempt_cap: int,
                          candidates: Iterator[tuple[float, float]] | None = None,
                          checker=None, bridge=None) -> WalkSampling:
    """Use a bounded prefix of the production sample stream and retain every decision."""
    for name, value in (("target", target), ("attempt cap", attempt_cap), ("seed", seed)):
        if isinstance(value, bool) or not isinstance(value, Integral) or value < 0:
            raise ValueError(f"{name} must be a nonnegative integer")
    method = PrmMethod(method)
    grid = world.geometry
    origin = grid.origin_x_m, grid.origin_y_m
    upper = origin[0] + grid.cols * grid.resolution_m, origin[1] + grid.rows * grid.resolution_m
    if candidates is None:
        walk_seed = np.random.SeedSequence(seed).spawn(2)[0]
        candidates = _candidates(method, attempt_cap, walk_seed, origin, upper)
    if checker is None:
        checker = DeterministicWalkBuilder(walk)
    points, report = bridge_points(origin, upper, seed, min(target, attempt_cap), bridge,
                                   lambda p: checker.check_state(world, *p),
                                   lambda p: ground_blockers(world, checker, p))
    from itertools import chain

    candidates = chain(points, candidates)
    samples, accepted = [], {}
    rejected = duplicates = 0
    for _ in range(attempt_cap if target else 0):
        xy = next(candidates, None)
        if xy is None:
            break
        check = checker.check_state(world, *xy)
        samples.append(WalkSample(xy, check))
        if not check.valid:
            rejected += 1
        elif xy in accepted:
            duplicates += 1
        else:
            accepted[xy] = check.ground_z_m
            if len(accepted) == target:
                break
    status = "target_reached" if len(accepted) == target else "attempt_budget_exhausted"
    return WalkSampling(world, walk, method, seed, tuple(samples), _walk_nodes(world, accepted),
                        rejected, duplicates, status, report)


def _walk_arcs(
    nodes: tuple[Node, ...], radius: float, candidate_limit: int | None, *, ranked_order: bool = False,
) -> Iterator[tuple[Node, Node]]:
    """Select ordered WALK candidates. An unbounded list preserves radius order."""
    nearby = _nearby_pairs(nodes, radius)
    if candidate_limit is None and not ranked_order:
        for a, b in nearby:
            yield a, b
            yield b, a
        return

    ranked: dict[int, list[tuple[float, int, Node]]] = {node.id: [] for node in nodes}
    for a, b in nearby:
        distance = math.dist(_xyz(a), _xyz(b))
        ranked[a.id].append((distance, b.id, b))
        ranked[b.id].append((distance, a.id, a))
    for source in nodes:
        for _, _, target in sorted(ranked[source.id])[:candidate_limit]:
            yield source, target


def neighbor_candidates(nodes, radius, *, k=None, budget=None, backfill=False):
    """Rank directed XYZ neighbors and apply the pre-validation candidate cap."""
    limit = budget
    if k is not None and not backfill:
        limit = k if budget is None else min(k, budget)
    return _walk_arcs(nodes, radius, limit, ranked_order=k is not None or budget is not None)


def checked_neighbors(arcs, check, *, k=None, backfill=False, is_valid=bool):
    """Preserve the candidate trace, including rejected neighbors before backfill stops."""
    accepted = Counter()
    for source, target in arcs:
        if backfill and accepted[source.id] == k:
            continue
        verdict = check(source, target)
        if backfill and is_valid(verdict):
            accepted[source.id] += 1
        yield source, target, verdict


def walk_candidate_arcs(nodes, config):
    """Rank and cap the candidates that can be visited by the connection policy."""
    return neighbor_candidates(nodes, config.walk_neighbor_radius_m, k=config.walk_max_candidate_neighbors,
                               budget=config.walk_candidate_check_budget, backfill=config.walk_backfill)


def walk_neighbor_checks(
    nodes: tuple[Node, ...], config: PrmBuildConfig, check: Callable[[Node, Node], bool], *,
    arcs: Iterator[tuple[Node, Node]] | None = None,
) -> Iterator[WalkMotion]:
    """Check directed physical neighbors with an optional per-source validation budget."""
    if arcs is None:
        arcs = walk_candidate_arcs(nodes, config)
    for source, target, valid in checked_neighbors(arcs, check, k=config.walk_max_candidate_neighbors,
                                                   backfill=config.walk_backfill):
        yield WalkMotion(source.id, target.id, valid)


def _connect_walk(
    world: WorldModel, builder: DeterministicWalkBuilder, nodes: tuple[Node, ...],
    ground_nodes: tuple[WalkNode, ...], config: PrmBuildConfig,
) -> tuple[tuple[WalkMotion, ...], list[Edge]]:
    originals = {node.id: node for node in ground_nodes}
    by_id = {node.id: node for node in nodes}

    def check(source, target):
        return builder.check_motion(world, originals[source.id], originals[target.id])

    motions = tuple(walk_neighbor_checks(nodes, config, check))
    edges = []
    for motion in motions:
        if motion.valid:
            source, target = by_id[motion.source_id], by_id[motion.target_id]
            edges.append(_edge(len(edges), source, target, MovementType.WALK))
    return motions, edges


def sample_prm_walk(world: WorldModel, config: PrmBuildConfig, method: PrmMethod) -> WalkSampling:
    target = config.walk_target_positions
    return sample_walk_to_target(world, config.walk, method, config.seed,
                                 target=config.walk_attempts if target is None else target,
                                 attempt_cap=config.walk_attempts, bridge=config.bridge)


def build_prm_graph(world: WorldModel, config: PrmBuildConfig, method: PrmMethod | str) -> PrmBuild:
    """Build the existing PRM with configurable WALK neighbor selection."""
    method = PrmMethod(method)
    fly_seed = np.random.SeedSequence(config.seed).spawn(2)[1]
    grid = world.geometry
    builder = DeterministicWalkBuilder(config.walk)
    sampling = sample_prm_walk(world, config, method)
    nodes = tuple(Node(node.id, node.x_m, node.y_m, float(node.z_m), NodeMode.WALK)
                  for node in sampling.nodes)
    walk_motions, walk_edges = _connect_walk(world, builder, nodes, sampling.nodes, config)

    airspace = world.airspace.geometry if world.airspace is not None else None
    fly_points = (_candidates(method, config.fly_attempts, fly_seed,
                              airspace.origin_xyz_m, airspace.upper_xyz_m)
                  if airspace is not None else ())
    assembled = _assemble_roadmap(world, config, nodes, walk_edges, fly_points,
                                  next_edge_id=len(walk_edges))
    return PrmBuild(assembled.graph, sampling.samples, walk_motions, assembled.fly_samples,
                    assembled.fly_motions, assembled.staging_pairs, assembled.fly_available,
                    config, method, grid, airspace, world.frame_id)
