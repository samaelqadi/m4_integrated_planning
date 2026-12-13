"""Production entry point from observed Mapping snapshots to Cost."""

from dataclasses import dataclass, replace
from enum import StrEnum
from threading import RLock

from scipy.stats import binom

from .flight_calibration import adaptive_flight_parameters
from .flight_graph import FlightConfig, FlightMethod
from .graph import DirectedGraph, Edge, MovementType, Node
from .graph_snapshot import GraphSnapshot
from .heading_prm import HeadingPrm
from .incremental_ground import GroundMaintainer
from .incremental_multimodal import MultimodalMaintainer
from .multimodal import MultimodalBuildConfig, _lattice
from .multimodal_heading import Revision, TransitionPolicy
from .prm import PrmBuildConfig
from .prm_calibration import (
    estimate_ground_area, estimated_acceptance_probability, fit_shape_model,
    solve_shape_radius, target_accepted_nodes,
)
from .world import WorldModel


class Profile(StrEnum):
    DEFAULT = "F"
    RESOURCE_EFFICIENT = "I"
    VALIDATION_BASELINE = "A"


TRANSITIONS = TransitionPolicy(tile_m=.55, height_m=.625, attachment_m=.75, checks=4)
ATTEMPT_CEILING = 384


@dataclass(frozen=True)
class SamplingReport:
    target: int
    accepted: int
    attempts: int
    attempt_budget: int
    radius_m: float

    @property
    def shortfall(self) -> int:
        return max(0, self.target - self.accepted)


@dataclass(frozen=True)
class CostInput:
    """One publication, with the v1 graph and heading primitives keyed by its IDs."""

    snapshot: GraphSnapshot
    heading_revision: Revision
    ground_sampling: SamplingReport | None
    flight_sampling: SamplingReport | None

    def to_graph(self) -> DirectedGraph:
        """Return an independently owned sparse graph for a Cost consumer."""
        return self.snapshot.to_graph()


def _ground_calibration(world, walk, checker, previous):
    spacing = world.geometry.resolution_m / 2
    area = estimate_ground_area(world, walk, spacing_m=spacing, checker=checker)
    if previous is not None and (previous[0].valid == area.valid).all():
        return previous
    return area, fit_shape_model(area)


def _ground_budget(target, probability):
    if not target:
        return 0
    lo, hi = min(target, ATTEMPT_CEILING), ATTEMPT_CEILING
    while lo < hi:
        mid = (lo + hi) // 2
        if binom.cdf(target - 1, mid, .8 * probability) <= .05:
            hi = mid
        else:
            lo = mid + 1
    return hi


def _ground_resolver(profile, config, seed):
    def resolve(world, checker, previous):
        if profile is Profile.VALIDATION_BASELINE:
            return replace(config, walk=replace(config.walk, node_stride_cells=1)), None
        calibration = _ground_calibration(world, config.walk, checker, previous)
        area, shape = calibration
        target = target_accepted_nodes(area.valid_area_m2, .35)
        cap = 1.3
        radius = solve_shape_radius(shape, target, 12, max_radius_m=cap)
        backfill = profile is Profile.RESOURCE_EFFICIENT
        return PrmBuildConfig(
            walk=config.walk,
            walk_attempts=_ground_budget(target, estimated_acceptance_probability(
                area.valid_area_m2, area.sampling_area_m2)),
            fly_attempts=24 if world.airspace is not None else 0,
            walk_neighbor_radius_m=radius.radius_m if radius.status == "ok" else cap,
            fly_neighbor_radius_m=config.fly_neighbor_radius_m,
            fly_clearance_m=config.fly_clearance_m, staging_height_m=config.staging_height_m,
            takeoff=config.takeoff, land=config.land, seed=seed,
            walk_target_positions=target, walk_backfill=backfill,
            walk_max_candidate_neighbors=9 if backfill else None,
            walk_candidate_check_budget=18 if backfill else None,
        ), calibration
    return resolve


def _predicted_lattice_support(world, volume, pitch):
    geometry = world.airspace.geometry
    for p in _lattice(geometry, pitch):
        idx = tuple(min(n - 1, int((v - o) / dx)) for v, o, dx, n in
                    zip(p, geometry.origin_xyz_m, volume.pitch_xyz_m, volume.valid_xyz.shape))
        if volume.valid_xyz[idx]:
            return True
    return False


def _flight_resolver(profile, seed):
    def resolve(world, context, clearance):
        volume, shape, span, _ = context
        if profile is Profile.VALIDATION_BASELINE:
            pitch = min(.50, max(.375, 1.25 * span))
            if volume.valid_m3 and not _predicted_lattice_support(world, volume, pitch):
                pitch = next((s for s in (.375, .50) if _predicted_lattice_support(world, volume, s)), pitch)
            return FlightConfig(clearance, spacing_m=pitch, radius_m=1.75 * pitch, seed=0)
        plan = adaptive_flight_parameters(
            volume, shape, spacing_m=.65, target_degree=8, radius_cap_m=1.35,
            attempt_cap=ATTEMPT_CEILING,
        )
        return FlightConfig(clearance, radius_m=plan["shape_radius_m"] or 1.35, k=6,
                            check_budget=12, attempts=plan["attempt_budget"],
                            accepted_target=plan["accepted_target"], seed=seed)
    return resolve


def _project(revision):
    nodes = (Node(i, x, y, z, mode) for i, (x, y, z, _, mode) in revision.states.items())
    edges = (
        Edge(i, source, target,
             edge.movement if isinstance(edge.movement, MovementType) else MovementType.WALK,
             edge.length_m, edge.horizontal_length_m, edge.delta_z_m, edge.slope_rad)
        for i, (source, target, edge) in revision.edges.items()
    )
    return DirectedGraph.from_records(nodes, edges)


class GraphGenerator:
    """Maintain one approved profile for one Mapping stream and fixed grid frame."""

    def __init__(self, map_id: str, config: MultimodalBuildConfig, *,
                 profile: Profile | str = Profile.DEFAULT, seed: int = 7, rotation_enabled=True):
        if type(rotation_enabled) is not bool:
            raise ValueError("expected a rotation capability flag")
        if not isinstance(map_id, str) or not map_id.strip():
            raise ValueError("map_id must be a nonempty string")
        if not isinstance(config, MultimodalBuildConfig):
            raise TypeError("config must be a MultimodalBuildConfig")
        if type(seed) is not int or seed < 0:
            raise ValueError("seed must be a nonnegative integer")
        self._map_id, self._profile, self._config, self._seed = map_id, Profile(profile), config, seed
        baseline = self._profile is Profile.VALIDATION_BASELINE
        g = "h4" if baseline else (
            "heading_halton_backfill" if self._profile is Profile.RESOURCE_EFFICIENT else "heading_halton_radius"
        )
        f = FlightMethod.LATTICE if baseline else FlightMethod.HALTON_BACKFILL
        ground = GroundMaintainer(g, seed, _ground_resolver(self._profile, config, seed), rotation_enabled=rotation_enabled)
        self._engine = MultimodalMaintainer(ground, f, _flight_resolver(self._profile, seed), TRANSITIONS)
        self._lock = RLock()
        self._latest = -1
        self._current: CostInput | None = None

    @property
    def current(self) -> CostInput | None:
        """Latest complete publication, or None during an update or after failure."""
        return self._current

    def update(self, world: WorldModel, *, map_revision: int) -> CostInput:
        with self._lock:
            result = self.update_heading(world, map_revision=map_revision)
            ground = None
            if isinstance(result.ground, HeadingPrm):
                g = result.ground
                opts = g.settings
                ground = SamplingReport(opts.walk_target_positions, g.physical_positions,
                                        g.sampling_attempts, opts.walk_attempts, opts.walk_neighbor_radius_m)
            flight = None
            if result.flight.method is FlightMethod.HALTON_BACKFILL:
                f = result.flight
                flight = SamplingReport(f.config.accepted_target, len(f.graph.nodes),
                                        len(f.samples), f.config.attempts, f.config.radius_m)
            rev = result.revision
            snapshot = GraphSnapshot(_project(rev), graph_revision=rev.number, map_id=self._map_id,
                                     map_revision=rev.map_revision, algorithm=self._profile.value,
                                     settings={"frame_id":world.frame_id, "seed":self._seed})
            self._current = CostInput(snapshot, rev, ground, flight)
            return self._current

    def update_heading(self, world, *, map_revision, anchor=None):
        """Native stack path without a second, heading-free geometry export."""
        with self._lock:
            if type(map_revision) is not int or map_revision <= self._latest:
                raise ValueError("map revision must increase")
            self._latest = map_revision
            self._current = None
            if not isinstance(world, WorldModel):
                raise TypeError("expected a WorldModel snapshot")
            cfg = self._config
            result = self._engine.update(world, cfg.walk, cfg.fly_clearance_m, cfg.takeoff,
                                         cfg.land, map_revision=map_revision, anchor=anchor)
            return result
