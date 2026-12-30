"""Production entry point from observed Mapping snapshots to Cost."""

from dataclasses import dataclass, replace
from enum import StrEnum
import warnings
from threading import RLock

from scipy.stats import binom

from .mission1_parameters import flight_sample_target
from .sampling_options import BridgeOptions, neighbor_count, scaled_attempt_ceiling
from .flight_calibration import adaptive_flight_parameters
from .flight_graph import FlightConfig, FlightMethod
from .graph import DirectedGraph, Edge, MovementType, Node
from .graph_snapshot import GraphSnapshot
from .heading_prm import HeadingPrm
from .incremental_ground import GroundMaintainer
from .incremental_multimodal import MultimodalMaintainer
from .landing_search import LandingSearchOptions
from .multimodal import MultimodalBuildConfig, _lattice, _positive_float
from .multimodal_heading import Revision, TransitionPolicy
from .prm import PrmBuildConfig
from .prm_calibration import (
    estimate_ground_area, estimated_acceptance_probability, fit_shape_model,
    solve_shape_radius, target_accepted_nodes,
)
from .world import WorldModel


class Profile(StrEnum):
    RESOURCE_EFFICIENT = "I"
    DEFAULT = "I"
    VALIDATION_BASELINE = "A"
    ALTERNATIVE = "F"


TRANSITIONS = TransitionPolicy(tile_m=.55, height_m=.625, attachment_m=.75, checks=4)
ATTEMPT_CEILING = 384


@dataclass(frozen=True)
class ProfileSettings:
    """Tuning inputs shared by the existing F, I and A recipes."""

    transitions: TransitionPolicy = TRANSITIONS
    ground_spacing_m: float = .35
    ground_radius_cap_m: float = 1.3
    flight_spacing_m: float = .65
    flight_radius_cap_m: float = 1.35
    ground_degree: int = 12
    flight_degree: int = 8
    ground_k: int = 9
    ground_check_budget: int = 18
    flight_k: int = 6
    flight_check_budget: int = 12
    attempt_ceiling: int = ATTEMPT_CEILING
    ground_attempts_per_m2: float | None = None
    flight_attempts_per_m3: float | None = None
    ground_degree_growth: float | None = None
    flight_degree_growth: float | None = None
    ground_k_growth: float | None = None
    flight_k_growth: float | None = None
    ground_bridge: BridgeOptions | None = None
    flight_bridge: BridgeOptions | None = None
    rebuild_on_growth: bool = False
    landing_search: LandingSearchOptions | None = None
    # Validation-baseline lattice. None keeps the original lattice recipe.
    ground_lattice_spacing_m: float | None = None
    ground_lattice_phase: float = .5
    flight_lattice_spacing_m: float | None = None
    flight_lattice_ratio: float = 1.75
    flight_lattice_phase: float = .5
    flight_probe_limit: int = 100_000

    def __post_init__(self):
        for name in ("ground_lattice_spacing_m", "flight_lattice_spacing_m"):
            if (value := getattr(self, name)) is not None:
                _positive_float(name, value)
        _positive_float("flight_lattice_ratio", self.flight_lattice_ratio)
        for name in ("ground_lattice_phase", "flight_lattice_phase"):
            if not 0 <= getattr(self, name) <= 1:
                raise ValueError(f"{name} must be between 0 and 1")
        if type(self.flight_probe_limit) is not int or self.flight_probe_limit < 1:
            raise ValueError("flight_probe_limit must be a positive integer")
        if type(self.rebuild_on_growth) is not bool:
            raise TypeError("rebuild_on_growth must be a boolean")
        if not isinstance(self.transitions, TransitionPolicy):
            raise TypeError("transitions must be a TransitionPolicy")
        for name in ("ground_spacing_m", "flight_spacing_m", "ground_radius_cap_m", "flight_radius_cap_m"):
            _positive_float(name, getattr(self,name))
        for name in ("ground_degree", "flight_degree", "ground_k", "flight_k",
                     "ground_check_budget", "flight_check_budget", "attempt_ceiling"):
            value = getattr(self,name)
            if type(value) is not int or value < 1:
                raise ValueError(f"{name} must be a positive integer")
        for name in ("ground_attempts_per_m2", "flight_attempts_per_m3", "ground_degree_growth",
                     "flight_degree_growth", "ground_k_growth", "flight_k_growth"):
            if (value := getattr(self, name)) is not None:
                _positive_float(name, value)
        for mode in ("ground", "flight"):
            bridge = getattr(self, f"{mode}_bridge")
            if bridge is not None and not isinstance(bridge, BridgeOptions):
                raise TypeError(f"{mode}_bridge must be BridgeOptions")
            if getattr(self,f"{mode}_check_budget") < getattr(self,f"{mode}_k"):
                raise ValueError(f"{mode}_check_budget must cover {mode}_k")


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


def _ground_budget(target, probability, ceiling=None):
    if not target:
        return 0
    ceiling = ATTEMPT_CEILING if ceiling is None else ceiling
    lo, hi = min(target, ceiling), ceiling
    while lo < hi:
        mid = (lo + hi) // 2
        if binom.cdf(target - 1, mid, .8 * probability) <= .05:
            hi = mid
        else:
            lo = mid + 1
    return hi


def _ground_resolver(profile, config, seed, settings):
    def resolve(world, checker, previous):
        if profile is Profile.VALIDATION_BASELINE:
            stride = 1
            if settings.ground_lattice_spacing_m is not None:
                stride = max(1, round(settings.ground_lattice_spacing_m / world.geometry.resolution_m))
            return replace(config, walk=replace(config.walk, node_stride_cells=stride)), None
        calibration = _ground_calibration(world, config.walk, checker, previous)
        area, shape = calibration
        target = target_accepted_nodes(area.valid_area_m2, settings.ground_spacing_m)
        cap = settings.ground_radius_cap_m
        degree = neighbor_count(settings.ground_degree, target, settings.ground_degree_growth)
        radius = solve_shape_radius(shape, target, degree, max_radius_m=cap)
        ceiling = scaled_attempt_ceiling(settings.attempt_ceiling, area.valid_area_m2, settings.ground_attempts_per_m2)
        backfill = profile is Profile.RESOURCE_EFFICIENT
        return PrmBuildConfig(
            walk=config.walk,
            walk_attempts=_ground_budget(target, estimated_acceptance_probability(
                area.valid_area_m2, area.sampling_area_m2), ceiling),
            fly_attempts=24 if world.airspace is not None and config.fly_clearance_m is not None else 0,
            walk_neighbor_radius_m=radius.radius_m if radius.status == "ok" else cap,
            fly_neighbor_radius_m=config.fly_neighbor_radius_m,
            fly_clearance_m=config.fly_clearance_m, staging_height_m=config.staging_height_m,
            takeoff=config.takeoff, land=config.land, seed=seed,
            walk_target_positions=target, walk_backfill=backfill,
            walk_max_candidate_neighbors=settings.ground_k if backfill else None,
            walk_candidate_check_budget=settings.ground_check_budget if backfill else None,
            k_growth=settings.ground_k_growth if backfill else None, bridge=settings.ground_bridge,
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


def _flight_resolver(profile, seed, settings):
    def resolve(world, context, clearance):
        volume, shape, span, _ = context
        if profile is Profile.VALIDATION_BASELINE:
            if settings.flight_lattice_spacing_m is not None:
                pitch = settings.flight_lattice_spacing_m
                return FlightConfig(clearance, spacing_m=pitch, radius_m=pitch * settings.flight_lattice_ratio,
                                    lattice_phase=(settings.flight_lattice_phase,) * 3)
            pitch = min(.50, max(.375, 1.25 * span))
            if volume.valid_m3 and not _predicted_lattice_support(world, volume, pitch):
                pitch = next((s for s in (.375, .50) if _predicted_lattice_support(world, volume, s)), pitch)
            return FlightConfig(clearance, spacing_m=pitch, radius_m=1.75 * pitch, seed=0)
        target = flight_sample_target(volume.valid_m3, settings.flight_spacing_m)
        degree = neighbor_count(settings.flight_degree, target, settings.flight_degree_growth)
        ceiling = scaled_attempt_ceiling(settings.attempt_ceiling, volume.valid_m3, settings.flight_attempts_per_m3)
        plan = adaptive_flight_parameters(
            volume, shape, spacing_m=settings.flight_spacing_m, target_degree=degree,
            radius_cap_m=settings.flight_radius_cap_m, attempt_cap=ceiling,
        )
        return FlightConfig(clearance, radius_m=plan["shape_radius_m"] or settings.flight_radius_cap_m, k=settings.flight_k,
                            check_budget=settings.flight_check_budget, attempts=plan["attempt_budget"],
                            accepted_target=plan["accepted_target"], seed=seed,
                            k_growth=settings.flight_k_growth, bridge=settings.flight_bridge)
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
                 profile: Profile | str = Profile.DEFAULT, seed: int = 7,
                 settings: ProfileSettings | None = None, rotation_enabled: bool = True,
                 require_transition_height: bool = True):
        if not isinstance(map_id, str) or not map_id.strip():
            raise ValueError("map_id must be a nonempty string")
        if not isinstance(config, MultimodalBuildConfig):
            raise TypeError("config must be a MultimodalBuildConfig")
        if type(seed) is not int or seed < 0:
            raise ValueError("seed must be a nonnegative integer")
        if type(rotation_enabled) is not bool:
            raise ValueError("expected a rotation capability flag")
        self._map_id, self._profile, self._config, self._seed = map_id, Profile(profile), config, seed
        baseline = self._profile is Profile.VALIDATION_BASELINE
        g = "h4" if baseline else (
            "heading_halton_backfill" if self._profile is Profile.RESOURCE_EFFICIENT else "heading_halton_radius"
        )
        f = FlightMethod.LATTICE if baseline else FlightMethod.HALTON_BACKFILL
        settings = ProfileSettings(attempt_ceiling=ATTEMPT_CEILING) if settings is None else settings
        if not isinstance(settings, ProfileSettings):
            raise TypeError("settings must be ProfileSettings")
        if config.fly_clearance_m is None:
            warnings.warn("Flight clearance is unspecified. Generating WALK only.", stacklevel=2)
        elif require_transition_height:
            for name, limits in (("takeoff",config.takeoff),("land",config.land)):
                minimum = max(limits.min_staging_height_m, limits.airborne_half_height_m + limits.lift_gap_m)
                if settings.transitions.height_m < minimum:
                    raise ValueError(f"transitions.height_m must be >= {minimum:g} m for {name}")
        ground = GroundMaintainer(
            g, seed, _ground_resolver(self._profile, config, seed, settings),
            height=config.rolling_height_m, overhead_policy=config.overhead_policy,
            rotation_enabled=rotation_enabled)
        self._settings = settings
        self._engine = MultimodalMaintainer(ground, f, _flight_resolver(self._profile, seed, settings),
                                          settings.transitions,
                                          rebuild_on_growth=settings.rebuild_on_growth,
                                          max_probes=settings.flight_probe_limit,
                                          landing_search=settings.landing_search)
        self._lock = RLock()
        self._latest = -1
        self._current: CostInput | None = None

    @property
    def current(self) -> CostInput | None:
        """Latest complete publication, or None during an update or after failure."""
        return self._current

    def update(self, world: WorldModel, *, map_revision: int) -> CostInput:
        with self._lock:
            result = self._advance(world, map_revision, None)
            ground = None
            if isinstance(result.ground, HeadingPrm):
                g = result.ground
                opts = g.settings
                ground = SamplingReport(opts.walk_target_positions, g.physical_positions,
                                        g.sampling_attempts, opts.walk_attempts, opts.walk_neighbor_radius_m)
            flight = None
            if result.flight is not None and result.flight.method is FlightMethod.HALTON_BACKFILL:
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
        """Publish an anchored, heading-aware revision for V5 and the native planner."""
        with self._lock:
            return self._advance(world, map_revision, anchor)

    def _advance(self, world, map_revision, anchor):
        if type(map_revision) is not int or map_revision <= self._latest:
            raise ValueError("map revision must increase")
        self._latest = map_revision
        self._current = None
        if not isinstance(world, WorldModel):
            raise TypeError("expected a WorldModel snapshot")
        cfg = self._config
        if cfg.overhead_policy != "off" and world.airspace is None:
            warnings.warn("No overhead observations available for WALK.", stacklevel=3)
        if (self._profile is Profile.VALIDATION_BASELINE
                and self._settings.ground_lattice_spacing_m is not None):
            stride = max(1, round(self._settings.ground_lattice_spacing_m / world.geometry.resolution_m))
            phase = self._settings.ground_lattice_phase
            offset = 0 if phase == .5 else round(phase * (stride - 1))
            self._engine.ground.lattice_phase = (offset, offset)
        return self._engine.update(world, cfg.walk, cfg.fly_clearance_m, cfg.takeoff,
                                   cfg.land, map_revision=map_revision, anchor=anchor)
