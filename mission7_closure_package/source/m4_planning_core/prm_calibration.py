"""Calibration of positional WALK PRMs using the represented ground map."""

from dataclasses import dataclass
from itertools import combinations
import math
from numbers import Integral

import numpy as np
from scipy.signal import fftconvolve

from .graph import DirectedGraph, Node, NodeMode
from .prm import PrmBuild, PrmBuildConfig, PrmMethod, WalkSampling, _connect_walk, sample_walk_to_target
from .walk_graph import DeterministicWalkBuilder, WalkBuildConfig
from .world import WorldModel


def _nonnegative(name: str, value: float) -> None:
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"{name} must be finite and nonnegative")


def _positive(name: str, value: float) -> None:
    _nonnegative(name, value)
    if value == 0:
        raise ValueError(f"{name} must be positive")


def _count(name: str, value: int) -> None:
    if isinstance(value, bool) or not isinstance(value, Integral) or value < 0:
        raise ValueError(f"{name} must be a nonnegative integer")


def target_accepted_nodes(valid_area_m2: float, spacing_m: float) -> int:
    """Round up the requested density to a whole number of accepted positions."""
    _nonnegative("valid area", valid_area_m2)
    _positive("spacing", spacing_m)
    return math.ceil(valid_area_m2 / spacing_m ** 2)


def estimated_acceptance_probability(valid_area_m2: float, sampling_area_m2: float) -> float:
    _nonnegative("valid area", valid_area_m2)
    _nonnegative("sampling area", sampling_area_m2)
    if valid_area_m2 > sampling_area_m2:
        raise ValueError("valid area exceeds sampling area")
    return valid_area_m2 / sampling_area_m2 if sampling_area_m2 else 0.0


def estimated_sampling_attempts(target: int, probability: float) -> int | None:
    """Return the rounded-up expectation or None for a positive unreachable target."""
    _count("target", target)
    _nonnegative("probability", probability)
    if probability > 1:
        raise ValueError("probability cannot exceed one")
    if target == 0:
        return 0
    return math.ceil(target / probability) if probability else None


def expected_candidate_degree(accepted: int, valid_area_m2: float, mean_disk_area_m2: float) -> float:
    """Expected degree for independent samples uniform over the valid ground."""
    _count("accepted", accepted)
    probability = estimated_acceptance_probability(mean_disk_area_m2, valid_area_m2)
    return max(0, accepted - 1) * probability


@dataclass(frozen=True)
class RadiusChoice:
    status: str
    radius_m: float | None = None
    max_expected_degree: float | None = None
    uncapped_radius_m: float | None = None


def _radius_precheck(accepted, area, target_degree, max_radius_m) -> RadiusChoice | None:
    _count("accepted", accepted)
    _nonnegative("valid area", area)
    _nonnegative("target degree", target_degree)
    _positive("maximum radius", max_radius_m)
    maximum = float(max(0, accepted - 1))
    if target_degree == 0:
        return RadiusChoice("ok", radius_m=0.0)
    if area == 0:
        return RadiusChoice("no_valid_area", max_expected_degree=0.0)
    if accepted < 2:
        return RadiusChoice("insufficient_nodes", max_expected_degree=0.0)
    if target_degree > maximum:
        return RadiusChoice("impossible_degree", max_expected_degree=maximum)
    return None


def original_radius(accepted: int, valid_area_m2: float, target_degree: float, *,
                    max_radius_m: float) -> RadiusChoice:
    """Evaluate the full-circle approximation subject to the configured radius cap."""
    failure = _radius_precheck(accepted, valid_area_m2, target_degree, max_radius_m)
    if failure is not None:
        return failure
    radius = math.sqrt(target_degree * valid_area_m2 / (math.pi * (accepted - 1)))
    degree_at_cap = min(accepted - 1, (accepted - 1) * math.pi * max_radius_m ** 2 / valid_area_m2)
    if radius > max_radius_m:
        return RadiusChoice("max_radius_exceeded", max_expected_degree=degree_at_cap,
                            uncapped_radius_m=radius)
    return RadiusChoice("ok", radius, degree_at_cap, radius)


@dataclass(frozen=True)
class GroundArea:
    valid: np.ndarray
    dx_m: float
    dy_m: float
    sampling_area_m2: float
    valid_area_m2: float


def estimate_ground_area(world: WorldModel, walk: WalkBuildConfig, *, spacing_m: float = 0.02,
                         max_probes: int = 250_000, checker=None) -> GroundArea:
    """Integrate stationary WALK validity over a uniform midpoint quadrature grid."""
    _positive("probe spacing", spacing_m)
    _count("max probes", max_probes)
    grid = world.geometry
    width, height = grid.cols * grid.resolution_m, grid.rows * grid.resolution_m
    nx, ny = math.ceil(width / spacing_m), math.ceil(height / spacing_m)
    if nx * ny > max_probes:
        raise ValueError("ground quadrature exceeds max_probes")
    dx, dy = width / nx, height / ny
    x = grid.origin_x_m + (np.arange(nx) + 0.5) * dx
    y = grid.origin_y_m + (np.arange(ny) + 0.5) * dy
    if checker is None:
        checker = DeterministicWalkBuilder(walk)
    mask = np.fromiter((checker.check_state(world, px, py).valid for py in y for px in x),
                       dtype=bool, count=nx * ny).reshape(ny, nx)
    mask.flags.writeable = False
    sampling_area = width * height
    return GroundArea(mask, dx, dy, sampling_area, sampling_area * (int(mask.sum()) / mask.size))


@dataclass(frozen=True)
class GroundShape:
    valid_area_m2: float
    distances_m: np.ndarray
    cumulative_probability: np.ndarray

    def mean_valid_disk_area(self, radius_m: float) -> float:
        _nonnegative("radius", radius_m)
        return self.valid_area_m2 * float(np.interp(radius_m, self.distances_m,
                                                    self.cumulative_probability))

    def expected_degree(self, accepted: int, radius_m: float) -> float:
        return expected_candidate_degree(accepted, self.valid_area_m2,
                                         self.mean_valid_disk_area(radius_m))


def fit_shape_model(area: GroundArea) -> GroundShape:
    """Estimate the valid-pair distance CDF using the ground mask autocorrelation."""
    if area.valid_area_m2 == 0:
        return GroundShape(0.0, np.array([0.0]), np.array([0.0]))
    mask = area.valid.astype(float)
    ny, nx = mask.shape
    correlation = fftconvolve(mask, mask[::-1, ::-1], mode="full")
    counts = np.rint(correlation).clip(min=0)
    ry = np.arange(1 - ny, ny) * area.dy_m
    rx = np.arange(1 - nx, nx) * area.dx_m
    distances = np.hypot(ry[:, None], rx)
    # Within-cell pairs have no resolved location. Spread their probability
    # over the first half-cell via interpolation to avoid a nonzero degree at R=0.
    distances[ny - 1, nx - 1] = min(area.dx_m, area.dy_m) / 2
    positive = counts > 0
    support, bins = np.unique(distances[positive], return_inverse=True)
    cumulative = np.cumsum(np.bincount(bins, weights=counts[positive]))
    return GroundShape(area.valid_area_m2, np.r_[0.0, support], np.r_[0.0, cumulative / cumulative[-1]])


def solve_shape_radius(model: GroundShape, accepted: int, target_degree: float, *,
                       max_radius_m: float) -> RadiusChoice:
    """Find the smallest radius satisfying the interpolated CDF within the cap."""
    failure = _radius_precheck(accepted, model.valid_area_m2, target_degree, max_radius_m)
    if failure is not None:
        return failure
    maximum = model.expected_degree(accepted, max_radius_m)
    if target_degree > maximum:
        return RadiusChoice("max_radius_exceeded", max_expected_degree=maximum)
    # Invert the piecewise-linear numerical CDF. Left search picks the first
    # point on a plateau, including when the target degree is N-1.
    p = target_degree / (accepted - 1)
    index = int(np.searchsorted(model.cumulative_probability, p, side="left"))
    radius = float(np.interp(p, model.cumulative_probability[index - 1:index + 1],
                            model.distances_m[index - 1:index + 1]))
    return RadiusChoice("ok", min(radius, max_radius_m), maximum)


def build_sampled_ground_prm(world: WorldModel, config: PrmBuildConfig, method: PrmMethod | str,
                             sampling: WalkSampling) -> PrmBuild:
    """Connect the already validated ground sample prefix with the production validator."""
    method = PrmMethod(method)
    if world.airspace is not None or config.fly_attempts != 0:
        raise ValueError("calibrated ground build requires a ground-only world and zero FLY attempts")
    if (world is not sampling.world or config.walk != sampling.walk or config.seed != sampling.seed
            or config.walk_attempts != len(sampling.samples) or method != sampling.method):
        raise ValueError("sample prefix does not match the requested ground build")
    nodes = tuple(Node(node.id, node.x_m, node.y_m, float(node.z_m), NodeMode.WALK)
                  for node in sampling.nodes)
    motions, edges = _connect_walk(world, DeterministicWalkBuilder(config.walk), nodes,
                                  sampling.nodes, config)
    return PrmBuild(DirectedGraph.from_records(nodes, edges), sampling.samples, motions, (), (), (),
                    False, config, method, world.geometry, None, world.frame_id)

def xyz_calibration_check(positions, radius_m):
    """Compare uncensored radius neighborhoods on identical planar and XYZ samples."""
    count = len(positions)
    xy_pairs = xyz_pairs = distinct_z = 0
    for source, target in combinations(positions, 2):
        if math.dist(source[:2], target[:2]) <= radius_m:
            xy_pairs += 2
            if math.dist(source, target) <= radius_m:
                xyz_pairs += 2
            if source[2] != target[2]:
                distinct_z += 2
    return {"xy_directed_pairs": xy_pairs, "xyz_directed_pairs": xyz_pairs,
            "xy_only_directed_pairs": xy_pairs - xyz_pairs, "xy_pairs_with_height_change": distinct_z,
            "xy_mean_degree": xy_pairs / count if count else None,
            "xyz_mean_degree": xyz_pairs / count if count else None}
