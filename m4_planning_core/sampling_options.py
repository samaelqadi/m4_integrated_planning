"""Opt-in experimental sampling and neighbour policies."""

from dataclasses import dataclass
import math

import numpy as np


def neighbor_count(fixed, n, coefficient=None):
    """Use fixed K or ceil(c ln N), bounded by the available neighbours."""
    if coefficient is None:
        return fixed
    if not math.isfinite(coefficient) or coefficient <= 0:
        raise ValueError("growth coefficient must be finite and positive")
    return max(1, min(n - 1, math.ceil(coefficient * math.log(max(1, n)))))


def prm_star_coefficient(dimension):
    if dimension not in (2, 3):
        raise ValueError("dimension must be two or three")
    return math.e * (1 + 1 / dimension)


def scaled_attempt_ceiling(fixed, valid_measure, attempts_per_unit=None):
    if attempts_per_unit is None:
        return fixed
    if not math.isfinite(attempts_per_unit) or attempts_per_unit <= 0:
        raise ValueError("attempt density must be finite and positive")
    return max(fixed, math.ceil(valid_measure * attempts_per_unit))


@dataclass(frozen=True)
class BridgeOptions:
    share: float
    length_m: float
    proposal_budget: int

    def __post_init__(self):
        if not 0 <= self.share <= 1 or not math.isfinite(self.length_m) or self.length_m <= 0:
            raise ValueError("bridge requires a share in [0,1] and positive finite length")
        if type(self.proposal_budget) is not int or self.proposal_budget < 0:
            raise ValueError("bridge proposal budget must be a nonnegative integer")


@dataclass(frozen=True)
class BridgeReport:
    requested: int = 0
    proposals: int = 0
    checks: int = 0
    accepted: int = 0
    unknown_only: int = 0


def bridge_points(lower, upper, seed, target, options, check, blockers):
    """Sample symmetric pairs. Only checked midpoints with two blocked ends qualify.

    'blockers' returns the observed occupancy classes touching a rejected end.
    Map boundaries and terrain failures alone never count as passage walls.
    """
    if options is None or not target:
        return (), BridgeReport()
    requested = math.ceil(target * options.share)
    rng = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(len(lower), 127)))
    points = {}
    checks = proposals = unknown = 0
    while proposals < options.proposal_budget and len(points) < requested:
        proposals += 1
        midpoint = rng.uniform(lower, upper)
        direction = rng.normal(size=len(lower))
        norm = np.linalg.norm(direction)
        if not norm:
            continue
        offset = direction * (options.length_m / (2 * norm))
        ends = midpoint - offset, midpoint + offset
        if any(np.any(p <= lower) or np.any(p >= upper) for p in ends):
            continue
        a, b = (tuple(map(float, p)) for p in ends)
        checks += 1
        if check(a).valid:
            continue
        checks += 1
        if check(b).valid:
            continue
        left, right = blockers(a), blockers(b)
        if not left or not right:
            continue
        p = tuple(map(float, midpoint))
        checks += 1
        if p not in points and check(p).valid:
            points[p] = None
            unknown += left == right == {"unknown"}
    return tuple(points), BridgeReport(requested, proposals, checks, len(points), unknown)


def ground_blockers(world, checker, point):
    from .world import Occupancy

    cells = checker._footprint_cells(world.geometry, *point, checker.config.footprint_radius_m)
    codes = {world.occupancy[row, col] for row, col in cells}
    return {name for code, name in ((Occupancy.UNKNOWN, "unknown"), (Occupancy.OCCUPIED, "occupied"))
            if code in codes}


def flight_blockers(world, point, radius, half_height):
    """Classify both observed obstacle types in the actual stationary envelope."""
    from .airspace import VoxelOccupancy

    air = world.airspace
    grid = air.geometry
    extents = (radius, radius, radius if half_height is None else half_height)
    result = set()
    axes = []
    for value, origin, extent, count in zip(point, grid.origin_xyz_m, extents, grid.shape_zyx[::-1]):
        lo = math.floor((value - extent - origin) / grid.resolution_m)
        hi = math.floor((value + extent - origin) / grid.resolution_m)
        axes.append(range(max(0, lo - 1), min(count, hi + 2)))
    from itertools import product
    for x, y, z in product(*axes):
        code = air.occupancy[z, y, x]
        if code == VoxelOccupancy.FREE:
            continue
        lower, upper = grid.voxel_bounds((z, y, x))
        gaps = [max(lo - p, p - hi, 0.) for p, lo, hi in zip(point, lower, upper)]
        if half_height is None:
            hit = math.hypot(*gaps) <= radius + 1e-9
        else:
            hit = math.hypot(*gaps[:2]) <= radius + 1e-9 and gaps[2] <= half_height + 1e-9
        if hit:
            result.add("unknown" if code == VoxelOccupancy.UNKNOWN else "occupied")
    return result
