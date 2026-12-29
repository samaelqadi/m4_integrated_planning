"""Continuous clearance for stationary and straight-line FLY states."""

from dataclasses import dataclass
from itertools import product
import math
from numbers import Real
from typing import Literal

import numpy as np

from .airspace import Point3, VoxelIndex, VoxelOccupancy
from .world import WorldModel


FlyFailure = Literal["airspace_unavailable", "outside_bounds", "occupied", "unknown"]
_GEOMETRY_TOLERANCE_M = 1e-9


@dataclass(frozen=True)
class FlyClearanceCheck:
    reason: FlyFailure | None = None
    blocking_voxel_zyx: VoxelIndex | None = None

    @property
    def valid(self) -> bool:
        return self.reason is None


def _clip_axis(delta: float, lower: float, upper: float) -> tuple[float, float] | None:
    """Clip the segment parameter to an interval along one axis."""
    if delta == 0.0:
        return (0.0, 1.0) if lower <= 0.0 <= upper else None
    first, last = sorted((lower / delta, upper / delta))
    enter, leave = max(0.0, first), min(1.0, last)
    return (enter, leave) if enter <= leave else None


def _hits_box(delta: Point3, lower: Point3, upper: Point3) -> bool:
    enter, leave = 0.0, 1.0
    for direction, lo, hi in zip(delta, lower, upper):
        interval = _clip_axis(direction, lo, hi)
        if interval is None:
            return False
        enter, leave = max(enter, interval[0]), min(leave, interval[1])
        if enter > leave:
            return False
    return True


def _near_point(
    point: tuple[float, ...], delta: tuple[float, ...], interval: tuple[float, float],
    radius: float,
) -> bool:
    """Check distance from a point to a clipped segment in two or three axes."""
    length = math.hypot(*delta)
    if length == 0.0:
        return math.hypot(*point) <= radius

    direction = tuple(value / length for value in delta)
    projection = math.fsum(p * u for p, u in zip(point, direction))
    along = min(interval[1] * length, max(interval[0] * length, projection))
    return math.hypot(*(p - along * u for p, u in zip(point, direction))) <= radius


def _hits_rounded_voxel(delta: Point3, lower: Point3, upper: Point3, radius: float) -> bool:
    """Check a centreline against a voxel expanded by a sphere, relative to its start."""
    expanded_lo = tuple(value - radius for value in lower)
    expanded_hi = tuple(value + radius for value in upper)
    if not _hits_box(delta, expanded_lo, expanded_hi):
        return False

    # The rounded box is the union of face slabs, edge cylinders and corner balls.
    for axis, perpendicular in enumerate(((1, 2), (0, 2), (0, 1))):
        slab_lo, slab_hi = list(lower), list(upper)
        slab_lo[axis], slab_hi[axis] = expanded_lo[axis], expanded_hi[axis]
        if _hits_box(delta, slab_lo, slab_hi):
            return True

        interval = _clip_axis(delta[axis], lower[axis], upper[axis])
        if interval is not None:
            i, j = perpendicular
            projected_delta = delta[i], delta[j]
            for centre in product((lower[i], upper[i]), (lower[j], upper[j])):
                if _near_point(centre, projected_delta, interval, radius):
                    return True

    for corner in product(*zip(lower, upper)):
        if _near_point(corner, delta, (0.0, 1.0), radius):
            return True
    return False


def _hits_upright_cylinder(delta, lower, upper, radius, half_height):
    interval = _clip_axis(delta[2], lower[2] - half_height, upper[2] + half_height)
    if interval is None:
        return False
    enter, leave = interval
    xy_offset = tuple(component * enter for component in delta[:2])
    xy_delta = tuple(component * (leave - enter) for component in delta[:2])
    return _hits_rounded_voxel(
        (*xy_delta, 0.),
        (*(v - o for v, o in zip(lower, xy_offset)), 0.),
        (*(v - o for v, o in zip(upper, xy_offset)), 0.),
        radius,
    )


def check_fly_motion(
    world: WorldModel, start: Point3, end: Point3, clearance_m: float, *, half_height_m: float | None = None,
) -> FlyClearanceCheck:
    """Reject any non-free voxel or map boundary touched by the swept envelope."""
    if any(len(point) != 3 or not all(map(math.isfinite, point)) for point in (start, end)):
        raise ValueError("expected finite XYZ endpoints")
    if (isinstance(clearance_m, bool) or not isinstance(clearance_m, Real)
            or not math.isfinite(clearance_m) or clearance_m < 0):
        raise ValueError("clearance_m must be finite and nonnegative")

    if half_height_m is not None and (isinstance(half_height_m, bool)
            or not isinstance(half_height_m, Real) or not math.isfinite(half_height_m)
            or half_height_m <= 0):
        raise ValueError("half_height_m must be finite and positive")

    airspace = world.airspace
    if airspace is None or not airspace.has_known_free:
        return FlyClearanceCheck("airspace_unavailable")

    geometry = airspace.geometry
    origin = geometry.origin_xyz_m
    limit = geometry.upper_xyz_m
    scale = max(clearance_m, half_height_m or 0., geometry.resolution_m,
                *(abs(value) for value in (*origin, *limit, *start, *end)))
    radius = clearance_m + max(_GEOMETRY_TOLERANCE_M, 8 * math.ulp(scale))
    half_height = radius if half_height_m is None else half_height_m + (radius - clearance_m)
    extents = (radius, radius, half_height)
    if any(min(coordinate - lo, hi - coordinate) <= extent
           for point in (start, end)
           for coordinate, lo, hi, extent in zip(point, origin, limit, extents)):
        return FlyClearanceCheck("outside_bounds")

    # Broad phase: over-cover the swept AABB by including neighbours of rounded faces.
    resolution = geometry.resolution_m
    window_xyz = []
    for lo, first, last, count, extent in zip(origin, start, end, reversed(geometry.shape_zyx), extents):
        lower_index = math.floor((min(first, last) - lo - extent) / resolution)
        upper_index = math.floor((max(first, last) - lo + extent) / resolution)
        window_xyz.append(slice(max(0, lower_index - 1), min(count, upper_index + 2)))

    window_zyx = tuple(reversed(window_xyz))
    candidates = airspace.occupancy[window_zyx]
    delta = tuple(b - a for a, b in zip(start, end))
    for offset in np.argwhere(candidates != VoxelOccupancy.FREE):
        index = tuple(int(value) + axis.start for value, axis in zip(offset, window_zyx))
        lo, hi = geometry.voxel_bounds(index)
        relative_lo = tuple(bound - value for bound, value in zip(lo, start))
        relative_hi = tuple(bound - value for bound, value in zip(hi, start))
        hit = (_hits_rounded_voxel(delta, relative_lo, relative_hi, radius) if half_height_m is None
               else _hits_upright_cylinder(delta, relative_lo, relative_hi, radius, half_height))
        if hit:
            reason = "occupied" if airspace.occupancy[index] == VoxelOccupancy.OCCUPIED else "unknown"
            return FlyClearanceCheck(reason, index)
    return FlyClearanceCheck()


def check_fly_position(
    world: WorldModel, point: Point3, clearance_m: float, *, half_height_m: float | None = None,
) -> FlyClearanceCheck:
    return check_fly_motion(world, point, point, clearance_m, half_height_m=half_height_m)
