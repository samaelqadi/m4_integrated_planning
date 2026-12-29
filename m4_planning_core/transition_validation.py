"""Directed geometric transition checks for a synthetic contact-and-flight model."""

from dataclasses import dataclass, fields
import math
from numbers import Real

import numpy as np

from .airspace import Point3, VoxelIndex, VoxelOccupancy
from .fly_validation import check_fly_motion, check_fly_position
from .walk_graph import DeterministicWalkBuilder, WalkBuildConfig
from .world import Occupancy, WorldModel


_TOLERANCE_M = 1e-9


@dataclass(frozen=True)
class TransitionLimits:
    """Explicit synthetic envelope, pad and staging assumptions for one direction."""

    support_radius_m: float
    max_support_variation_m: float
    max_step_height_m: float
    max_slope_rad: float
    min_staging_height_m: float
    clearance_m: float
    contact_radius_m: float
    contact_body_height_m: float
    lift_gap_m: float
    flight_half_height_m: float | None = None

    def __post_init__(self) -> None:
        for field in fields(self):
            value = getattr(self, field.name)
            if field.name == "flight_half_height_m" and value is None:
                continue
            if (isinstance(value, bool) or not isinstance(value, Real)
                    or not math.isfinite(value) or value < 0):
                raise ValueError(f"{field.name} must be finite and nonnegative")
        if self.max_slope_rad > math.pi / 2:
            raise ValueError("max_slope_rad cannot exceed pi/2")
        if not self.support_radius_m >= self.contact_radius_m >= self.clearance_m > 0:
            raise ValueError("support_radius_m must be >= contact_radius_m >= clearance_m > 0")
        if self.flight_half_height_m == 0:
            raise ValueError("flight_half_height_m must be positive")
        if self.contact_body_height_m < 2 * self.airborne_half_height_m:
            raise ValueError("contact_body_height_m must be >= the airborne envelope height")
        if self.lift_gap_m <= 0:
            raise ValueError("lift_gap_m must be positive")
        if self.min_staging_height_m < self.airborne_half_height_m + self.lift_gap_m:
            raise ValueError("min_staging_height_m must be >= the airborne half height plus lift gap")
        if not math.isfinite(self.lift_gap_m + self.contact_body_height_m):
            raise ValueError("the total contact envelope height must be finite")

    @property
    def airborne_half_height_m(self):
        return self.clearance_m if self.flight_half_height_m is None else self.flight_half_height_m


@dataclass(frozen=True)
class TransitionCheck:
    phase: str | None = None
    reason: str | None = None
    blocking_voxel_zyx: VoxelIndex | None = None
    segment_index: int | None = None

    @property
    def valid(self) -> bool:
        return self.reason is None


def _precision(*values: float) -> float:
    return max(_TOLERANCE_M, 8 * math.ulp(max(map(abs, values))))


def _cell_window(lower: float, upper: float, origin: float,
                 resolution: float, size: int) -> slice:
    first = max(0, math.floor((lower - origin) / resolution) - 1)
    stop = min(size, math.floor((upper - origin) / resolution) + 2)
    return slice(first, stop)


def _disk_touches_cell(x: float, y: float, radius: float,
                       left: float, right: float, bottom: float, top: float) -> bool:
    return math.hypot(max(left - x, 0.0, x - right),
                      max(bottom - y, 0.0, y - top)) <= radius


def _check_ground(
    world: WorldModel, point: Point3, walk_config: WalkBuildConfig, limits: TransitionLimits,
) -> tuple[float | None, TransitionCheck]:
    x, y, z = point
    grid = world.geometry
    x0, y0, res = grid.origin_x_m, grid.origin_y_m, grid.resolution_m
    x1, y1 = x0 + grid.cols * res, y0 + grid.rows * res
    if min(x - x0, x1 - x, y - y0, y1 - y) < limits.support_radius_m:
        return None, TransitionCheck("ground_support", "outside_bounds")

    walk = DeterministicWalkBuilder(walk_config).check_state(world, x, y)
    if not walk.valid:
        return None, TransitionCheck("walk_state", walk.reason)
    ground_z = walk.ground_z_m
    if abs(z - ground_z) > _precision(z, ground_z):
        return None, TransitionCheck("walk_state", "ground_height_mismatch")

    radius = limits.support_radius_m + _precision(x, y, x0, y0, x1, y1, res)
    xs = _cell_window(x - radius, x + radius, x0, res, grid.cols)
    ys = _cell_window(y - radius, y + radius, y0, res, grid.rows)
    heights = {}
    for row in range(ys.start, ys.stop):
        bottom, top = y0 + row * res, y0 + (row + 1) * res
        for col in range(xs.start, xs.stop):
            left, right = x0 + col * res, x0 + (col + 1) * res
            if not _disk_touches_cell(x, y, radius, left, right, bottom, top):
                continue
            height = float(world.elevation_m[row, col])
            if world.occupancy[row, col] != Occupancy.FREE or not math.isfinite(height):
                return None, TransitionCheck("ground_support", "unsupported_area")
            heights[row, col] = height

    if not heights or max(heights.values()) - min(heights.values()) > limits.max_support_variation_m:
        return None, TransitionCheck("ground_support", "uneven_support")
    for (row, col), height in heights.items():
        dx = max(abs(heights.get((row, col - 1), height) - height),
                 abs(heights.get((row, col + 1), height) - height))
        dy = max(abs(heights.get((row - 1, col), height) - height),
                 abs(heights.get((row + 1, col), height) - height))
        if max(dx, dy) > limits.max_step_height_m:
            return None, TransitionCheck("ground_support", "step_limit")
        if math.atan2(math.hypot(dx, dy), res) > limits.max_slope_rad:
            return None, TransitionCheck("ground_support", "slope_limit")
    return ground_z, TransitionCheck()


def _check_contact_column(
    world: WorldModel, x: float, y: float, base: float, limits: TransitionLimits,
) -> TransitionCheck:
    airspace = world.airspace
    if airspace is None or not airspace.has_known_free:
        return TransitionCheck("contact_column", "airspace_unavailable")

    geometry = airspace.geometry
    x0, y0, z0 = geometry.origin_xyz_m
    x1, y1, z1 = geometry.upper_xyz_m
    tolerance = _precision(x, y, base, x0, y0, z0, x1, y1, z1)
    radius = limits.contact_radius_m + tolerance
    top = base + (limits.lift_gap_m + limits.contact_body_height_m) + tolerance
    if base < z0 or top >= z1 or min(x - x0, x1 - x, y - y0, y1 - y) <= radius:
        return TransitionCheck("contact_column", "outside_bounds")

    res = geometry.resolution_m
    layers, rows, cols = geometry.shape_zyx
    window = (_cell_window(base, top, z0, res, layers),
              _cell_window(y - radius, y + radius, y0, res, rows),
              _cell_window(x - radius, x + radius, x0, res, cols))
    for offset in np.argwhere(airspace.occupancy[window] != VoxelOccupancy.FREE):
        index = tuple(int(value) + axis.start for value, axis in zip(offset, window))
        lo, hi = geometry.voxel_bounds(index)
        # Only the supported base plane may touch. A voxel straddling it still blocks.
        if hi[2] <= base or lo[2] > top:
            continue
        if _disk_touches_cell(x, y, radius, lo[0], hi[0], lo[1], hi[1]):
            reason = "occupied" if airspace.occupancy[index] == VoxelOccupancy.OCCUPIED else "unknown"
            return TransitionCheck("contact_column", reason, index)
    return TransitionCheck()


def _check_airborne(
    world: WorldModel, path: tuple[Point3, ...], limits: TransitionLimits,
) -> TransitionCheck:
    for index, (start, end) in enumerate(zip(path, path[1:])):
        check = check_fly_motion(world, start, end, limits.clearance_m, half_height_m=limits.flight_half_height_m)
        if not check.valid:
            return TransitionCheck("airborne_motion", check.reason, check.blocking_voxel_zyx, index)
    return TransitionCheck()


def _check_staging(world: WorldModel, point: Point3, limits: TransitionLimits) -> TransitionCheck:
    check = check_fly_position(world, point, limits.clearance_m, half_height_m=limits.flight_half_height_m)
    if not check.valid:
        return TransitionCheck("fly_state", check.reason, check.blocking_voxel_zyx)
    return TransitionCheck()


def _check_inputs(walk_config: WalkBuildConfig, limits: TransitionLimits, *points: Point3) -> None:
    if walk_config.footprint_radius_m > limits.contact_radius_m:
        raise ValueError("contact envelope radius must cover the WALK footprint")
    if any(len(point) != 3 or not all(map(math.isfinite, point)) for point in points):
        raise ValueError("transition endpoints and waypoints must be finite XYZ positions")


def check_takeoff(
    world: WorldModel, walk_xyz: Point3, fly_xyz: Point3, *, walk_config: WalkBuildConfig,
    limits: TransitionLimits, airborne_waypoints: tuple[Point3, ...] = (),
) -> TransitionCheck:
    """Check WALK contact, lift, then outbound FLY motion in route order."""
    _check_inputs(walk_config, limits, walk_xyz, fly_xyz, *airborne_waypoints)
    base, ground = _check_ground(world, walk_xyz, walk_config, limits)
    if not ground.valid:
        return ground
    if fly_xyz[2] - base < limits.min_staging_height_m:
        return TransitionCheck("fly_state", "staging_height")
    staging = _check_staging(world, fly_xyz, limits)
    if not staging.valid:
        return staging
    x, y, _ = walk_xyz
    contact = _check_contact_column(world, x, y, base, limits)
    if not contact.valid:
        return contact
    join = (x, y, base + (limits.airborne_half_height_m + limits.lift_gap_m))
    return _check_airborne(world, (join, *airborne_waypoints, fly_xyz), limits)


def check_land(
    world: WorldModel, fly_xyz: Point3, walk_xyz: Point3, *, walk_config: WalkBuildConfig,
    limits: TransitionLimits, airborne_waypoints: tuple[Point3, ...] = (),
) -> TransitionCheck:
    """Check inbound FLY motion and a supported touchdown with LAND-specific limits."""
    _check_inputs(walk_config, limits, fly_xyz, walk_xyz, *airborne_waypoints)
    staging = _check_staging(world, fly_xyz, limits)
    if not staging.valid:
        return staging
    base, ground = _check_ground(world, walk_xyz, walk_config, limits)
    if not ground.valid:
        return ground
    if fly_xyz[2] - base < limits.min_staging_height_m:
        return TransitionCheck("fly_state", "staging_height")
    x, y, _ = walk_xyz
    join = (x, y, base + (limits.airborne_half_height_m + limits.lift_gap_m))
    airborne = _check_airborne(world, (fly_xyz, *airborne_waypoints, join), limits)
    if not airborne.valid:
        return airborne
    return _check_contact_column(world, x, y, base, limits)
