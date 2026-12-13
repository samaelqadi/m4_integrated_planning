"""Grid-independent reference geometry for synthetic rooms in metres."""

from dataclasses import dataclass
import math
from typing import Literal


Point = tuple[float, ...]
Failure = Literal["outside_bounds", "obstacle", "unknown"]
TOLERANCE_M = 1e-9


@dataclass(frozen=True)
class Box:
    """A closed axis-aligned rectangle or cuboid."""

    lower: Point
    upper: Point

    def __post_init__(self) -> None:
        if (len(self.lower) not in (2, 3) or len(self.lower) != len(self.upper)
                or not all(math.isfinite(lo) and math.isfinite(hi) and lo < hi
                           for lo, hi in zip(self.lower, self.upper))):
            raise ValueError("expected ordered finite bounds in two or three dimensions")

    @property
    def size(self) -> Point:
        return tuple(hi - lo for lo, hi in zip(self.lower, self.upper))


@dataclass(frozen=True)
class Region:
    name: str
    box: Box


@dataclass(frozen=True)
class AnalyticSpace:
    """Inside the room, space outside obstacles and unknown boxes is known free."""

    bounds: Box
    obstacles: tuple[Region, ...] = ()
    unknown: tuple[Region, ...] = ()

    def __post_init__(self) -> None:
        for region in (*self.obstacles, *self.unknown):
            box = region.box
            if (len(box.lower) != len(self.bounds.lower)
                    or not all(lo <= region_lo < region_hi <= hi
                               for lo, hi, region_lo, region_hi in
                               zip(self.bounds.lower, self.bounds.upper, box.lower, box.upper))):
                raise ValueError(f"{region.name} must fit inside the room")


@dataclass(frozen=True)
class ClearanceCheck:
    reason: Failure | None = None
    region: str | None = None
    distance_m: float | None = None

    @property
    def valid(self) -> bool:
        return self.reason is None


def _check_points(start: Point, end: Point, box: Box) -> None:
    if any(len(point) != len(box.lower) or not all(map(math.isfinite, point))
           for point in (start, end)):
        raise ValueError("point dimensions must match the box and coordinates must be finite")


def segment_box_distance(start: Point, end: Point, box: Box) -> float:
    """Return the minimum Euclidean distance along a closed segment to a box."""
    _check_points(start, end, box)
    axes = tuple((origin, target - origin, lo, hi)
                 for origin, target, lo, hi in zip(start, end, box.lower, box.upper))
    breaks = {0.0, 1.0}
    for origin, delta, lo, hi in axes:
        if delta:
            for bound in (lo, hi):
                crossing = (bound - origin) / delta
                if 0.0 < crossing < 1.0:
                    breaks.add(crossing)

    best = math.inf
    times = sorted(breaks)
    for left, right in zip(times, times[1:]):
        midpoint = (left + right) / 2
        active = []
        for origin, delta, lo, hi in axes:
            position = origin + delta * midpoint
            if position < lo:
                active.append((origin - lo, delta))
            elif position > hi:
                active.append((origin - hi, delta))
        # The active distances are affine on this interval. Minimize their
        # sum of squares, clamping the stationary point to the interval.
        rate = math.fsum(delta * delta for _, delta in active)
        t = left
        if rate:
            stationary = -math.fsum(offset * delta for offset, delta in active) / rate
            t = min(right, max(left, stationary))
        positions = (origin + delta * t for origin, delta, _, _ in axes)
        distance = math.hypot(*(max(lo - position, 0.0, position - hi)
                                for position, lo, hi in zip(positions, box.lower, box.upper)))
        best = min(best, distance)
        if best == 0.0:
            break
    return best


def check_segment(
    space: AnalyticSpace, start: Point, end: Point, clearance_m: float = 0.0,
) -> ClearanceCheck:
    """Check a straight sweep of a disk or sphere against exact fixture geometry."""
    _check_points(start, end, space.bounds)
    if not math.isfinite(clearance_m) or clearance_m < 0:
        raise ValueError("clearance must be a finite nonnegative radius")

    # The eroded room is convex, so it suffices to check both endpoints.
    for point in (start, end):
        for coordinate, lo, hi in zip(point, space.bounds.lower, space.bounds.upper):
            if (not lo <= coordinate < hi or coordinate - lo < clearance_m - TOLERANCE_M
                    or hi - coordinate < clearance_m - TOLERANCE_M):
                return ClearanceCheck("outside_bounds")

    for reason, regions in (("obstacle", space.obstacles), ("unknown", space.unknown)):
        for region in regions:
            distance = segment_box_distance(start, end, region.box)
            if distance <= clearance_m + TOLERANCE_M:
                return ClearanceCheck(reason, region.name, distance)
    return ClearanceCheck()


def check_point(space: AnalyticSpace, point: Point, clearance_m: float = 0.0) -> ClearanceCheck:
    """Check a stationary disk or sphere at a point."""
    return check_segment(space, point, point, clearance_m)
