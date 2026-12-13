"""Explicit 3D occupancy in an axis-aligned metric world frame."""

from dataclasses import dataclass, field
from enum import IntEnum
import math
from numbers import Integral, Real

import numpy as np


Point3 = tuple[float, float, float]
VoxelIndex = tuple[int, int, int]


class VoxelOccupancy(IntEnum):
    """FREE requires evidence that the voxel is known free."""

    UNKNOWN = -1
    FREE = 0
    OCCUPIED = 1


@dataclass(frozen=True)
class VoxelGeometry:
    """Cubic voxels in [z, y, x] order with an XYZ lower-corner origin."""

    shape_zyx: VoxelIndex
    resolution_m: float
    origin_xyz_m: Point3
    frame_id: str

    def __post_init__(self) -> None:
        shape = tuple(self.shape_zyx)
        if len(shape) != 3 or not all(
            isinstance(size, Integral) and not isinstance(size, bool) and size > 0
            for size in shape
        ):
            raise ValueError("shape_zyx must contain three positive integer sizes")
        if (isinstance(self.resolution_m, bool) or not isinstance(self.resolution_m, Real)
                or not math.isfinite(self.resolution_m) or self.resolution_m <= 0):
            raise ValueError("resolution_m must be finite and positive")
        origin = tuple(self.origin_xyz_m)
        if len(origin) != 3 or not all(math.isfinite(value) for value in origin):
            raise ValueError("origin_xyz_m must contain three finite coordinates")
        if not isinstance(self.frame_id, str) or not self.frame_id.strip():
            raise ValueError("frame_id must be a nonempty string")

        object.__setattr__(self, "shape_zyx", tuple(map(int, shape)))
        object.__setattr__(self, "origin_xyz_m", tuple(map(float, origin)))
        object.__setattr__(self, "resolution_m", float(self.resolution_m))
        half = self.resolution_m / 2
        bounds = tuple(zip(self.origin_xyz_m, self.upper_xyz_m))
        for lower, upper in bounds:
            if not (math.isfinite(upper) and lower < lower + half < upper
                    and lower < upper - half < upper):
                raise ValueError("voxel bounds and centres must be representable")
        if not math.isfinite(math.hypot(*(upper - lower for lower, upper in bounds))):
            raise ValueError("voxel grid diagonal must be finite")

    @property
    def upper_xyz_m(self) -> Point3:
        """Return the exclusive upper XYZ boundary of the grid."""
        return tuple(origin + count * self.resolution_m
                     for origin, count in zip(self.origin_xyz_m, reversed(self.shape_zyx)))

    def xyz_to_voxel(self, point: Point3) -> VoxelIndex:
        """Return the containing voxel, including lower faces and excluding upper faces."""
        if len(point) != 3 or not all(map(math.isfinite, point)):
            raise ValueError("expected three finite XYZ coordinates")
        indices = []
        for coordinate, lower, upper, count in zip(
            point, self.origin_xyz_m, self.upper_xyz_m, reversed(self.shape_zyx)
        ):
            if not lower <= coordinate < upper:
                raise IndexError("point is outside the airspace grid")
            index = min(count - 1, math.floor((coordinate - lower) / self.resolution_m))
            # Classify exact faces according to the same arithmetic as voxel_bounds.
            if coordinate < lower + index * self.resolution_m:
                index -= 1
            elif index + 1 < count and coordinate >= lower + (index + 1) * self.resolution_m:
                index += 1
            indices.append(index)
        return tuple(reversed(indices))

    def voxel_bounds(self, index_zyx: VoxelIndex) -> tuple[Point3, Point3]:
        """Return the lower and upper XYZ faces of one voxel."""
        if len(index_zyx) != 3 or not all(
            isinstance(index, Integral) and not isinstance(index, bool) for index in index_zyx
        ):
            raise ValueError("expected three integer ZYX indices")
        if not all(0 <= index < count for index, count in zip(index_zyx, self.shape_zyx)):
            raise IndexError("voxel index is outside the airspace grid")
        axes = tuple(zip(self.origin_xyz_m, reversed(index_zyx)))
        return (
            tuple(origin + index * self.resolution_m for origin, index in axes),
            tuple(origin + (index + 1) * self.resolution_m for origin, index in axes),
        )

    def voxel_center(self, index_zyx: VoxelIndex) -> Point3:
        """Return the metric XYZ centre of the selected voxel."""
        lower, upper = self.voxel_bounds(index_zyx)
        return tuple(lo + (hi - lo) / 2 for lo, hi in zip(lower, upper))


@dataclass(frozen=True, eq=False)
class Airspace:
    """An immutable voxel snapshot supplied by a source with 3D free-space evidence."""

    geometry: VoxelGeometry
    occupancy: np.ndarray
    has_known_free: bool = field(init=False)

    def __post_init__(self) -> None:
        if not isinstance(self.geometry, VoxelGeometry):
            raise TypeError("geometry must be a VoxelGeometry")
        values = np.asarray(self.occupancy)
        if values.shape != self.geometry.shape_zyx:
            raise ValueError("occupancy shape must match geometry.shape_zyx")
        if values.dtype.kind not in "iu" or not np.isin(values, list(VoxelOccupancy)).all():
            raise ValueError("occupancy must contain integer UNKNOWN, FREE, or OCCUPIED codes")
        # A bytes backing store makes the copy read-only even through setflags.
        data = values.tobytes() if values.dtype == np.int8 else values.astype(np.int8).tobytes()
        frozen = np.frombuffer(data, dtype=np.int8).reshape(self.geometry.shape_zyx)
        object.__setattr__(self, "occupancy", frozen)
        object.__setattr__(self, "has_known_free", bool(np.any(frozen == VoxelOccupancy.FREE)))
