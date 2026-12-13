"""Environmental data, distinct from robot states, actions, and costs."""

from dataclasses import KW_ONLY, dataclass
from enum import IntEnum
import math
from numbers import Integral

import numpy as np

from .airspace import Airspace


class Occupancy(IntEnum):
    """Categorical ground-map observations, not 3D airspace evidence."""

    UNKNOWN = -1
    FREE = 0
    OCCUPIED = 1


@dataclass(frozen=True)
class GridGeometry:
    """Axis-aligned grid; origin is its lower-left boundary, in metres."""

    rows: int
    cols: int
    resolution_m: float
    origin_x_m: float = 0.0
    origin_y_m: float = 0.0

    def __post_init__(self) -> None:
        for name in ("rows", "cols"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, Integral) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if not math.isfinite(self.resolution_m) or self.resolution_m <= 0:
            raise ValueError("resolution_m must be finite and positive")
        if not all(math.isfinite(v) for v in (self.origin_x_m, self.origin_y_m)):
            raise ValueError("origin coordinates must be finite")
        for origin, count in ((self.origin_x_m, self.cols), (self.origin_y_m, self.rows)):
            upper = origin + count * self.resolution_m
            if not math.isfinite(upper) or upper <= origin:
                raise ValueError("grid extent must be finite and representable")

    def cell_to_xy(self, row: int, col: int) -> tuple[float, float]:
        """Return the cell centre; row increases y and column increases x."""
        if any(isinstance(v, bool) or not isinstance(v, Integral) for v in (row, col)):
            raise ValueError("cell indices must be integers")
        if not (0 <= row < self.rows and 0 <= col < self.cols):
            raise IndexError("cell is outside the grid")
        return (
            self.origin_x_m + (col + 0.5) * self.resolution_m,
            self.origin_y_m + (row + 0.5) * self.resolution_m,
        )

    def xy_to_cell(self, x_m: float, y_m: float) -> tuple[int, int]:
        """Return the containing cell using lower-inclusive, upper-exclusive faces."""
        if not all(math.isfinite(v) for v in (x_m, y_m)):
            raise ValueError("position coordinates must be finite")
        if not (
            self.origin_x_m <= x_m < self.origin_x_m + self.cols * self.resolution_m
            and self.origin_y_m <= y_m < self.origin_y_m + self.rows * self.resolution_m
        ):
            raise IndexError("position is outside the grid")
        return (self._axis_to_cell(y_m, self.origin_y_m, self.rows),
                self._axis_to_cell(x_m, self.origin_x_m, self.cols))

    def _axis_to_cell(self, coordinate: float, origin: float, count: int) -> int:
        """Find the last face at or below an already in-bounds coordinate."""
        lower, upper = 0, int(count)
        # Searching the same faces used for the domain avoids a rounded quotient.
        while upper - lower > 1:
            middle = (lower + upper) // 2
            if coordinate < origin + middle * self.resolution_m:
                upper = middle
            else:
                lower = middle
        return lower


@dataclass(frozen=True, eq=False)
class WorldModel:
    """
    Terrain snapshot with independently observed elevation and occupancy.

    NaN elevation means no elevation observation. Occupancy UNKNOWN means
    no occupancy classification. Neither implies support or flight clearance.
    Ground arrays own immutable byte-backed snapshots, independent of caller buffers.
    Optional airspace must be aligned to the same explicitly named metric frame.
    """

    geometry: GridGeometry
    elevation_m: np.ndarray
    occupancy: np.ndarray
    _: KW_ONLY
    frame_id: str | None = None
    airspace: Airspace | None = None

    def __post_init__(self) -> None:
        if self.frame_id is not None and (
            not isinstance(self.frame_id, str) or not self.frame_id.strip()
        ):
            raise ValueError("frame_id must be a nonempty string when supplied")
        if self.airspace is not None:
            if not isinstance(self.airspace, Airspace):
                raise TypeError("airspace must be an Airspace")
            if self.frame_id != self.airspace.geometry.frame_id:
                raise ValueError("ground and airspace must name the same metric frame")

        elevation = np.asarray(self.elevation_m, dtype=float)
        occupancy = np.asarray(self.occupancy)
        shape = (self.geometry.rows, self.geometry.cols)
        if elevation.shape != shape or occupancy.shape != shape:
            raise ValueError(f"elevation_m and occupancy must both have shape {shape}")
        if np.isinf(elevation).any():
            raise ValueError("elevation_m may contain NaN for unknown, but not infinity")
        if not np.isin(occupancy, [mode.value for mode in Occupancy]).all():
            raise ValueError("occupancy must contain only UNKNOWN=-1, FREE=0, OCCUPIED=1")
        # An owning NumPy array can have WRITEABLE enabled even after
        # setflags(False). Bytes make that impossible through views or .base.
        # Store one data buffer per layer, without a second retained copy.
        elevation = np.frombuffer(elevation.tobytes(), dtype=elevation.dtype).reshape(shape)
        occupancy = np.frombuffer(np.asarray(occupancy, dtype=np.int8).tobytes(), dtype=np.int8).reshape(shape)
        object.__setattr__(self, "elevation_m", elevation)
        object.__setattr__(self, "occupancy", occupancy)
