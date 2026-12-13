"""Small, known observations pretending to come from a mapping teammate."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True, eq=False)
class SyntheticMap:
    """
    Example external format, deliberately distinct from WorldModel.

    Heights use centimetres (NaN means missing); occupancy codes are
    -1 unknown, 0 free, 100 occupied. These are categories, not probabilities.
    Arrays use [row, col], with row increasing y and column increasing x.
    Origin is the lower-left boundary in metres, in the same world frame.
    This format carries no ceiling or 3D free-space evidence.
    """

    resolution_m: float
    origin_x_m: float
    origin_y_m: float
    height_cm: np.ndarray
    occupancy_codes: np.ndarray


def make_tiny_mapping_output() -> SyntheticMap:
    """Create a fixed 1.5 x 1 m teaching fixture, not a robot configuration."""
    return SyntheticMap(
        resolution_m=0.5,
        origin_x_m=0.0,
        origin_y_m=0.0,
        height_cm=np.array([[0.0, 15.0, 0.0], [0.0, 0.0, np.nan]]),
        occupancy_codes=np.array([[0, 100, 0], [0, 0, -1]]),
    )
