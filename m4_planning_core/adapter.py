"""Translate an external map format into the shared planning world contract."""

import numpy as np

from .synthetic import SyntheticMap
from .world import GridGeometry, Occupancy, WorldModel


class SyntheticMapAdapter:
    """Adapt the documented synthetic format without importing ROS."""

    def to_world(self, source: SyntheticMap) -> WorldModel:
        """Validate observations, convert units/codes, and return a snapshot."""
        height_cm = np.asarray(source.height_cm, dtype=float)
        codes = np.asarray(source.occupancy_codes)
        if height_cm.ndim != 2 or codes.shape != height_cm.shape:
            raise ValueError('height_cm and occupancy_codes must be matching 2D arrays')
        if not np.isin(codes, [-1, 0, 100]).all():
            raise ValueError('synthetic occupancy codes must be -1, 0, or 100')
        if np.isinf(height_cm).any():
            raise ValueError('height_cm may contain NaN, but not infinity')

        geometry = GridGeometry(
            rows=height_cm.shape[0],
            cols=height_cm.shape[1],
            resolution_m=source.resolution_m,
            origin_x_m=source.origin_x_m,
            origin_y_m=source.origin_y_m,
        )
        occupancy = np.full(codes.shape, Occupancy.UNKNOWN, dtype=np.int8)
        occupancy[codes == 0] = Occupancy.FREE
        occupancy[codes == 100] = Occupancy.OCCUPIED
        return WorldModel(geometry, height_cm / 100.0, occupancy)
