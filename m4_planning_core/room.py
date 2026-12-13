"""Load a simple configurable ground-map scenario and emit fake mapping data."""

from dataclasses import dataclass, fields
import math
from numbers import Real
from pathlib import Path

import numpy as np
import yaml

from .synthetic import SyntheticMap


@dataclass(frozen=True)
class RoomConfig:
    """Metric room bounds and a full-length wall interrupted by one doorway."""

    width_m: float
    height_m: float
    resolution_m: float
    origin_x_m: float
    origin_y_m: float
    floor_elevation_m: float
    wall_height_m: float
    wall_x_min_m: float
    wall_x_max_m: float
    doorway_y_min_m: float
    doorway_y_max_m: float

    def __post_init__(self) -> None:
        for field in fields(self):
            value = getattr(self, field.name)
            if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
                raise ValueError(f'{field.name} must be a finite number')
        if min(self.width_m, self.height_m, self.resolution_m) <= 0:
            raise ValueError('width_m, height_m, and resolution_m must be positive')
        if self.wall_height_m <= 0:
            raise ValueError('wall_height_m must be positive')
        wall_top = self.floor_elevation_m + self.wall_height_m
        if not math.isfinite(wall_top * 100.0) or wall_top <= self.floor_elevation_m:
            raise ValueError('wall top must be finite and representable above the floor')
        if not math.isfinite(self.floor_elevation_m * 100.0):
            raise ValueError('floor elevation must be representable in centimetres')
        if not (
            self.origin_x_m < self.wall_x_min_m < self.wall_x_max_m
            < self.origin_x_m + self.width_m
        ):
            raise ValueError('wall x bounds must be ordered and strictly inside the room')
        if not (
            self.origin_y_m < self.doorway_y_min_m < self.doorway_y_max_m
            < self.origin_y_m + self.height_m
        ):
            raise ValueError('doorway y bounds must be ordered and strictly inside the room')
        for distance in (
            self.width_m, self.height_m,
            self.wall_x_min_m - self.origin_x_m,
            self.wall_x_max_m - self.origin_x_m,
            self.doorway_y_min_m - self.origin_y_m,
            self.doorway_y_max_m - self.origin_y_m,
        ):
            cells = distance / self.resolution_m
            if not math.isfinite(cells) or not math.isclose(
                cells, round(cells), abs_tol=1e-8, rel_tol=0
            ):
                raise ValueError('dimensions and obstacle bounds must align with cell edges')
        if self.width_m < self.resolution_m or self.height_m < self.resolution_m:
            raise ValueError('room dimensions must contain at least one cell')


def load_room_config(path: str | Path) -> RoomConfig:
    """Read YAML with explicit required keys and reject invalid configuration."""
    try:
        with Path(path).open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except yaml.YAMLError as error:
        raise ValueError(f'invalid room YAML: {error}') from error
    if not isinstance(data, dict):
        raise ValueError('room YAML must contain a mapping of configuration values')
    expected = {field.name for field in fields(RoomConfig)}
    if set(data) != expected:
        raise ValueError(f'room keys must be exactly: {", ".join(sorted(expected))}')
    return RoomConfig(**data)


def make_room_mapping_output(config: RoomConfig) -> SyntheticMap:
    """Generate floor/wall-top surface heights and separate ground occupancy."""
    rows = round(config.height_m / config.resolution_m)
    cols = round(config.width_m / config.resolution_m)
    wall_start = round((config.wall_x_min_m - config.origin_x_m) / config.resolution_m)
    wall_stop = round((config.wall_x_max_m - config.origin_x_m) / config.resolution_m)
    door_start = round((config.doorway_y_min_m - config.origin_y_m) / config.resolution_m)
    door_stop = round((config.doorway_y_max_m - config.origin_y_m) / config.resolution_m)

    occupancy_codes = np.zeros((rows, cols), dtype=np.int16)
    occupancy_codes[:, wall_start:wall_stop] = 100
    occupancy_codes[door_start:door_stop, wall_start:wall_stop] = 0
    height_cm = np.full((rows, cols), config.floor_elevation_m * 100.0)
    height_cm[occupancy_codes == 100] = (
        config.floor_elevation_m + config.wall_height_m
    ) * 100.0
    return SyntheticMap(
        resolution_m=config.resolution_m,
        origin_x_m=config.origin_x_m,
        origin_y_m=config.origin_y_m,
        height_cm=height_cm,
        occupancy_codes=occupancy_codes,
    )
