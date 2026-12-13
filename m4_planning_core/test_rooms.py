"""Deterministic analytic rooms and their synthetic ground-grid inputs."""

from dataclasses import dataclass
import math

import numpy as np

from .adapter import SyntheticMapAdapter
from .airspace import Airspace, VoxelGeometry, VoxelOccupancy
from .analytic_geometry import (
    AnalyticSpace, Box, ClearanceCheck, Failure, Point, Region, TOLERANCE_M, check_segment,
)
from .room import RoomConfig, make_room_mapping_output
from .walk_graph import WalkBuildConfig
from .world import GridGeometry, Occupancy, WorldModel


@dataclass(frozen=True)
class Probe:
    """A known geometric answer for the sweep between two points."""

    name: str
    start: Point
    end: Point
    expected: Failure | None = None
    clearance_m: float | None = None


@dataclass(frozen=True)
class GroundSurface:
    base_z_m: float = 0.0
    rise_per_m_x: float = 0.0
    platform: Region | None = None
    platform_rise_m: float = 0.0

    @property
    def flat(self) -> bool:
        return self.rise_per_m_x == 0 and self.platform is None


@dataclass(frozen=True)
class GroundRoom:
    name: str
    space: AnalyticSpace
    resolution_m: float
    settings: WalkBuildConfig
    probes: tuple[Probe, ...]
    surface: GroundSurface = GroundSurface()
    doorway_config: RoomConfig | None = None

    def __post_init__(self) -> None:
        if len(self.space.bounds.lower) != 2:
            raise ValueError("a ground room needs two-dimensional bounds")
        if not math.isfinite(self.resolution_m) or self.resolution_m <= 0:
            raise ValueError("room resolution must be finite and positive")
        for length in self.space.bounds.size:
            cells = length / self.resolution_m
            if round(cells) < 1 or not math.isclose(cells, round(cells), abs_tol=1e-8, rel_tol=0):
                raise ValueError("room dimensions must align to its grid")

    @property
    def clearance_m(self) -> float:
        return self.settings.footprint_radius_m

    def to_world(self) -> WorldModel:
        """Rasterize the ground fixture without changing the WorldModel contract."""
        if self.doorway_config is not None:
            mapping = make_room_mapping_output(self.doorway_config)
            return SyntheticMapAdapter().to_world(mapping)

        origin_x, origin_y = self.space.bounds.lower
        width, height = self.space.bounds.size
        resolution = self.resolution_m
        cols, rows = round(width / resolution), round(height / resolution)
        grid = GridGeometry(rows, cols, resolution, origin_x, origin_y)
        x_left = origin_x + np.arange(cols) * resolution
        y_bottom = origin_y + np.arange(rows) * resolution

        occupancy = np.full((rows, cols), Occupancy.FREE, dtype=np.int8)
        for region in self.space.unknown:
            occupancy[_overlap(region.box, x_left, y_bottom, resolution)] = Occupancy.UNKNOWN
        for region in self.space.obstacles:
            occupancy[_overlap(region.box, x_left, y_bottom, resolution)] = Occupancy.OCCUPIED

        surface = self.surface
        centres_x = (np.arange(cols) + 0.5) * resolution
        profile = surface.base_z_m + centres_x * surface.rise_per_m_x
        elevation = np.tile(profile, (rows, 1))
        if surface.platform is not None:
            x_lo, y_lo = surface.platform.box.lower
            x_hi, y_hi = surface.platform.box.upper
            x = x_left + resolution / 2
            y = y_bottom + resolution / 2
            on_platform = ((y_lo <= y) & (y < y_hi))[:, None] & ((x_lo <= x) & (x < x_hi))
            elevation[on_platform] += surface.platform_rise_m
        elevation[occupancy == Occupancy.UNKNOWN] = np.nan
        return WorldModel(grid, elevation, occupancy)


@dataclass(frozen=True)
class AirRoom:
    """Fixture-only volumes whose analytic geometry is the oracle."""

    name: str
    space: AnalyticSpace
    clearance_m: float
    probes: tuple[Probe, ...]

    def __post_init__(self) -> None:
        if len(self.space.bounds.lower) != 3:
            raise ValueError("an air room needs three-dimensional bounds")
        if not math.isfinite(self.clearance_m) or self.clearance_m < 0:
            raise ValueError("room clearance must be a finite nonnegative radius")

    def to_world(self, resolution_m: float) -> WorldModel:
        """Voxelize explicitly known room volume for tests, leaving ground unknown."""
        if not math.isfinite(resolution_m) or resolution_m <= 0:
            raise ValueError("resolution_m must be finite and positive")
        bounds = self.space.bounds
        shape = tuple(round(length / resolution_m) for length in reversed(bounds.size))
        geometry = VoxelGeometry(shape, resolution_m, bounds.lower, "synthetic_world")
        if geometry.upper_xyz_m != bounds.upper:
            raise ValueError("the voxel grid must exactly cover the analytic room bounds")

        faces = tuple(origin + np.arange(count + 1) * resolution_m
                      for origin, count in zip(bounds.lower, reversed(shape)))
        occupancy = np.full(shape, VoxelOccupancy.FREE, dtype=np.int8)
        for code, regions in ((VoxelOccupancy.UNKNOWN, self.space.unknown),
                              (VoxelOccupancy.OCCUPIED, self.space.obstacles)):
            for region in regions:
                # Any positive-volume overlap makes the whole voxel unavailable.
                # No approximate equality can erase a thin occupied/unknown region.
                x, y, z = ((edges[:-1] < hi) & (edges[1:] > lo)
                           for edges, lo, hi in zip(faces, region.box.lower, region.box.upper))
                occupancy[np.ix_(z, y, x)] = code

        _, rows, cols = shape
        x0, y0, _ = bounds.lower
        ground = GridGeometry(rows, cols, resolution_m, x0, y0)
        return WorldModel(
            ground, np.full((rows, cols), np.nan), np.full((rows, cols), Occupancy.UNKNOWN),
            frame_id=geometry.frame_id, airspace=Airspace(geometry, occupancy),
        )


def check_probe(room: GroundRoom | AirRoom, probe: Probe) -> ClearanceCheck:
    radius = room.clearance_m if probe.clearance_m is None else probe.clearance_m
    return check_segment(room.space, probe.start, probe.end, radius)


def _overlap(box: Box, left: np.ndarray, bottom: np.ndarray, resolution: float) -> np.ndarray:
    """Mark cells with positive-area overlap, ignoring floating-point face noise."""
    x_lo, y_lo = box.lower
    x_hi, y_hi = box.upper
    x_overlap = np.minimum(left + resolution, x_hi) - np.maximum(left, x_lo)
    y_overlap = np.minimum(bottom + resolution, y_hi) - np.maximum(bottom, y_lo)
    return (y_overlap > TOLERANCE_M)[:, None] & (x_overlap > TOLERANCE_M)


def doorway_room(config: RoomConfig) -> GroundRoom:
    """Use the existing doorway configuration for both geometry and grid generation."""
    x_lo, y_lo = config.origin_x_m, config.origin_y_m
    x_hi, y_hi = x_lo + config.width_m, y_lo + config.height_m
    wall_lo, wall_hi = config.wall_x_min_m, config.wall_x_max_m
    door_lo, door_hi = config.doorway_y_min_m, config.doorway_y_max_m
    space = AnalyticSpace(Box((x_lo, y_lo), (x_hi, y_hi)), (
        Region("wall below doorway", Box((wall_lo, y_lo), (wall_hi, door_lo))),
        Region("wall above doorway", Box((wall_lo, door_hi), (wall_hi, y_hi))),
    ))
    x_left = (x_lo + wall_lo) / 2
    x_right = (wall_hi + x_hi) / 2
    y_door = (door_lo + door_hi) / 2
    y_wall = (y_lo + door_lo) / 2
    return GroundRoom(
        "doorway", space, config.resolution_m, WalkBuildConfig(0.12, 0.03, 0.08, 2),
        (
            Probe("through doorway", (x_left, y_door), (x_right, y_door), clearance_m=0.0),
            Probe("through wall", (x_left, y_wall), (x_right, y_wall), "obstacle", 0.0),
        ),
        GroundSurface(base_z_m=config.floor_elevation_m), config,
    )


def make_ground_rooms(doorway: RoomConfig) -> tuple[GroundRoom, ...]:
    """Create the ten ground fixtures. Sizes and limits are synthetic test parameters."""
    room = Box((0.0, 0.0), (4.0, 4.0))
    solid = Region("solid wall", Box((1.75, 0.0), (2.0, 4.0)))
    thin = Region("0.03 m wall", Box((1.61, 0.0), (1.64, 4.0)))
    unknown = Region("unobserved patch", Box((1.5, 1.0), (2.5, 3.0)))
    platform = Region("raised platform", Box((2.0, 0.0), (4.0, 4.0)))

    corridor = (
        Region("left wall", Box((0.0, 0.0), (1.5, 4.0))),
        Region("right wall", Box((2.25, 0.0), (4.0, 4.0))),
    )
    obstacles = (
        Region("partition", Box((2.5, 0.0), (2.75, 4.0))),
        Region("grazing block", Box((1.5, 2.0), (1.75, 2.25))),
        Region("corner block", Box((1.0, 3.0), (1.25, 3.25))),
    )
    gap = (
        Region("left gap wall", Box((0.0, 0.0), (1.6875, 4.0))),
        Region("right gap wall", Box((2.1875, 0.0), (4.0, 4.0))),
    )

    return (
        GroundRoom("empty", AnalyticSpace(room), 0.25, WalkBuildConfig(0.15, 0.03, 0.08, 1), (
            Probe("open floor", (0.5, 0.5), (3.5, 3.5)),
            Probe("outside footprint", (0.125, 0.5), (0.125, 1.0), "outside_bounds"),
        )),
        doorway_room(doorway),
        GroundRoom("solid_wall", AnalyticSpace(room, (solid,)), 0.25,
                   WalkBuildConfig(0.1, 0.03, 0.08, 1), (
            Probe("along wall", (1.0, 0.5), (1.0, 3.5)),
            Probe("through wall", (1.0, 2.0), (3.0, 2.0), "obstacle"),
        )),
        GroundRoom("narrow_corridor", AnalyticSpace(room, corridor), 0.25,
                   WalkBuildConfig(0.17, 0.03, 0.08, 1), (
            Probe("along aisle", (1.875, 0.5), (1.875, 3.5)),
            Probe("close to side wall", (1.625, 0.5), (1.625, 3.5), "obstacle"),
        )),
        GroundRoom("disconnected", AnalyticSpace(room, obstacles), 0.25,
                   WalkBuildConfig(0.177, 0.03, 0.08, 4), (
            Probe("right side", (3.125, 1.125), (3.125, 2.125)),
            Probe("through partition", (2.125, 1.125), (3.125, 1.125), "obstacle"),
            Probe("grazing diagonal", (1.125, 1.125), (2.125, 2.125), "obstacle"),
        )),
        GroundRoom("thin_wall", AnalyticSpace(room, (thin,)), 0.25,
                   WalkBuildConfig(0.0, 0.03, 0.08, 4), (
            Probe("along wall", (1.125, 1.125), (1.125, 2.125)),
            Probe("jump through wall", (1.125, 1.125), (2.125, 1.125), "obstacle"),
        )),
        GroundRoom("clearance_gap", AnalyticSpace(room, gap), 0.125,
                   WalkBuildConfig(0.24, 0.03, 0.08, 1), (
            Probe("just inside clearance", (1.9375, 0.5), (1.9375, 3.5)),
            Probe("tangent at clearance limit", (1.9375, 0.5), (1.9375, 3.5), "obstacle", 0.25),
        )),
        GroundRoom("unknown_ground", AnalyticSpace(room, unknown=(unknown,)), 0.25,
                   WalkBuildConfig(0.1, 0.03, 0.08, 1), (
            Probe("known floor", (0.5, 0.5), (3.5, 0.5)),
            Probe("across unknown cells", (0.5, 2.0), (3.5, 2.0), "unknown"),
        )),
        GroundRoom("raised_platform", AnalyticSpace(room), 0.25,
                   WalkBuildConfig(0.0, 0.03, 0.08, 1), (
            Probe("across step, XY only", (1.875, 2.0), (2.125, 2.0)),
            Probe("outside the platform room", (3.0, 2.0), (4.0, 2.0), "outside_bounds"),
        ), GroundSurface(platform=platform, platform_rise_m=0.2)),
        GroundRoom("ramp", AnalyticSpace(room), 0.25,
                   WalkBuildConfig(0.0, 0.03, 0.08, 1), (
            Probe("along ramp, XY only", (0.5, 2.0), (3.5, 2.0)),
            Probe("outside the ramp room", (3.0, 2.0), (4.1, 2.0), "outside_bounds"),
        ), GroundSurface(rise_per_m_x=0.1)),
    )


def make_air_rooms() -> tuple[AirRoom, ...]:
    """Create analytic volumes with explicit known-free and unknown space."""
    bounds = Box((0.0, 0.0, 0.0), (4.0, 4.0, 3.0))
    hanging = Region("hanging box", Box((1.3, 1.2, 1.5), (2.4, 2.8, 2.4)))
    wall = Region("vertical wall", Box((2.8, 0.0, 0.0), (3.0, 4.0, 2.6)))
    unknown = Region("unobserved volume", Box((0.3, 2.9, 0.8), (0.8, 3.5, 2.2)))
    overhead = AirRoom("overhead_obstacle", AnalyticSpace(bounds, (hanging, wall), (unknown,)),
                       0.15, (
        Probe("free air", (0.5, 0.5, 1.0), (2.5, 0.5, 1.0)),
        Probe("below hanging box", (0.5, 2.0, 1.0), (2.5, 2.0, 1.0)),
        Probe("through hanging box", (0.5, 2.0, 2.0), (2.5, 2.0, 2.0), "obstacle"),
        Probe("through wall", (2.5, 3.5, 1.25), (3.5, 3.5, 1.25), "obstacle"),
        Probe("too close to ceiling", (0.5, 0.5, 2.9), (2.5, 0.5, 2.9), "outside_bounds"),
        Probe("through unknown volume", (0.5, 2.6, 1.4), (0.5, 3.8, 1.4), "unknown"),
    ))

    pad = (
        Region("pad west rim", Box((0.5, 0.5, 0.0), (0.75, 1.5, 0.3))),
        Region("pad east rim", Box((1.25, 0.5, 0.0), (1.5, 1.5, 0.3))),
        Region("pad south rim", Box((0.75, 0.5, 0.0), (1.25, 0.75, 0.3))),
        Region("pad north rim", Box((0.75, 1.25, 0.0), (1.25, 1.5, 0.3))),
        Region("blocked column shelf", Box((2.3, 1.8, 0.9), (3.2, 2.7, 1.2))),
    )
    landing = AirRoom("landing_zone", AnalyticSpace(bounds, pad), 0.15, (
        Probe("clear vertical takeoff column", (1.0, 1.0, 0.16), (1.0, 1.0, 2.5)),
        Probe("clear vertical landing column", (1.0, 1.0, 2.5), (1.0, 1.0, 0.16)),
        Probe("blocked vertical column", (2.75, 2.25, 2.5), (2.75, 2.25, 0.16), "obstacle"),
        Probe("near pad rim", (1.19, 1.0, 0.9), (1.19, 1.0, 0.16), "obstacle"),
    ))
    return overhead, landing
