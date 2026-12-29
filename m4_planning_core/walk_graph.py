"""
Build a deterministic WALK planning graph from the active WorldModel.

The builder checks known ground occupancy, finite elevation, the robot's
footprint and local support variation, then checks every proposed motion.
It does not infer overhead clearance, traction, dynamics, or FLY free space.
Robot limits are required inputs and must be calibrated before deployment.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from itertools import pairwise
import math
from numbers import Integral

from .world import GridGeometry, Occupancy, WorldModel


def _line_box_interval(
    ux: float, uy: float, length: float, left: float, right: float,
    bottom: float, top: float,
) -> tuple[float, float] | None:
    """Clip the unit-speed segment to a closed rectangle."""
    enter, leave = 0.0, length
    for delta, low, high in ((ux, left, right), (uy, bottom, top)):
        if delta == 0.0:
            if not low <= 0.0 <= high:
                return None
            continue
        first, last = sorted((low / delta, high / delta))
        enter, leave = max(enter, first), min(leave, last)
        if enter > leave:
            return None
    return enter, leave


def _disk_contact_interval(
    ux: float, uy: float, length: float, radius: float,
    left: float, right: float, bottom: float, top: float,
) -> tuple[float, float] | None:
    """Return the distance interval where the moving disk touches the cell."""
    # The rounded rectangle is the union of two rectangular strips and four
    # corner disks. It is convex, so its intersection with the path is connected.
    intervals = [
        _line_box_interval(ux, uy, length, left - radius, right + radius, bottom, top),
        _line_box_interval(ux, uy, length, left, right, bottom - radius, top + radius),
    ]
    for x, y in ((left, bottom), (left, top), (right, bottom), (right, top)):
        perpendicular = abs(x * uy - y * ux)
        if perpendicular <= radius:
            along = x * ux + y * uy
            half_chord = math.sqrt((radius - perpendicular) * (radius + perpendicular))
            enter, leave = max(0.0, along - half_chord), min(length, along + half_chord)
            if enter <= leave:
                intervals.append((enter, leave))
    contacts = [interval for interval in intervals if interval is not None]
    if contacts:
        return min(enter for enter, _ in contacts), max(leave for _, leave in contacts)
    return None


@dataclass(frozen=True)
class WalkBuildConfig:
    """Hold explicit robot limits and the chosen node-grid stride."""

    footprint_radius_m: float
    max_support_variation_m: float
    max_step_height_m: float
    node_stride_cells: int

    def __post_init__(self) -> None:
        """Reject missing or physically invalid build parameters."""
        for name in ('footprint_radius_m', 'max_support_variation_m',
                     'max_step_height_m'):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f'{name} must be a finite nonnegative number')
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be a finite nonnegative number')
        stride = self.node_stride_cells
        if isinstance(stride, bool) or not isinstance(stride, Integral) or stride < 1:
            raise ValueError('node_stride_cells must be a positive integer')


@dataclass(frozen=True)
class WalkStateCheck:
    """Describe whether a position may become a WALK graph node."""

    valid: bool
    ground_z_m: float | None
    reason: str | None


@dataclass(frozen=True)
class WalkCandidate:
    """Record one selected lattice position before graph insertion."""

    row: int
    col: int
    x_m: float
    y_m: float
    check: WalkStateCheck


@dataclass(frozen=True)
class WalkNode:
    """Represent one valid, selected discrete WALK state."""

    id: int
    row: int
    col: int
    x_m: float
    y_m: float
    z_m: float
    mode: str = 'WALK'


@dataclass(frozen=True)
class WalkEdge:
    """Represent one feasible undirected WALK motion and metric features."""

    source_id: int
    target_id: int
    horizontal_length_m: float
    length_m: float
    delta_z_m: float
    slope_rad: float
    mode: str = 'WALK'


@dataclass(frozen=True)
class WalkGraph:
    """Provide valid nodes and edges to a later, separate path planner."""

    geometry: GridGeometry
    config: WalkBuildConfig
    candidates: tuple[WalkCandidate, ...]
    nodes: tuple[WalkNode, ...]
    edges: tuple[WalkEdge, ...]

    def __post_init__(self) -> None:
        """Check that every graph edge connects distinct existing nodes."""
        ids = {node.id for node in self.nodes}
        if len(ids) != len(self.nodes):
            raise ValueError('graph node IDs must be unique')
        pairs = set()
        for edge in self.edges:
            if edge.source_id not in ids or edge.target_id not in ids:
                raise ValueError('graph edge refers to a missing node')
            pair = tuple(sorted((edge.source_id, edge.target_id)))
            if pair[0] == pair[1] or pair in pairs:
                raise ValueError('graph edges must be unique and non-self-looping')
            if not math.isfinite(edge.length_m) or edge.length_m <= 0:
                raise ValueError('graph edge length must be finite and positive')
            pairs.add(pair)

    def adjacency(self) -> dict[int, tuple[int, ...]]:
        """Return neighbour node IDs without performing path search."""
        neighbors = {node.id: [] for node in self.nodes}
        for edge in self.edges:
            neighbors[edge.source_id].append(edge.target_id)
            neighbors[edge.target_id].append(edge.source_id)
        return {node_id: tuple(sorted(other))
                for node_id, other in neighbors.items()}


class DeterministicWalkBuilder:
    """Generate a repeatable WALK graph using explicit robot limits."""

    def __init__(self, config: WalkBuildConfig) -> None:
        """Store the required robot and sampling configuration."""
        if not isinstance(config, WalkBuildConfig):
            raise TypeError('config must be WalkBuildConfig')
        self.config = config

    @staticmethod
    def _footprint_cells(
        geometry: GridGeometry, x_m: float, y_m: float, radius_m: float
    ) -> tuple[tuple[int, int], ...]:
        """Return cells whose closed rectangles touch the circular footprint."""
        resolution = geometry.resolution_m
        x0, y0 = geometry.origin_x_m, geometry.origin_y_m
        x1, y1 = x0 + geometry.cols * resolution, y0 + geometry.rows * resolution
        scale = max(abs(x_m), abs(y_m), abs(x0), abs(y0), abs(x1), abs(y1),
                    resolution, radius_m)
        # Use at least 1 nm, with a larger allowance if coordinates are very large.
        radius = radius_m + max(1e-9, 8 * math.ulp(scale))

        def candidate_cells(centre: float, lower: float, upper: float, count: int) -> range:
            low = max(lower, centre - radius)
            high = min(upper, centre + radius)
            # A disk bound on a face also touches the cell on the other side.
            first = max(0, math.floor((low - lower) / resolution) - 1)
            stop = min(count, math.floor((high - lower) / resolution) + 2)
            return range(first, stop)

        rows = candidate_cells(y_m, y0, y1, geometry.rows)
        cols = candidate_cells(x_m, x0, x1, geometry.cols)
        touched = []
        for row in rows:
            bottom, top = y0 + row * resolution, y0 + (row + 1) * resolution
            for col in cols:
                left, right = x0 + col * resolution, x0 + (col + 1) * resolution
                nearest_x = max(left, min(x_m, right))
                nearest_y = max(bottom, min(y_m, top))
                if math.hypot(x_m - nearest_x, y_m - nearest_y) <= radius:
                    touched.append((row, col))
        return tuple(touched)

    def _clear(self, world: WorldModel, x_low: float, x_high: float, y_low: float, y_high: float,
               limit: float) -> bool:
        """True when every cell near the sweep is free, known and level within limit.

        The window covers more cells than the footprint can touch, so True settles
        the answer without per-cell geometry. False only means: check exactly.
        """
        grid = world.geometry
        size = grid.resolution_m
        reach = self.config.footprint_radius_m + 1e-6
        col = max(0, math.floor((x_low - reach - grid.origin_x_m) / size) - 1)
        col_stop = min(grid.cols, math.floor((x_high + reach - grid.origin_x_m) / size) + 2)
        row = max(0, math.floor((y_low - reach - grid.origin_y_m) / size) - 1)
        row_stop = min(grid.rows, math.floor((y_high + reach - grid.origin_y_m) / size) + 2)
        if (world.occupancy[row:row_stop, col:col_stop] != Occupancy.FREE).any():
            return False
        height = world.elevation_m[row:row_stop, col:col_stop]
        return bool(height.max() - height.min() <= limit)  # NaN compares False

    def _sample_state(self, world: WorldModel, x_m: float, y_m: float) -> WalkStateCheck:
        """State check used for the samples along a motion."""
        return self.check_state(world, x_m, y_m)

    def check_state(self, world: WorldModel, x_m: float, y_m: float) -> WalkStateCheck:
        """Allow map-edge tangency with an in-bounds centre; reject blocked cell contact."""
        grid = world.geometry
        radius = self.config.footprint_radius_m
        x_min, y_min = grid.origin_x_m, grid.origin_y_m
        x_max = x_min + grid.cols * grid.resolution_m
        y_max = y_min + grid.rows * grid.resolution_m
        if not all(math.isfinite(v) for v in (x_m, y_m)):
            return WalkStateCheck(False, None, 'nonfinite_position')
        if min(x_m - x_min, x_max - x_m, y_m - y_min, y_max - y_m) < radius:
            return WalkStateCheck(False, None, 'footprint_outside_map')
        try:
            center_row, center_col = grid.xy_to_cell(x_m, y_m)
        except IndexError:
            return WalkStateCheck(False, None, 'outside_map')
        if world.occupancy[center_row, center_col] != Occupancy.FREE:
            return WalkStateCheck(False, None, 'center_not_free')
        ground_z = float(world.elevation_m[center_row, center_col])
        if not math.isfinite(ground_z):
            return WalkStateCheck(False, None, 'center_elevation_unknown')
        if self._clear(world, x_m, x_m, y_m, y_m, self.config.max_support_variation_m):
            return WalkStateCheck(True, ground_z, None)
        elevations = []
        for row, col in self._footprint_cells(grid, x_m, y_m, radius):
            if world.occupancy[row, col] != Occupancy.FREE:
                return WalkStateCheck(False, None, 'footprint_not_free')
            value = float(world.elevation_m[row, col])
            if not math.isfinite(value):
                return WalkStateCheck(False, None, 'footprint_elevation_unknown')
            elevations.append(value)
        if not elevations:
            return WalkStateCheck(False, None, 'no_known_support')
        if max(elevations) - min(elevations) > self.config.max_support_variation_m:
            return WalkStateCheck(False, None, 'uneven_support')
        return WalkStateCheck(True, ground_z, None)

    def _check_swept_support(
        self, world: WorldModel, source: WalkNode, target: WalkNode, horizontal: float,
    ) -> bool:
        """Check occupancy, elevation and simultaneous support over the moving disk."""
        grid = world.geometry
        x, y = source.x_m, source.y_m
        end_x, end_y = target.x_m, target.y_m
        ux, uy = (end_x - x) / horizontal, (end_y - y) / horizontal
        resolution = grid.resolution_m
        x0, y0 = grid.origin_x_m, grid.origin_y_m
        x1, y1 = x0 + grid.cols * resolution, y0 + grid.rows * resolution
        scale = max(abs(x), abs(y), abs(end_x), abs(end_y), abs(x0), abs(y0),
                    abs(x1), abs(y1), horizontal, resolution, self.config.footprint_radius_m)
        # Match stationary contact semantics and round outward for translated grids.
        radius = self.config.footprint_radius_m + max(1e-9, 8 * math.ulp(scale))

        def candidate_cells(start: float, end: float, origin: float, count: int) -> range:
            low = max(origin, min(start, end) - radius)
            high = min(origin + count * resolution, max(start, end) + radius)
            first = max(0, math.floor((low - origin) / resolution) - 1)
            last = min(count - 1, math.floor((high - origin) / resolution) + 1)
            return range(first, last + 1)

        rows = candidate_cells(y, end_y, y0, grid.rows)
        cols = candidate_cells(x, end_x, x0, grid.cols)
        events = []
        for row in rows:
            bottom = y0 + row * resolution - y
            top = y0 + (row + 1) * resolution - y
            for col in cols:
                left = x0 + col * resolution - x
                right = x0 + (col + 1) * resolution - x
                contact = _disk_contact_interval(ux, uy, horizontal, radius,
                                                 left, right, bottom, top)
                if contact is None:
                    continue
                height = float(world.elevation_m[row, col])
                if world.occupancy[row, col] != Occupancy.FREE or not math.isfinite(height):
                    return False
                enter, leave = contact
                events.extend(((enter, False, height), (leave, True, height)))

        active: Counter[float] = Counter()
        for _, leaving, height in sorted(events):
            # Entries sort before exits at the same distance: contact is closed.
            # Only entries can increase the range of active elevations.
            if leaving:
                active[height] -= 1
                if not active[height]:
                    del active[height]
            else:
                active[height] += 1
                if max(active) - min(active) > self.config.max_support_variation_m:
                    return False
        return True

    def _check_centerline_steps(self, world: WorldModel, source: WalkNode, target: WalkNode) -> bool:
        """Check height steps across every cell interval traversed by the centre."""
        grid = world.geometry
        x, y = source.x_m, source.y_m
        dx, dy = target.x_m - x, target.y_m - y
        row_a, col_a = grid.xy_to_cell(x, y)
        row_b, col_b = grid.xy_to_cell(target.x_m, target.y_m)
        x_lo, x_hi = sorted((x, target.x_m))
        y_lo, y_hi = sorted((y, target.y_m))
        crossings = {0.0, 1.0}
        for start, delta, origin, a, b in (
            (x, dx, grid.origin_x_m, col_a, col_b),
            (y, dy, grid.origin_y_m, row_a, row_b),
        ):
            if delta:
                for index in range(min(a, b) + 1, max(a, b) + 1):
                    t = (origin + index * grid.resolution_m - start) / delta
                    if 0.0 < t < 1.0:
                        crossings.add(t)

        # The containing cell is constant between successive face crossings.
        previous = float(world.elevation_m[row_a, col_a])
        limit = self.config.max_step_height_m + 1e-12
        for left, right in pairwise(sorted(crossings)):
            middle = (left + right) / 2
            # Keep computed points within the already validated endpoint extent.
            x_m = min(x_hi, max(x_lo, x + middle * dx))
            y_m = min(y_hi, max(y_lo, y + middle * dy))
            row, col = grid.xy_to_cell(x_m, y_m)
            height = float(world.elevation_m[row, col])
            if abs(height - previous) > limit:
                return False
            previous = height
        return abs(float(world.elevation_m[row_b, col_b]) - previous) <= limit

    def check_motion(self, world: WorldModel, source: WalkNode,
                     target: WalkNode) -> bool:
        """Check continuous footprint support and preserve the existing step rules."""
        dx = target.x_m - source.x_m
        dy = target.y_m - source.y_m
        horizontal = math.hypot(dx, dy)
        if not math.isfinite(horizontal) or horizontal <= 0:
            return False
        grid = world.geometry
        margin = self.config.footprint_radius_m + 1e-9
        x_end = grid.origin_x_m + grid.cols * grid.resolution_m
        y_end = grid.origin_y_m + grid.rows * grid.resolution_m
        if all(min(p.x_m - grid.origin_x_m, x_end - p.x_m, p.y_m - grid.origin_y_m, y_end - p.y_m) >= margin
               for p in (source, target)) and self._clear(
                   world, min(source.x_m, target.x_m), max(source.x_m, target.x_m),
                   min(source.y_m, target.y_m), max(source.y_m, target.y_m),
                   min(self.config.max_support_variation_m, self.config.max_step_height_m)):
            return True
        interval = world.geometry.resolution_m / 4
        sample_count = max(1, math.ceil(horizontal / interval))
        previous_z = None
        for index in range(sample_count + 1):
            fraction = index / sample_count
            x = target.x_m if index == sample_count else source.x_m + fraction * dx
            y = target.y_m if index == sample_count else source.y_m + fraction * dy
            check = self._sample_state(world, x, y)
            if not check.valid:
                return False
            if previous_z is not None and abs(check.ground_z_m - previous_z) > (
                    self.config.max_step_height_m + 1e-12):
                return False
            previous_z = check.ground_z_m
        # Endpoint footprint checks cover the full map envelope by convexity.
        return (self._check_swept_support(world, source, target, horizontal)
                and self._check_centerline_steps(world, source, target))

    @staticmethod
    def _make_edge(source: WalkNode, target: WalkNode) -> WalkEdge:
        horizontal = math.hypot(target.x_m - source.x_m,
                                target.y_m - source.y_m)
        delta_z = target.z_m - source.z_m
        return WalkEdge(
            source_id=source.id, target_id=target.id,
            horizontal_length_m=horizontal,
            length_m=math.hypot(horizontal, delta_z),
            delta_z_m=delta_z,
            slope_rad=math.atan2(delta_z, horizontal),
        )

    def sample_positions(self, world: WorldModel) -> tuple[tuple[WalkCandidate, ...], tuple[WalkNode, ...]]:
        """Select candidate cell centres and retain valid WALK positions."""
        if not isinstance(world, WorldModel):
            raise TypeError('world must be WorldModel')
        grid = world.geometry
        stride = self.config.node_stride_cells
        candidates = []
        nodes = []
        for row in range(0, grid.rows, stride):
            for col in range(0, grid.cols, stride):
                x_m, y_m = grid.cell_to_xy(row, col)
                check = self.check_state(world, x_m, y_m)
                candidates.append(WalkCandidate(row, col, x_m, y_m, check))
                if check.valid:
                    node = WalkNode(row * grid.cols + col, row, col,
                                    x_m, y_m, check.ground_z_m)
                    nodes.append(node)
        return tuple(candidates), tuple(nodes)

    def build(self, world: WorldModel) -> WalkGraph:
        """Select candidate cell centres, filter states, then validate edges."""
        candidates, nodes = self.sample_positions(world)
        grid = world.geometry
        stride = self.config.node_stride_cells
        by_cell = {(node.row, node.col): node for node in nodes}
        edges = []
        offsets = ((0, stride), (stride, 0),
                   (stride, stride), (stride, -stride))
        for source in nodes:
            for row_offset, col_offset in offsets:
                target = by_cell.get((source.row + row_offset,
                                      source.col + col_offset))
                if target is None:
                    continue
                if row_offset and col_offset:
                    # Require both orthogonal lattice states to avoid corner cuts.
                    if ((source.row + row_offset, source.col) not in by_cell or
                            (source.row, source.col + col_offset) not in by_cell):
                        continue
                if self.check_motion(world, source, target):
                    edges.append(self._make_edge(source, target))
        return WalkGraph(grid, self.config, tuple(candidates),
                         tuple(nodes), tuple(edges))
