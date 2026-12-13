"""Deterministic synthetic Mission 1 truth, observations and witnessed queries."""

from dataclasses import dataclass, replace
import math

import numpy as np

from .airspace import Airspace, VoxelOccupancy
from .analytic_geometry import AnalyticSpace, Box, Region
from .graph import MovementType
from .multimodal import MultimodalBuildConfig
from .test_rooms import AirRoom, GroundRoom
from .transition_fixtures import TEST_LIMITS
from .walk_graph import WalkBuildConfig
from .world import Occupancy

GROUND_RESOLUTION = 0.125
AIR_RESOLUTION = 0.125
WALK = WalkBuildConfig(0.15, 0.03, 0.08, 4)
ROBOT = MultimodalBuildConfig(WALK, 0.75, 1.10, 0.15, 0.875, TEST_LIMITS, TEST_LIMITS)
SPLITS = ("development", "optimization", "held_out")


def region(name, *corners):
    return Region(name, Box(*corners))


@dataclass(frozen=True)
class Relief:
    slope_x: float = 0.0
    patches: tuple[tuple[Box, float], ...] = ()

    def height(self, x, y):
        return self.slope_x * x + sum(z for box, z in self.patches
                                      if box.lower[0] <= x < box.upper[0] and box.lower[1] <= y < box.upper[1])


@dataclass(frozen=True)
class Query:
    name: str
    waypoints: tuple[tuple[float, float, float], ...]
    moves: tuple[MovementType, ...]
    expected: str
    justification: str


@dataclass(frozen=True)
class Environment:
    name: str
    family: str
    split: str
    seed: int
    ground_truth: AnalyticSpace
    queries: tuple[Query, ...]
    relief: Relief = Relief()
    air_truth: AnalyticSpace | None = None
    ground_hidden: tuple[Region, ...] = ()
    air_hidden: tuple[Region, ...] = ()
    replay: str | None = None
    frame: int | None = None
    config: MultimodalBuildConfig = ROBOT

    def _observe_ground(self):
        truth = GroundRoom(self.name, self.ground_truth, GROUND_RESOLUTION, self.config.walk, ()).to_world()
        grid = truth.geometry
        x = grid.origin_x_m + np.arange(grid.cols) * grid.resolution_m
        y = grid.origin_y_m + np.arange(grid.rows) * grid.resolution_m
        occ = truth.occupancy.copy()
        z = np.array([[self.relief.height(px + grid.resolution_m / 2, py + grid.resolution_m / 2)
                       for px in x] for py in y])
        for hidden in self.ground_hidden:
            xsel, ysel = _overlaps((x, y), grid.resolution_m, hidden.box)
            occ[np.ix_(ysel, xsel)] = Occupancy.UNKNOWN
        z[occ == Occupancy.UNKNOWN] = np.nan
        return replace(truth, occupancy=occ, elevation_m=z)

    def observed_world(self):
        """Only this censored snapshot is passed to graph generation."""
        ground = self._observe_ground()
        if self.air_truth is None:
            return ground
        air = AirRoom(self.name, self.air_truth, self.config.fly_clearance_m, ()).to_world(AIR_RESOLUTION).airspace
        geometry = air.geometry
        x, y, z = (origin + np.arange(count) * AIR_RESOLUTION
                   for origin, count in zip(geometry.origin_xyz_m, reversed(air.occupancy.shape)))
        voxels = air.occupancy.copy()
        for hidden in self.air_hidden:
            xsel, ysel, zsel = _overlaps((x, y, z), AIR_RESOLUTION, hidden.box)
            voxels[np.ix_(zsel, ysel, xsel)] = VoxelOccupancy.UNKNOWN
        return replace(ground, frame_id=geometry.frame_id, airspace=Airspace(geometry, voxels))


def _overlaps(axes, spacing, box):
    return [(cells < hi) & (cells + spacing > lo)
            for cells, lo, hi in zip(axes, box.lower, box.upper)]


def _ground_query(name, points, relief=Relief(), *, expected="feasible", reason="Clear polyline witness."):
    xyz = tuple((x, y, relief.height((math.floor(x / GROUND_RESOLUTION) + 0.5) * GROUND_RESOLUTION,
                                     (math.floor(y / GROUND_RESOLUTION) + 0.5) * GROUND_RESOLUTION))
                for x, y in points)
    return Query(name, xyz, (MovementType.WALK,) * (len(xyz) - 1), expected, reason)


def _air_query(name, a, b, expected="feasible", reason="Clear swept-sphere witness."):
    return Query(name, (a, b), (MovementType.FLY,), expected, reason)


def environments(*, splits=SPLITS):
    """Frozen parametrized layouts. Each split uses different dimensions or geometry."""
    for i, split in enumerate(SPLITS):
        if split not in splits:
            continue
        seed = 1709 + i * 1009
        w, h = ((4, 3), (5, 3.5), (4.5, 5))[i]
        bounds = Box((0, 0), (w, h))
        mid, cy = w / 2, h / 2
        horizontal = ((0.625, cy), (w - 0.625, cy))
        bottom = ((0.625, 0.5), (w - 0.625, 0.5))

        def ground(family, blockers=(), query=None, *, tag="", relief=Relief(), hidden=()):
            return Environment(f"{family}{tag}_{split}", family, split, seed,
                               AnalyticSpace(bounds, blockers), (query or _ground_query("cross", bottom),),
                               relief, ground_hidden=hidden)

        yield ground("open_room")
        rng = np.random.default_rng(seed)
        blocks = tuple(region(f"debris_{j}", (x, y), (x + size, y + size))
                       for j, (x, y, size) in enumerate(zip(rng.uniform(.75, w - .9, size=3 + i),
                                                            rng.uniform(1, h - .75, size=3 + i),
                                                            rng.choice((.25, .375, .5), size=3 + i))))
        yield ground("clutter", blocks)
        wall = region("wall", (mid - .125, 0), (mid + .125, h))
        partition = _ground_query("cross_wall", horizontal, expected="physical_infeasible",
                                  reason="A floor-to-boundary partition separates the endpoint components.")
        yield ground("solid_wall", (wall,), partition)
        for tag, width in (("below", .25), ("at", 2 * WALK.footprint_radius_m), ("above", .75 + i * .125)):
            lo, hi = cy - width / 2, cy + width / 2
            door = (region("lower jamb", (mid - .125, 0), (mid + .125, lo)),
                    region("upper jamb", (mid - .125, hi), (mid + .125, h)))
            corridor = (region("lower side", (0, 0), (w, lo)), region("upper side", (0, hi), (w, h)))
            feasible = width > 2 * WALK.footprint_radius_m
            query = _ground_query("cross_gap", horizontal,
                                  expected="feasible" if feasible else "physical_infeasible",
                                  reason=("Clear corridor centreline." if feasible
                                          else "Full separating barrier or passage excludes the closed WALK disk."))
            # Corridor endpoints can be physically invalid when the passage is too narrow.
            yield ground("doorway", door, query, tag=f"_{tag}")
            yield replace(ground("corridor", corridor, query, tag=f"_{tag}"),
                          config=replace(ROBOT, walk=replace(WALK, node_stride_cells=1)))
        second = 3 * w / 4
        rooms = (region("north wall", (mid - .125, 1), (mid + .125, h)),
                 region("south wall", (second - .125, 0), (second + .125, 1)))
        turn = ((.625, .5), (mid + .375, .5), (mid + .375, 1.5), (w - .375, 1.5))
        yield ground("multiroom", rooms, _ground_query("connected_rooms", turn))
        maze = (region("maze upper", (1.125, .875), (1.375, h)),
                region("maze lower", (2.125, 0), (2.375, h - .875)),
                region("dead-end", (2.75, 1.0), (3.0, h - 1.0)))
        weave = ((.625, .5), (1.75, .5), (1.75, h-.375), (2.625, h-.375), (w-.375, h-.375))
        yield ground("maze_bottleneck_dead_end", maze, _ground_query("weave", weave))
        yield ground("disconnected", (wall, region("island", (.875, 1), (1.25, 1.5))), partition)
        for family, relief, crossed, reason in (
            ("ramp_slope", Relief(slope_x=.05 + i * .0125), True, "Raster risers and local variation remain below WALK limits."),
            ("steps_rough", Relief(patches=tuple((Box((mid + .125*j, 0), (mid + .125*(j+1), h)),
                                                  .025 * (1 + (j % 2))) for j in range(4))), False,
             "The disk spans incompatible bands in the rough strip."),
            ("uneven_surface", Relief(patches=((Box((mid, .75), (mid + .375, h - .5)), .16),)), False,
             "A direct motion intersects the isolated uneven patch."),
            ("raised_platform", Relief(patches=((Box((mid, 0), (w, h)), .20 + i * .025),)), False,
             "Full-width step exceeds the 0.08 m provisional limit."),
        ):
            category = ("feasible" if crossed else "blocked_motion" if family == "uneven_surface"
                        else "physical_infeasible")
            candidate = ground(family, query=_ground_query("cross_relief", horizontal, relief,
                                                          expected=category, reason=reason), relief=relief)
            if family == "uneven_surface":
                candidate = replace(candidate, queries=(*candidate.queries, _ground_query("bypass_patch", bottom, relief)))
            yield candidate
        steep = Relief(slope_x=.20 + i * .05)
        yield ground("ramp_slope", relief=steep, tag="_steep",
                     query=_ground_query("steep_cross", horizontal, steep, expected="physical_infeasible",
                                         reason="Raster bands spanning the footprint exceed local support limits."))

        hidden = region("unobserved band", (mid - .5, 0), (mid + .5, h))
        unobserved = _ground_query("cross_hidden", horizontal, expected="unobserved",
                                   reason="Physical floor is clear but its middle band has not been mapped.")
        concealed_debris = region("concealed debris", (mid-.25, .5), (mid+.25, 1))
        yield ground("partial_room", (concealed_debris,), query=unobserved, hidden=(hidden,))
        for family in ("progressive_discovery", "expanding_mapped_area"):
            replay = f"{family}_{split}"
            for frame in range(3):
                boundary = (mid - .5, mid + .5, w)[frame]
                mask = (region("unmapped extent", (boundary, 0), (w, h)),) if frame < 2 else ()
                yield replace(ground(family, query=unobserved if mask else _ground_query("cross_hidden", horizontal),
                                     tag=f"_{frame}", hidden=mask), replay=replay, frame=frame)
        for family in ("dynamic_obstacle", "blocked_reopened"):
            replay = f"{family}_{split}"
            for frame in range(3):
                if family == "dynamic_obstacle" and frame:
                    y = cy if frame == 1 else .5
                    obstacles = (region("moving box", (mid-.25, y-.25), (mid+.25, y+.25)),)
                    query = (_ground_query("cross_moving_box", horizontal, expected="blocked_motion",
                                           reason="This segment meets a moving obstacle; a detour may exist.")
                             if frame == 1 else _ground_query("cross_moving_box", horizontal))
                else:
                    obstacles = (wall,) if frame == 1 else ()
                    query = partition if obstacles else _ground_query("cross_wall", horizontal)
                yield replace(ground(family, obstacles, query,
                                     tag=f"_{frame}"), replay=replay, frame=frame)

        def aerial(family, ceiling, blockers=(), air_query=None, *, ground_obstacles=(), air_hidden=(), tag=""):
            air_bounds = Box((0, 0, 0), (w, h, ceiling))
            return replace(ground(family, ground_obstacles, tag=tag), air_truth=AnalyticSpace(air_bounds, blockers),
                           air_hidden=air_hidden, queries=(air_query or _air_query("across_air",
                               (.625, cy, .625), (w-.625, cy, .625)),))

        yield aerial("open_air", (1.5, 2.25, 2.75)[i])
        yield aerial("ceiling_height", (.5, .75, 1.0)[i],
                     air_query=_air_query("mid_ceiling", (.625, cy, .25), (w-.625, cy, .25)))
        yield aerial("low_ceiling", .25, air_query=_air_query("no_sphere_clearance", (.625, cy, .125),
                     (w-.625, cy, .125), expected="physical_infeasible",
                     reason="Ceiling is lower than the provisional sphere diameter."))
        overhead = region("hanging slab", (mid-.375, 0, .5), (mid+.375, h, 1))
        yield aerial("overhead_obstacle", 1.5, (overhead,),
                     _air_query("below_overhead", (.625, cy, .25), (w-.625, cy, .25)))
        air_blocks = (region("shelf", (.875, .75, .375), (1.25 + .125*i, h-.5, 1.125)),
                      region("beam", (mid, .75, .625), (mid+.375, h, 1.375)))
        yield aerial("restricted_air", 1.5, air_blocks,
                     _air_query("below_and_beside_shelves", (.625, .375, .5), (w-.625, .375, .5)))
        hidden_air = (region("unknown voxel band", (mid-.25, 0, 0), (mid+.25, h, 1.5)),)
        yield aerial("unknown_air", 1.5, air_hidden=hidden_air,
                     air_query=_air_query("cross_unknown_air", (.625, cy, .625), (w-.625, cy, .625),
                                           expected="unobserved", reason="Clear truth is censored in the aerial band."))
        low_wall = region("low partition", (mid-.125, 0, 0), (mid+.125, h, .375))
        bridge = aerial("flight_assisted", 1.5, (low_wall,), ground_obstacles=(wall,))
        left, right = (.625, cy, 0), (w-.625, cy, 0)
        hover_left, hover_right = (.625, cy, .875), (w-.625, cy, .875)
        yield replace(bridge, queries=(partition, Query("walk_fly_walk",
                      ((.375, cy, 0), left, hover_left, hover_right, right, (w-.375, cy, 0)),
                      (MovementType.WALK, MovementType.TAKEOFF, MovementType.FLY, MovementType.LAND,
                       MovementType.WALK), "feasible",
                      "Ground approaches, clear contact columns and a swept-sphere crossing over the partition.")))
        for takeoff in (True, False):
            name = "takeoff_regions" if takeoff else "landing_regions"
            # The blocked pad has a full-height nearby column across the hover point.
            ceiling_block = region("blocked staging", (mid-.25, cy-.25, .625), (mid+.25, cy+.25, 1.125))
            scenario = aerial(name, 1.5, (ceiling_block,))
            kind = MovementType.TAKEOFF if takeoff else MovementType.LAND
            clear = ((.625, cy, 0), (.625, cy, .875))
            blocked = ((mid, cy, 0), (mid, cy, .875))
            yield replace(scenario, queries=tuple(Query(label, poses if takeoff else poses[::-1], (kind,),
                            status, explanation) for label, poses, status, explanation in (
                            ("clear_pad", clear, "feasible", "Clear ground support and vertical envelope."),
                            ("blocked_pad", blocked, "blocked_motion", "Staging point lies inside a physical solid."))))
