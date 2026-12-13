"""Synthetic demonstration inputs for the deterministic multimodal builder."""

from dataclasses import dataclass, replace

from .airspace import Point3
from .analytic_geometry import AnalyticSpace, Box, Region
from .multimodal import MultimodalBuildConfig
from .room import RoomConfig
from .test_rooms import AirRoom, GroundRoom, make_ground_rooms
from .transition_fixtures import TEST_LIMITS, make_transition_cases
from .world import WorldModel


@dataclass(frozen=True)
class MultimodalScenario:
    name: str
    ground: GroundRoom
    air: AirRoom | None
    voxel_resolution_m: float | None
    config: MultimodalBuildConfig
    reachability_xyz: tuple[Point3, Point3] | None = None
    asymmetric_walk_xyz: Point3 | None = None

    def to_world(self) -> WorldModel:
        ground = self.ground.to_world()
        if self.air is None:
            return ground
        air = self.air.to_world(self.voxel_resolution_m)
        return WorldModel(ground.geometry, ground.elevation_m, ground.occupancy,
                          frame_id=air.frame_id, airspace=air.airspace)


def make_multimodal_scenarios(doorway: RoomConfig) -> tuple[MultimodalScenario, ...]:
    """Reuse the earlier rooms with explicit synthetic sampling settings."""
    ground_rooms = {room.name: room for room in make_ground_rooms(doorway)}
    transitions = {case.name: case for case in make_transition_cases()}
    overhead = transitions["hanging_obstacle"]
    landing = transitions["clear_takeoff"]

    bounds = Box((0.0, 0.0, 0.0), (4.0, 4.0, 3.0))
    empty_air = AirRoom("empty_air", AnalyticSpace(bounds), 0.15, ())
    # Extend the existing full-width ground partition into a 0.50 m solid wall.
    wall = ground_rooms["solid_wall"].space.obstacles[0]
    wall_box = Box((*wall.box.lower, 0.0), (*wall.box.upper, 0.50))
    wall_air = AirRoom("short_solid_wall", AnalyticSpace(bounds, (Region(wall.name, wall_box),)),
                       0.15, ())
    unknown = Region("unobserved slab", Box((1.55, 0.0, 0.0), (1.65, 4.0, 3.0)))
    unknown_pocket = Region("unobserved pocket", Box((2.65, 0.25, 0.25), (2.90, 0.55, 0.55)))
    unknown_air = AirRoom("unknown_slab", AnalyticSpace(bounds, unknown=(unknown, unknown_pocket)),
                          0.15, ())
    # This sliver lies between two clear FLY lattice states, so motion checking
    # must see it even though both endpoints pass the stationary validator.
    sliver = Region("hanging sliver", Box((0.74, 0.35, 1.10), (0.86, 0.45, 1.30)))
    overhead_air = replace(overhead.air, space=replace(
        overhead.air.space, obstacles=(*overhead.air.space.obstacles, sliver),
    ))

    def scenario(name, ground, stride, air, voxel, *, reachability=None,
                 asymmetric_walk=None):
        ground = replace(ground, settings=replace(ground.settings, node_stride_cells=stride))
        land = replace(TEST_LIMITS, support_radius_m=0.30) if asymmetric_walk else TEST_LIMITS
        build = MultimodalBuildConfig(
            walk=ground.settings, fly_spacing_m=0.80, fly_neighbor_radius_m=1.10,
            fly_clearance_m=0.15, staging_height_m=0.90, takeoff=TEST_LIMITS, land=land,
        )
        return MultimodalScenario(name, ground, air, voxel, build, reachability, asymmetric_walk)

    # The nominal pad centre is a cell centre for this deterministic ground lattice.
    x, y = landing.ground.to_world().geometry.cell_to_xy(20, 20)
    pad = (x, y, 0.0)
    return (
        scenario("empty", ground_rooms["empty"], 4, empty_air, 0.10),
        scenario("solid_wall", ground_rooms["solid_wall"], 4, wall_air, 0.10,
                 reachability=((1.125, 1.125, 0.0), (3.125, 1.125, 0.0))),
        scenario("overhead", overhead.ground, 20, overhead_air, 0.05),
        scenario("unknown_airspace", ground_rooms["empty"], 4, unknown_air, 0.05),
        scenario("ground_only", ground_rooms["doorway"], 8, None, None),
        scenario("asymmetric_fine", landing.ground, 20, landing.air, 0.05, asymmetric_walk=pad),
        scenario("asymmetric_coarse", landing.ground, 20, landing.air, 0.50, asymmetric_walk=pad),
    )
