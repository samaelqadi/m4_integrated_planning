"""Common synthetic inputs and fixed budgets for the Stage 5 smoke tests."""

from dataclasses import replace

from .analytic_geometry import AnalyticSpace, Region, Box
from .prm import PrmBuildConfig
from .room import RoomConfig
from .stage4_fixtures import MultimodalScenario, make_multimodal_scenarios
from .test_rooms import AirRoom, make_ground_rooms


WALK_ATTEMPTS = 80
FLY_ATTEMPTS = 96
WALK_NEIGHBOR_RADIUS_M = 0.80
SMOKE_SEED = 7


def make_prm_scenarios(doorway: RoomConfig) -> tuple[MultimodalScenario, ...]:
    """Reuse Stage 4 cases and give two existing ground rooms synthetic airspace."""
    base = make_multimodal_scenarios(doorway)
    ground = {room.name: room for room in make_ground_rooms(doorway)}
    added = []
    for name, height in (("narrow_corridor", 0.55), ("disconnected", 0.50)):
        room = ground[name]
        bounds = Box((*room.space.bounds.lower, 0.0), (*room.space.bounds.upper, 3.0))
        obstacles = tuple(
            Region(region.name, Box((*region.box.lower, 0.0), (*region.box.upper, height)))
            for region in room.space.obstacles
        )
        air = AirRoom(f"{name}_air", AnalyticSpace(bounds, obstacles), 0.15, ())
        added.append(MultimodalScenario(name, room, air, 0.05,
                                        replace(base[0].config, walk=room.settings)))
    return (*base, *added)


def prm_config(
    case: MultimodalScenario, *, walk_attempts: int = WALK_ATTEMPTS,
    fly_attempts: int = FLY_ATTEMPTS, seed: int = SMOKE_SEED,
) -> PrmBuildConfig:
    motion = case.config
    return PrmBuildConfig(
        walk=motion.walk, walk_attempts=walk_attempts, fly_attempts=fly_attempts,
        walk_neighbor_radius_m=WALK_NEIGHBOR_RADIUS_M,
        fly_neighbor_radius_m=motion.fly_neighbor_radius_m, fly_clearance_m=motion.fly_clearance_m,
        staging_height_m=motion.staging_height_m, takeoff=motion.takeoff, land=motion.land,
        seed=seed,
    )
