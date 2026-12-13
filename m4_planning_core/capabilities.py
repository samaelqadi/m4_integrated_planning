"""Map evidence available to future validation rules."""

from dataclasses import dataclass

import numpy as np

from .world import Occupancy, WorldModel


@dataclass(frozen=True)
class WorldCapabilities:
    """Flags describe available evidence at the map level."""

    ground_occupancy: bool = False
    terrain_elevation: bool = False
    fly_clearance: bool = False


def capabilities_for(world: WorldModel) -> WorldCapabilities:
    """Describe validated map evidence before any local state or motion check."""
    return WorldCapabilities(
        ground_occupancy=bool(np.any(world.occupancy != Occupancy.UNKNOWN)),
        terrain_elevation=bool(np.any(np.isfinite(world.elevation_m))),
        fly_clearance=world.airspace is not None and world.airspace.has_known_free,
    )
