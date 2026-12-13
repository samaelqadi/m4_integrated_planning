"""Synthetic cases and an independent analytic oracle for Stage 3B."""

from dataclasses import dataclass, replace
import math
from typing import Literal

from .airspace import Point3
from .analytic_geometry import (
    AnalyticSpace, Box, Region, TOLERANCE_M, check_point, check_segment,
)
from .test_rooms import AirRoom, GroundRoom, GroundSurface, make_air_rooms
from .transition_validation import TransitionLimits
from .walk_graph import WalkBuildConfig
from .world import WorldModel


@dataclass(frozen=True)
class TransitionCase:
    name: str
    direction: Literal["TAKEOFF", "LAND"]
    ground: GroundRoom
    air: AirRoom
    walk_xyz: Point3
    fly_xyz: Point3
    limits: TransitionLimits
    expected_reason: str | None = None
    airborne_waypoints: tuple[Point3, ...] = ()

    def to_world(self, voxel_resolution_m: float) -> WorldModel:
        ground = self.ground.to_world()
        air = self.air.to_world(voxel_resolution_m)
        return WorldModel(ground.geometry, ground.elevation_m, ground.occupancy,
                          frame_id=air.frame_id, airspace=air.airspace)


# Synthetic test parameters. The 0.15 m FLY radius is inherited from Stage 3A.
TEST_LIMITS = TransitionLimits(
    support_radius_m=0.20, max_support_variation_m=0.30,
    max_step_height_m=0.05, max_slope_rad=0.10, min_staging_height_m=0.55,
    clearance_m=0.15, contact_radius_m=0.18, contact_body_height_m=0.30, lift_gap_m=0.02,
)
_TEST_WALK = WalkBuildConfig(0.10, 0.30, 0.05, 1)


def _ground_for(air: AirRoom, *, unknown: tuple[Region, ...] = (),
                surface: GroundSurface = GroundSurface()) -> GroundRoom:
    box = air.space.bounds
    obstacles = tuple(
        Region(region.name, Box(region.box.lower[:2], region.box.upper[:2]))
        for region in air.space.obstacles
        if region.box.lower[2] <= 0.0 < region.box.upper[2]
    )
    return GroundRoom(air.name, AnalyticSpace(Box(box.lower[:2], box.upper[:2]), obstacles, unknown),
                      0.05, _TEST_WALK, (), surface)


def make_transition_cases() -> tuple[TransitionCase, ...]:
    overhead, landing = make_air_rooms()
    empty = AirRoom("empty_air", AnalyticSpace(landing.space.bounds), 0.15, ())
    low_box = Region("low corner block", Box((1.11, 1.11, 0.04), (1.22, 1.22, 0.09)))
    low = AirRoom("low_corner", AnalyticSpace(empty.space.bounds, (low_box,)), 0.15, ())
    low_unknown = AirRoom("low_unknown", AnalyticSpace(empty.space.bounds, unknown=(low_box,)),
                          0.15, ())
    overhead_ground, landing_ground = _ground_for(overhead), _ground_for(landing)
    flat, low_ground = _ground_for(empty), _ground_for(low)
    unsupported = _ground_for(empty, unknown=(
        Region("unobserved support", Box((1.16, 0.75), (1.4, 1.25))),
    ))
    ramp = _ground_for(empty, surface=GroundSurface(rise_per_m_x=0.20))
    ramp_air = AirRoom("ramp_air", AnalyticSpace(
        empty.space.bounds, (Region("terrain bound", Box((0, 0, 0), (4, 4, 0.8))),),
    ), 0.15, ())
    step_box = Box((2.0, 0.0), (4.0, 4.0))
    step = _ground_for(empty, surface=GroundSurface(
        platform=Region("raised platform", step_box), platform_rise_m=0.2,
    ))
    step_air = AirRoom("step_air", AnalyticSpace(
        empty.space.bounds, (Region("platform volume", Box((2, 0, 0), (4, 4, 0.2))),),
    ), 0.15, ())

    pad, hover = (1.0, 1.0, 0.0), (1.0, 1.0, 1.0)
    limits = TEST_LIMITS
    return (
        TransitionCase("clear_takeoff", "TAKEOFF", landing_ground, landing, pad, hover, limits),
        TransitionCase("clear_landing", "LAND", landing_ground, landing, pad, hover, limits),
        TransitionCase("too_small_landing_pad", "LAND", landing_ground, landing, pad, hover,
                       replace(limits, support_radius_m=0.30), "ground_support:obstacle"),
        TransitionCase("blocked_takeoff_column", "TAKEOFF", landing_ground, landing,
                       (2.75, 2.25, 0.0), (2.75, 2.25, 1.7), limits, "airborne_motion:obstacle"),
        TransitionCase("unsupported_landing", "LAND", unsupported, empty, pad, hover, limits,
                       "ground_support:unknown"),
        TransitionCase("unknown_airspace", "LAND", overhead_ground, overhead,
                       (0.55, 3.2, 0.0), (0.55, 3.2, 2.55), limits, "airborne_motion:unknown"),
        TransitionCase("hanging_obstacle", "TAKEOFF", overhead_ground, overhead,
                       (1.8, 2.0, 0.0), (1.8, 2.0, 2.7), limits, "airborne_motion:obstacle"),
        TransitionCase("ceiling_clearance", "TAKEOFF", flat, empty,
                       pad, (1.0, 1.0, 2.9), limits, "fly_state:outside_bounds"),
        TransitionCase("excessive_slope", "LAND", ramp, ramp_air,
                       (1.025, 1.025, 0.205), (1.025, 1.025, 1.2), limits,
                       "ground_support:slope_limit"),
        TransitionCase("excessive_step", "TAKEOFF", step, step_air,
                       (1.9, 1.0, 0.0), (1.9, 1.0, 1.0), limits, "ground_support:step_limit"),
        TransitionCase("staging_outside_map", "LAND", flat, empty,
                       pad, (4.1, 1.0, 1.0), limits, "fly_state:outside_bounds"),
        TransitionCase("support_outside_map", "TAKEOFF", flat, empty,
                       (0.18, 1.0, 0.0), hover, limits, "ground_support:outside_bounds"),
        TransitionCase("contact_envelope_blocked", "TAKEOFF", low_ground, low,
                       pad, hover, limits, "contact_column:obstacle"),
        TransitionCase("contact_envelope_unknown", "LAND", low_ground, low_unknown,
                       pad, hover, limits, "contact_column:unknown"),
        TransitionCase("smaller_test_envelope", "TAKEOFF", low_ground, low, pad, hover,
                       replace(limits, clearance_m=0.10, contact_radius_m=0.12,
                               contact_body_height_m=0.20)),
        TransitionCase("nonvertical_airborne_leg", "TAKEOFF", flat, empty,
                       pad, (2.1, 1.8, 0.85), limits, airborne_waypoints=((1.4, 1, 0.6),)),
        TransitionCase("staging_too_low", "LAND", flat, empty,
                       pad, (1.0, 1.0, 0.25), limits, "fly_state:staging_height"),
        TransitionCase("touchdown_height_mismatch", "LAND", flat, empty,
                       (1.0, 1.0, 0.04), hover, limits, "walk_state:ground_height_mismatch"),
    )


def _ground_profile(room: GroundRoom, xy: tuple[float, float],
                    radius: float) -> tuple[float, float, float]:
    """Return centre height, height range and step for flat, ramp or single-step fixtures."""
    surface = room.surface
    height = surface.base_z_m + (xy[0] - room.space.bounds.lower[0]) * surface.rise_per_m_x
    if surface.platform is None:
        return height, 2 * radius * abs(surface.rise_per_m_x), 0.0
    if surface.rise_per_m_x != 0:
        raise ValueError("the analytic fixture oracle models a ramp or a step, not their combination")

    box = surface.platform.box
    on_platform = all(lo <= p < hi for p, lo, hi in zip(xy, box.lower, box.upper))
    if on_platform:
        height += surface.platform_rise_m
        gap = min(min(p - lo, hi - p) for p, lo, hi in zip(xy, box.lower, box.upper))
    else:
        gap = math.hypot(*(max(lo - p, 0.0, p - hi)
                           for p, lo, hi in zip(xy, box.lower, box.upper)))
    step = abs(surface.platform_rise_m) if gap <= radius + TOLERANCE_M else 0.0
    return height, step, step


def analytic_transition_reason(case: TransitionCase) -> str | None:
    """Decide the synthetic transition from the original shapes, without grid checks."""
    xy = case.walk_xyz[:2]
    limits, walk = case.limits, case.ground.settings
    for phase, radius, variation_limit in (
        ("walk_state", walk.footprint_radius_m, walk.max_support_variation_m),
        ("ground_support", limits.support_radius_m, limits.max_support_variation_m),
    ):
        terrain = check_point(case.ground.space, xy, radius)
        if not terrain.valid:
            return f"{phase}:{terrain.reason}"
        base, variation, step = _ground_profile(case.ground, xy, radius)
        if variation > variation_limit:
            return f"{phase}:uneven_support"
        if phase == "ground_support":
            if step > limits.max_step_height_m:
                return f"{phase}:step_limit"
            if math.atan(abs(case.ground.surface.rise_per_m_x)) > limits.max_slope_rad:
                return f"{phase}:slope_limit"
    if abs(base - case.walk_xyz[2]) > TOLERANCE_M:
        return "walk_state:ground_height_mismatch"
    if case.fly_xyz[2] - base < limits.min_staging_height_m:
        return "fly_state:staging_height"

    space = case.air.space

    def sphere_reason(start: Point3, end: Point3) -> str | None:
        if any(min(value - lo, hi - value) <= limits.clearance_m + TOLERANCE_M
               for point in (start, end)
               for value, lo, hi in zip(point, space.bounds.lower, space.bounds.upper)):
            return "outside_bounds"
        return check_segment(space, start, end, limits.clearance_m).reason

    staging = sphere_reason(case.fly_xyz, case.fly_xyz)
    if staging is not None:
        return f"fly_state:{staging}"

    top = base + limits.lift_gap_m + limits.contact_body_height_m
    lower, upper = space.bounds.lower, space.bounds.upper
    if (base < lower[2] or top + TOLERANCE_M >= upper[2]
            or min(min(value - lo, hi - value)
                   for value, lo, hi in zip(xy, lower[:2], upper[:2]))
            <= limits.contact_radius_m + TOLERANCE_M):
        return "contact_column:outside_bounds"

    def overlapping_projections(regions: tuple[Region, ...]) -> tuple[Region, ...]:
        return tuple(Region(region.name, Box(region.box.lower[:2], region.box.upper[:2]))
                     for region in regions
                     if region.box.upper[2] > base and region.box.lower[2] <= top + TOLERANCE_M)

    column = AnalyticSpace(Box(lower[:2], upper[:2]),
                          overlapping_projections(space.obstacles),
                          overlapping_projections(space.unknown))
    obstruction = check_point(column, xy, limits.contact_radius_m).reason

    join = (*xy, base + limits.lift_gap_m + limits.clearance_m)
    if case.direction == "TAKEOFF":
        route = (join, *case.airborne_waypoints, case.fly_xyz)
        if obstruction is not None:
            return f"contact_column:{obstruction}"
    else:
        route = (case.fly_xyz, *case.airborne_waypoints, join)
    for start, end in zip(route, route[1:]):
        reason = sphere_reason(start, end)
        if reason is not None:
            return f"airborne_motion:{reason}"
    return f"contact_column:{obstruction}" if obstruction is not None else None
