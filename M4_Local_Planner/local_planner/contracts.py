"""Typed boundaries for the fresh, hardware-independent M4 Local Planner.

The types carry producer-owned facts. They do not define robot constraints,
price movements, select global destinations, or imply physical authorization.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math
from typing import Protocol, Sequence


class Mode(StrEnum):
    WALK = "WALK"
    FLY = "FLY"


class Movement(StrEnum):
    FORWARD = "FORWARD"
    ROTATE = "ROTATE"
    FLY = "FLY"
    TAKEOFF = "TAKEOFF"
    LAND = "LAND"


class Outcome(StrEnum):
    SUCCEEDED = "SUCCEEDED"
    REJECTED = "REJECTED"
    PARTIAL = "PARTIAL"
    CANCELLED = "CANCELLED"
    UNKNOWN = "UNKNOWN"
    PROVIDER_OUTAGE = "PROVIDER_OUTAGE"


@dataclass(frozen=True, slots=True)
class Pose:
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float
    mode: Mode

    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in (self.x_m, self.y_m, self.z_m, self.yaw_rad)):
            raise ValueError("pose coordinates and yaw must be finite")
        if not isinstance(self.mode, Mode):
            raise TypeError("pose mode must be a Mode")

    def xyz(self) -> tuple[float, float, float]:
        return self.x_m, self.y_m, self.z_m


@dataclass(frozen=True, slots=True)
class ObservationManeuverRequest:
    """Optional GP-selected Mapping view and a confirmed-mode egress request.

    Both positions must be validated by planning and Motion Control. The request
    carries no authority to execute and does not insert or replace graph nodes.
    """
    viewpoint: Pose
    departure: Pose | None = None


@dataclass(frozen=True, slots=True)
class Box:
    """Axis-aligned metric box in the named planning frame."""
    low: tuple[float, float, float]
    high: tuple[float, float, float]
    source_id: str = ""

    def __post_init__(self) -> None:
        if len(self.low) != 3 or len(self.high) != 3:
            raise ValueError("box endpoints must have three coordinates")
        lx, ly, lz = self.low
        hx, hy, hz = self.high
        if not (math.isfinite(lx) and math.isfinite(ly) and math.isfinite(lz) and
                math.isfinite(hx) and math.isfinite(hy) and math.isfinite(hz)):
            raise ValueError("box endpoints must be finite")
        if lx > hx or ly > hy or lz > hz:
            raise ValueError("box lower endpoint exceeds upper endpoint")


@dataclass(frozen=True, slots=True)
class DynamicTrack:
    track_id: str
    position: tuple[float, float, float]
    velocity_mps: tuple[float, float, float]
    radius_m: float
    uncertainty_m: float
    observed_at_tick: int
    valid_through_tick: int
    velocity_uncertainty_mps: float = 0.0
    acceleration_uncertainty_mps2: float = 0.0

    def __post_init__(self) -> None:
        if not self.track_id or len(self.position) != 3 or len(self.velocity_mps) != 3:
            raise ValueError("dynamic track needs an ID and 3D position and velocity")
        if not all(math.isfinite(v) for v in (*self.position, *self.velocity_mps,
                                               self.radius_m, self.uncertainty_m,
                                               self.velocity_uncertainty_mps,
                                               self.acceleration_uncertainty_mps2)):
            raise ValueError("dynamic track values must be finite")
        if (self.radius_m < 0 or self.uncertainty_m < 0 or self.observed_at_tick < 0 or
                self.velocity_uncertainty_mps < 0 or self.acceleration_uncertainty_mps2 < 0):
            raise ValueError("invalid dynamic track bounds")
        if self.valid_through_tick < self.observed_at_tick:
            raise ValueError("track expires before its observation")


@dataclass(frozen=True, slots=True)
class ObservationEvidence:
    graph_id: str
    frame_id: str
    map_revision: int
    obstacle_revision: int
    localization_revision: int
    sensor_tick: int
    known_free_regions: tuple[Box, ...]
    observed_obstacles: tuple[Box, ...]
    unknown_regions: tuple[Box, ...] = ()
    dynamic_tracks: tuple[DynamicTrack, ...] = ()
    localization_sigma_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    obstacle_uncertainty_m: float = 0.0
    sensor_origin: tuple[float, float, float] | None = None
    sensor_yaw_rad: float = 0.0
    sensor_range_m: float | None = None
    sensor_fov_rad: float = math.tau
    stale: bool = False
    untracked_motion_speed_bound_mps: float = 0.0
    untracked_motion_acceleration_bound_mps2: float = 0.0
    sensor_near_range_m: float = 0.0

    def __post_init__(self) -> None:
        if not self.graph_id or not self.frame_id:
            raise ValueError("evidence must name graph and frame")
        if min(self.map_revision, self.obstacle_revision, self.localization_revision, self.sensor_tick) < 0:
            raise ValueError("evidence revisions and tick must be nonnegative")
        if len(self.localization_sigma_m) != 3 or any(
                not math.isfinite(v) or v < 0 for v in self.localization_sigma_m):
            raise ValueError("localization uncertainty must be three nonnegative finite values")
        if not math.isfinite(self.obstacle_uncertainty_m) or self.obstacle_uncertainty_m < 0:
            raise ValueError("obstacle uncertainty must be finite and nonnegative")
        if not math.isfinite(self.sensor_yaw_rad) or not math.isfinite(self.sensor_fov_rad) or \
                not 0 < self.sensor_fov_rad <= math.tau:
            raise ValueError("invalid sensor heading or field of view")
        if self.sensor_origin is not None and (len(self.sensor_origin)!=3 or not all(
                math.isfinite(v) for v in self.sensor_origin)):
            raise ValueError("invalid sensor origin")
        if self.sensor_range_m is not None and (not math.isfinite(self.sensor_range_m) or self.sensor_range_m<=0):
            raise ValueError("invalid sensor range")
        if (not math.isfinite(self.sensor_near_range_m) or self.sensor_near_range_m < 0 or
                (self.sensor_near_range_m and
                 (self.sensor_range_m is None or self.sensor_near_range_m > self.sensor_range_m))):
            raise ValueError("sensor near range must lie inside its outer range")
        if (not math.isfinite(self.untracked_motion_speed_bound_mps) or
                self.untracked_motion_speed_bound_mps<0 or
                not math.isfinite(self.untracked_motion_acceleration_bound_mps2) or
                self.untracked_motion_acceleration_bound_mps2<0):
            raise ValueError("invalid untracked dynamic-motion bounds")


@dataclass(frozen=True, slots=True)
class GlobalEdgeTicket:
    """One selected directed movement from the integrated Stack/Global Planner."""
    graph_id: str
    frame_id: str
    graph_revision: int
    map_revision: int
    execution_id: int
    edge_id: int
    edge_revision: int
    source_node_id: int
    target_node_id: int
    movement: Movement
    source: Pose
    target: Pose

    def __post_init__(self) -> None:
        if not self.graph_id or not self.frame_id:
            raise ValueError("ticket must name graph and frame")
        if min(self.graph_revision, self.map_revision, self.execution_id, self.edge_id,
               self.edge_revision, self.source_node_id, self.target_node_id) < 0:
            raise ValueError("ticket IDs and revisions must be nonnegative")
        if self.source.mode != self.target.mode and self.movement not in (Movement.TAKEOFF, Movement.LAND):
            raise ValueError("mode change requires directed transition movement")


@dataclass(frozen=True, slots=True)
class BodyEnvelope:
    """Occupied box relative to the producer-defined pose origin at zero yaw."""

    low_m: tuple[float, float, float]
    high_m: tuple[float, float, float]

    def __post_init__(self) -> None:
        if len(self.low_m) != 3 or len(self.high_m) != 3 or any(
                not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi
                for lo, hi in zip(self.low_m, self.high_m)):
            raise ValueError("body envelope needs three finite, positive dimensions")

    @property
    def horizontal_radius_m(self) -> float:
        x, y = (max(abs(lo), abs(hi)) for lo, hi in zip(self.low_m[:2], self.high_m[:2]))
        return math.hypot(x, y)

    def encloses(self, other: BodyEnvelope) -> bool:
        return all(lo <= a and b <= hi for lo, hi, a, b in
                   zip(self.low_m, self.high_m, other.low_m, other.high_m))


@dataclass(frozen=True, slots=True)
class RobotGeometry:
    """Yaw-oriented mode envelopes and optional whole-maneuver transition bounds.

    The supplier accounts for any permitted pitch, roll and mechanism motion
    in the bounds. A transition bound applies at every point of that directed
    motion, relative to the reference interpolated by the trajectory.
    """

    reference_id: str
    rolling: BodyEnvelope
    flying: BodyEnvelope
    takeoff: BodyEnvelope | None = None
    land: BodyEnvelope | None = None

    def __post_init__(self) -> None:
        if not self.reference_id:
            raise ValueError("robot geometry needs an explicit pose reference")
        for bound in (self.takeoff, self.land):
            if bound is not None and not (bound.encloses(self.rolling) and bound.encloses(self.flying)):
                raise ValueError("transition sweep must contain both endpoint boxes")

    def for_mode(self, mode: Mode) -> BodyEnvelope:
        return self.rolling if mode is Mode.WALK else self.flying

    def for_segment(self, source: Mode, target: Mode, movement: Movement) -> BodyEnvelope | None:
        if movement is Movement.TAKEOFF:
            return self.takeoff if source is Mode.WALK and target is Mode.FLY else None
        if movement is Movement.LAND:
            return self.land if source is Mode.FLY and target is Mode.WALK else None
        if ((movement is Movement.FORWARD and source is not Mode.WALK) or
                (movement is Movement.FLY and source is not Mode.FLY)):
            return None
        return self.for_mode(source) if source is target else None


@dataclass(frozen=True, slots=True)
class Capabilities:
    """An immutable snapshot reported by Motion Control or its simulator."""
    provider_revision: int
    modes: frozenset[Mode]
    movement_types: frozenset[Movement]
    max_speed_mps: tuple[tuple[Mode, float], ...]
    max_acceleration_mps2: tuple[tuple[Mode, float], ...]
    max_yaw_rate_radps: tuple[tuple[Mode, float], ...]
    max_slope_rad: tuple[tuple[Mode, float], ...]
    footprint_radius_m: tuple[tuple[Mode, float], ...]
    can_stop: bool
    can_rotate: bool
    can_hover: bool
    can_reverse: bool
    modified_trajectory_authorized: bool
    authorized_transition_edge_ids: frozenset[int] = frozenset()
    robot_geometry: RobotGeometry | None = None

    def __post_init__(self) -> None:
        if self.provider_revision < 0:
            raise ValueError("provider revision must be nonnegative")
        for values in (self.max_speed_mps, self.max_acceleration_mps2,
                       self.max_yaw_rate_radps, self.max_slope_rad, self.footprint_radius_m):
            for mode, amount in values:
                if mode not in self.modes or not math.isfinite(amount) or amount < 0:
                    raise ValueError("invalid provider capability value")

    def speed(self, mode: Mode) -> float | None:
        return dict(self.max_speed_mps).get(mode)

    def acceleration(self, mode: Mode) -> float | None:
        return dict(self.max_acceleration_mps2).get(mode)

    def radius(self, mode: Mode) -> float | None:
        if self.robot_geometry is not None and mode in self.modes:
            return self.robot_geometry.for_mode(mode).horizontal_radius_m
        return dict(self.footprint_radius_m).get(mode)

    def yaw_rate(self, mode: Mode) -> float | None:
        return dict(self.max_yaw_rate_radps).get(mode)

    def slope_limit(self, mode: Mode) -> float | None:
        return dict(self.max_slope_rad).get(mode)


@dataclass(frozen=True, slots=True)
class Trajectory:
    poses: tuple[Pose, ...]
    durations_s: tuple[float, ...]
    movements: tuple[Movement, ...]
    parent_ticket: GlobalEdgeTicket

    def __post_init__(self) -> None:
        if len(self.poses) < 2 or len(self.durations_s) != len(self.poses) - 1:
            raise ValueError("trajectory needs at least one segment and one duration per segment")
        if len(self.movements) != len(self.durations_s):
            raise ValueError("trajectory movement count differs from segment count")
        if any(not math.isfinite(d) or d <= 0 for d in self.durations_s):
            raise ValueError("segment durations must be positive and finite")

    @property
    def segment_count(self) -> int:
        return len(self.durations_s)


@dataclass(frozen=True, slots=True)
class SafetyBinding:
    trajectory_digest: str
    pose_digest: str
    graph_revision: int
    map_revision: int
    obstacle_revision: int
    localization_revision: int
    capability_revision: int


@dataclass(frozen=True, slots=True)
class Authorization:
    accepted: bool
    token: str | None
    binding: SafetyBinding
    reason: str


@dataclass(frozen=True, slots=True)
class ExecutionResult:
    attempt_id: int
    outcome: Outcome
    confirmed_pose: Pose | None
    executed_poses: tuple[Pose, ...]
    progress_fraction: float | None
    feedback_sequence: int
    reason: str = ""

    def __post_init__(self) -> None:
        if self.attempt_id < 0 or self.feedback_sequence < 0:
            raise ValueError("attempt and feedback IDs must be nonnegative")
        if self.progress_fraction is not None and not 0 <= self.progress_fraction <= 1:
            raise ValueError("progress fraction must lie in [0, 1]")


class MotionControl(Protocol):
    """Provisional provider contract; no motor implementation is supplied here."""
    def capabilities(self, ticket: GlobalEdgeTicket) -> Capabilities: ...
    def authorize(self, ticket: GlobalEdgeTicket, trajectory: Trajectory,
                  evidence: ObservationEvidence, confirmed_pose: Pose) -> Authorization: ...
    def execute(self, attempt_id: int, authorization: Authorization,
                trajectory: Trajectory) -> ExecutionResult: ...
    def reconcile(self, attempt_id: int) -> Pose | None: ...


class StationaryHoldProvider(Protocol):
    """Optional provider for a bounded, already-stationary observation interval.

    Live execution and cancellation semantics belong to Motion Control.
    """
    def authorize_hold(self, ticket: GlobalEdgeTicket, evidence: ObservationEvidence,
                       confirmed_pose: Pose, duration_s: float) -> bool: ...


class CostQuoteProvider(Protocol):
    """Pricing boundary implemented by the unchanged external V5 component."""
    def quote(self, trajectory: Trajectory) -> float: ...

