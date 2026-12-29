"""Replaceable synthetic motion-model fixtures for candidate rollouts.

The model is a simulation input to candidate generation. It does not authorize,
price, or certify an action. The default fixture is a no-drag point-mass model:
planar, forward-only WALK and 3D FLY, both bounded by the supplied capability
snapshot. Localization currently has no velocity field, so every rollout starts
from an explicit zero-velocity assumption.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Protocol, Sequence

from .contracts import Capabilities, GlobalEdgeTicket, Mode, Pose


@dataclass(frozen=True, slots=True)
class MotionControlInput:
    """Synthetic model control. WALK uses acceleration_mps2[0] in body-forward."""
    acceleration_mps2: tuple[float, float, float]
    yaw_rate_radps: float = 0.0

    def __post_init__(self) -> None:
        if len(self.acceleration_mps2) != 3 or not all(
                math.isfinite(x) for x in (*self.acceleration_mps2,
                                           self.yaw_rate_radps)):
            raise ValueError("motion-model control must be finite and 3D")


@dataclass(frozen=True, slots=True)
class KinematicLimits:
    max_speed_mps: float
    max_acceleration_mps2: float
    max_yaw_rate_radps: float


@dataclass(frozen=True, slots=True)
class MotionPrediction:
    """Ticket-bound simulated poses and their model sample times."""
    parent_ticket: GlobalEdgeTicket
    poses: tuple[Pose, ...]
    sample_times_s: tuple[float, ...]
    model_name: str
    variant: str

    def __post_init__(self) -> None:
        if len(self.poses) < 2 or len(self.poses) != len(self.sample_times_s):
            raise ValueError("motion prediction needs matching pose/time samples")
        if self.poses[0] != self.parent_ticket.source:
            raise ValueError("motion prediction must start at the original ticket source")
        if self.sample_times_s[0] != 0 or any(
                not math.isfinite(t) for t in self.sample_times_s):
            raise ValueError("invalid model sample times")
        if any(b <= a for a, b in zip(self.sample_times_s, self.sample_times_s[1:])):
            raise ValueError("model sample times must increase")


class MotionModelProvider(Protocol):
    """Replaceable simulation model; Motion Control remains authoritative."""
    def limits(self, mode: Mode, capabilities: Capabilities,
               variant: str = "nominal") -> KinematicLimits: ...

    def rollout(self, ticket: GlobalEdgeTicket, capabilities: Capabilities,
                controls: Sequence[MotionControlInput], *, dt_s: float,
                variant: str = "nominal") -> MotionPrediction: ...


@dataclass(frozen=True, slots=True)
class _Profile:
    speed_scale: float = 1.0
    acceleration_scale: float = 1.0
    response_lag_steps: int = 0


class SyntheticKinematicMotionModel:
    """Capability-bounded no-drag point-mass rollout fixture.

    WALK is planar and forward-only, with a commanded yaw rate. FLY is a 3D
    point mass. The nominal synthetic response uses 80% of the supplied speed
    limit and 40% of the supplied acceleration limit; sensitivity cases scale
    those responses by +/-25% and clamp to the supplied capability. Keeping
    acceleration response at or below 40% nominal ensures the +25% case still
    fits the Motion Control per-segment acceleration bound when each rollout
    starts from the documented zero velocity. The lag case delays a new command
    by one simulated sample. These are fixture assumptions, not calibrated
    robot dynamics.
    """

    MODEL_NAME = "synthetic_no_drag_point_mass"
    PROFILES = {
        "nominal": _Profile(),
        "speed_minus_25_percent": _Profile(speed_scale=.75),
        "speed_plus_25_percent": _Profile(speed_scale=1.25),
        "acceleration_minus_25_percent": _Profile(acceleration_scale=.75),
        "acceleration_plus_25_percent": _Profile(acceleration_scale=1.25),
        "one_step_response_lag": _Profile(response_lag_steps=1),
    }

    def __init__(self, *, nominal_speed_utilization: float = .80,
                 nominal_acceleration_utilization: float = .40):
        if (not math.isfinite(nominal_speed_utilization) or
                not 0 < nominal_speed_utilization <= 1 or
                not math.isfinite(nominal_acceleration_utilization) or
                not 0 < nominal_acceleration_utilization <= .40):
            raise ValueError("model utilization must be positive; acceleration must be <= 0.40")
        self.nominal_speed_utilization = nominal_speed_utilization
        self.nominal_acceleration_utilization = nominal_acceleration_utilization
        self.counters: dict[str, int] = {}

    def limits(self, mode: Mode, capabilities: Capabilities,
               variant: str = "nominal") -> KinematicLimits:
        self.counters["limit_queries"] = self.counters.get("limit_queries", 0)+1
        if variant not in self.PROFILES:
            self.counters["invalid_variant_rejects"] = self.counters.get(
                "invalid_variant_rejects",0)+1
            raise ValueError(f"unknown synthetic motion-model variant: {variant}")
        speed = capabilities.speed(mode)
        acceleration = capabilities.acceleration(mode)
        yaw_rate = capabilities.yaw_rate(mode)
        if speed is None or acceleration is None or yaw_rate is None:
            raise ValueError("capability snapshot omits model kinematics")
        profile = self.PROFILES[variant]
        return KinematicLimits(
            min(speed, speed*self.nominal_speed_utilization*profile.speed_scale),
            min(acceleration, acceleration*self.nominal_acceleration_utilization*
                profile.acceleration_scale),
            yaw_rate,
        )

    def rollout(self, ticket: GlobalEdgeTicket, capabilities: Capabilities,
                controls: Sequence[MotionControlInput], *, dt_s: float,
                variant: str = "nominal") -> MotionPrediction:
        self.counters["rollout_calls"] = self.counters.get("rollout_calls",0)+1
        self.counters["requested_control_steps"] = self.counters.get(
            "requested_control_steps",0)+len(controls)
        if not controls:
            self.counters["invalid_rollout_rejects"] = self.counters.get(
                "invalid_rollout_rejects",0)+1
            raise ValueError("motion-model rollout needs at least one control")
        if not math.isfinite(dt_s) or dt_s <= 0:
            raise ValueError("motion-model timestep must be positive and finite")
        if ticket.source.mode not in capabilities.modes:
            raise ValueError("ticket mode is absent from supplied capabilities")
        mode = ticket.source.mode
        limits = self.limits(mode, capabilities, variant)
        profile = self.PROFILES[variant]
        pose = ticket.source
        velocity = (0.0, 0.0, 0.0)  # Localization contract has no velocity input.
        walk_speed = 0.0
        pending = MotionControlInput((0.0, 0.0, 0.0), 0.0)
        poses = [pose]
        times = [0.0]

        for index, requested in enumerate(controls, 1):
            self.counters["simulated_control_steps"] = self.counters.get(
                "simulated_control_steps",0)+1
            applied = pending if profile.response_lag_steps else requested
            pending = requested if profile.response_lag_steps else pending
            yaw_rate = max(-limits.max_yaw_rate_radps,
                           min(limits.max_yaw_rate_radps, applied.yaw_rate_radps))
            if mode is Mode.WALK:
                if abs(applied.acceleration_mps2[1]) > 1e-12 or abs(
                        applied.acceleration_mps2[2]) > 1e-12:
                    raise ValueError("synthetic WALK model accepts planar body-forward acceleration only")
                longitudinal = max(-limits.max_acceleration_mps2,
                                   min(limits.max_acceleration_mps2,
                                       applied.acceleration_mps2[0]))
                next_speed = walk_speed + longitudinal*dt_s
                if not capabilities.can_reverse:
                    next_speed = max(0.0, next_speed)
                next_speed = max(-limits.max_speed_mps,
                                 min(limits.max_speed_mps, next_speed))
                next_yaw = math.remainder(pose.yaw_rad+yaw_rate*dt_s, math.tau)
                mid_yaw = math.remainder(pose.yaw_rad+.5*yaw_rate*dt_s, math.tau)
                distance = .5*(walk_speed+next_speed)*dt_s
                xyz = (pose.x_m+distance*math.cos(mid_yaw),
                       pose.y_m+distance*math.sin(mid_yaw), pose.z_m)
                velocity = (next_speed*math.cos(next_yaw),
                            next_speed*math.sin(next_yaw), 0.0)
                walk_speed = next_speed
            else:
                acceleration = applied.acceleration_mps2
                magnitude = math.sqrt(sum(v*v for v in acceleration))
                if magnitude > limits.max_acceleration_mps2 and magnitude > 0:
                    scale = limits.max_acceleration_mps2/magnitude
                    acceleration = tuple(v*scale for v in acceleration)
                new_velocity = tuple(velocity[j]+acceleration[j]*dt_s
                                     for j in range(3))
                speed = math.sqrt(sum(v*v for v in new_velocity))
                if speed > limits.max_speed_mps and speed > 0:
                    scale = limits.max_speed_mps/speed
                    new_velocity = tuple(v*scale for v in new_velocity)
                xyz = tuple(pose.xyz()[j]+.5*(velocity[j]+new_velocity[j])*dt_s
                            for j in range(3))
                velocity = new_velocity
                next_yaw = math.remainder(pose.yaw_rad+yaw_rate*dt_s, math.tau)
                walk_speed = 0.0
            pose = Pose(*xyz, next_yaw, mode)
            poses.append(pose)
            times.append(index*dt_s)

        self.counters["emitted_pose_samples"] = self.counters.get(
            "emitted_pose_samples",0)+len(poses)
        return MotionPrediction(ticket, tuple(poses), tuple(times),
                                self.MODEL_NAME, variant)


