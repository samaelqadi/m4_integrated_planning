"""Robot geometry loaded independently of map and sampling settings."""

from dataclasses import dataclass
import math

import yaml

from .multimodal import MultimodalBuildConfig, _positive_float
from .transition_validation import TransitionLimits
from .walk_graph import WalkBuildConfig


@dataclass(frozen=True)
class RobotGeometry:
    rolling_length_m: float
    rolling_width_m: float
    rolling_height_m: float
    safety_margin_m: float
    # Explicit legacy overrides select a sphere.
    flight_clearance_m: float | None = None
    flight_length_m: float | None = None
    flight_width_m: float | None = None
    flight_height_m: float | None = None
    flight_margin_m: float | None = None
    flight_shape: str = "sphere"
    flight_tilt_allowance_m: float | None = None

    def __post_init__(self):
        for name in ("rolling_length_m", "rolling_width_m", "rolling_height_m", "safety_margin_m"):
            _positive_float(name, getattr(self, name))
        if self.flight_clearance_m is not None:
            _positive_float("flight_clearance_m", self.flight_clearance_m)
        _positive_float("derived footprint radius", self.footprint_radius_m)
        if self.flight_shape not in ("sphere", "cylinder"):
            raise ValueError("flight_shape must be sphere or cylinder")
        cad = ("flight_length_m", "flight_width_m", "flight_height_m", "flight_margin_m")
        if any(getattr(self, name) is not None for name in cad):
            for name in cad:
                _positive_float(name, getattr(self, name))
        if self.flight_tilt_allowance_m is not None:
            tilt = self.flight_tilt_allowance_m
            if isinstance(tilt, bool) or not isinstance(tilt, (int, float)) or not math.isfinite(tilt) or tilt < 0:
                raise ValueError("flight_tilt_allowance_m must be finite and nonnegative")
        if self.flight_shape == "cylinder" and (self.flight_length_m is None
                or self.flight_tilt_allowance_m is None or self.flight_clearance_m is not None):
            raise ValueError("cylinder requires complete CAD dimensions and an explicit tilt allowance")

    @property
    def flight_radius_m(self):
        if self.flight_clearance_m is not None or self.flight_length_m is None:
            return self.flight_clearance_m
        height = self.flight_height_m if self.flight_shape == "sphere" else 0.
        return math.hypot(self.flight_length_m, self.flight_width_m, height) / 2 + self.flight_margin_m

    @property
    def flight_half_height_m(self):
        if self.flight_shape == "cylinder":
            return self.flight_height_m / 2 + self.flight_margin_m + self.flight_tilt_allowance_m
        return None

    def transition_limits(self, *, max_support_variation_m, max_step_height_m, max_slope_rad,
                          staging_height_m, lift_gap_m):
        radius = self.flight_radius_m
        if radius is None:
            raise ValueError("flight geometry is required for transition limits")
        half_height = self.flight_half_height_m
        contact_radius = max(radius, self.footprint_radius_m)
        contact_height = max(2 * (half_height or radius), self.rolling_height_m + self.safety_margin_m)
        return TransitionLimits(
            support_radius_m=contact_radius, max_support_variation_m=max_support_variation_m,
            max_step_height_m=max_step_height_m, max_slope_rad=max_slope_rad, min_staging_height_m=staging_height_m,
            clearance_m=radius, contact_radius_m=contact_radius,
            contact_body_height_m=contact_height, lift_gap_m=lift_gap_m,
            flight_half_height_m=half_height,
        )

    @property
    def footprint_radius_m(self):
        return math.hypot(self.rolling_length_m, self.rolling_width_m) / 2 + self.safety_margin_m


def load_robot_geometry(path):
    with open(path, encoding="utf-8") as stream:
        raw = yaml.safe_load(stream)
    if not isinstance(raw, dict):
        raise ValueError("robot geometry must be a mapping")
    try:
        return RobotGeometry(**raw)
    except TypeError as exc:
        raise ValueError(f"invalid robot geometry settings: {exc}") from exc


def build_robot_config(robot: RobotGeometry, *, max_support_variation_m: float,
                       max_step_height_m: float, node_stride_cells=1,
                       fly_spacing_m=.75, fly_neighbor_radius_m=1.1,
                       staging_height_m=.625, takeoff=None, land=None,
                       overhead_policy="off", flight_enabled=True, transition_max_slope_rad=0., lift_gap_m=.02) -> MultimodalBuildConfig:
    """Adapt measured rolling geometry and caller-supplied terrain/transition limits."""
    _positive_float("staging_height_m", staging_height_m)
    clearance = robot.flight_radius_m if flight_enabled else None
    if robot.flight_clearance_m is None and clearance is not None:
        derived = robot.transition_limits(
            max_support_variation_m=max_support_variation_m,
            max_step_height_m=max_step_height_m, max_slope_rad=transition_max_slope_rad,
            staging_height_m=staging_height_m, lift_gap_m=lift_gap_m,
        )
        takeoff = derived if takeoff is None else takeoff
        land = derived if land is None else land
    if clearance is None and (takeoff is not None or land is not None):
        raise ValueError("takeoff and land require a configured flight_clearance_m")
    if clearance is not None:
        for name, limits in (("takeoff", takeoff), ("land", land)):
            if limits is None:
                raise ValueError(f"{name} limits are required with flight_clearance_m")
            if limits.flight_half_height_m != robot.flight_half_height_m:
                raise ValueError(f"{name} must use the configured flight shape")
            if limits.contact_body_height_m < robot.rolling_height_m:
                raise ValueError(f"{name}.contact_body_height_m must cover rolling_height_m")
        for name, limits in (("takeoff", takeoff), ("land", land)):
            if staging_height_m < limits.min_staging_height_m:
                raise ValueError(f"staging_height_m must be >= {name}.min_staging_height_m "
                                 f"({limits.min_staging_height_m:g} m)")
    return MultimodalBuildConfig(
        WalkBuildConfig(robot.footprint_radius_m, max_support_variation_m,
                        max_step_height_m, node_stride_cells),
        fly_spacing_m, fly_neighbor_radius_m, clearance, staging_height_m, takeoff, land,
        rolling_height_m=robot.rolling_height_m, overhead_policy=overhead_policy,
    )
