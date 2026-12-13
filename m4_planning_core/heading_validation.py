"""Heading-aware WALK primitives with a provisional circular simulation footprint."""

from dataclasses import dataclass
import math

from .graph import NodeMode
from .walk_graph import DeterministicWalkBuilder, WalkBuildConfig, WalkNode
from .world import WorldModel


ANGLE_TOLERANCE_RAD = 1e-9
HEIGHT_TOLERANCE_M = 1e-9


def _wrap_yaw(yaw_rad: float) -> float:
    """Represent an angle in [-pi, pi)."""
    angle = math.remainder(yaw_rad, math.tau)
    return -math.pi if angle == math.pi else angle


def shortest_turn(source_yaw: float, target_yaw: float) -> float:
    """Preserve the signed difference even for distinct headings near the wrap."""
    delta = target_yaw - source_yaw
    if abs(delta) > math.pi:
        return math.fsum((target_yaw, -source_yaw, -math.copysign(math.tau, delta)))
    return delta


@dataclass(frozen=True)
class HeadingGroundState:
    """Metric position, heading from +X toward +Y, and WALK locomotion mode."""

    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float
    mode: NodeMode = NodeMode.WALK

    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in (self.x_m, self.y_m, self.z_m, self.yaw_rad)):
            raise ValueError("ground position and yaw must be finite")
        if self.mode is not NodeMode.WALK:
            raise ValueError("heading-aware ground states require WALK mode")
        object.__setattr__(self, "yaw_rad", _wrap_yaw(self.yaw_rad))


class HeadingGroundValidator:
    """Validate forward and in-place rotation primitives on the existing WALK map."""

    def __init__(self, config: WalkBuildConfig, *, walk=None, rotation_enabled=True) -> None:
        self.rotation_enabled = rotation_enabled
        self._walk = DeterministicWalkBuilder(config) if walk is None else walk

    def check_state(self, world: WorldModel, state: HeadingGroundState) -> bool:
        """Check footprint support, clearance, and agreement with the map height."""
        if (state.mode is not NodeMode.WALK
                or not all(math.isfinite(v) for v in (state.x_m, state.y_m, state.z_m, state.yaw_rad))):
            return False
        check = self._walk.check_state(world, state.x_m, state.y_m)
        return check.valid and math.isclose(state.z_m, check.ground_z_m,
                                            abs_tol=HEIGHT_TOLERANCE_M, rel_tol=0)

    def check_forward(self, world: WorldModel, source: HeadingGroundState,
                      target: HeadingGroundState) -> bool:
        """Check a nonzero straight translation along the unchanged heading."""
        dx, dy = target.x_m - source.x_m, target.y_m - source.y_m
        if not math.isfinite(math.hypot(dx, dy)) or (dx == 0 and dy == 0):
            return False
        if not (math.isfinite(source.yaw_rad) and math.isfinite(target.yaw_rad)):
            return False
        if (abs(_wrap_yaw(target.yaw_rad - source.yaw_rad)) > ANGLE_TOLERANCE_RAD
                or abs(_wrap_yaw(math.atan2(dy, dx) - source.yaw_rad)) > ANGLE_TOLERANCE_RAD):
            return False
        if not self.check_state(world, source) or not self.check_state(world, target):
            return False
        nodes = []
        for state in (source, target):
            row, col = world.geometry.xy_to_cell(state.x_m, state.y_m)
            nodes.append(WalkNode(len(nodes), row, col, state.x_m, state.y_m, state.z_m))
        return self._walk.check_motion(world, *nodes)

    def check_rotation(self, world: WorldModel, source: HeadingGroundState,
                       target: HeadingGroundState, *, allow_sub_tolerance: bool = False) -> bool:
        """Check a nonzero shortest turn at a fixed position under the disk model."""
        if not self.rotation_enabled:
            return False
        if (source.x_m, source.y_m, source.z_m) != (target.x_m, target.y_m, target.z_m):
            return False
        if (target.mode is not NodeMode.WALK or not math.isfinite(target.yaw_rad)
                or not self.check_state(world, source)):
            return False
        # A fixed-centre disk occupies exactly the same area for the entire turn.
        if allow_sub_tolerance:
            return shortest_turn(source.yaw_rad, target.yaw_rad) != 0
        return abs(_wrap_yaw(target.yaw_rad - source.yaw_rad)) > ANGLE_TOLERANCE_RAD
