"""A directed heading-aware WALK state lattice over the legacy cell centres."""

from dataclasses import dataclass, replace
from enum import StrEnum
import math
from typing import Protocol

from .heading_validation import ANGLE_TOLERANCE_RAD, HeadingGroundState, HeadingGroundValidator
from .walk_graph import DeterministicWalkBuilder, WalkBuildConfig
from .world import WorldModel


# Rows increase +Y, columns increase +X. The order matches counterclockwise yaw.
OFFSETS_8 = ((0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1))


class HeadingMotion(StrEnum):
    FORWARD = "FORWARD"
    ROTATE = "ROTATE"


@dataclass(frozen=True)
class HeadingEdge:
    target_id: int
    motion: HeadingMotion
    length_m: float
    turn_rad: float


@dataclass(frozen=True)
class HeadingLattice:
    config: WalkBuildConfig
    headings: int
    physical_positions: int
    states: dict[int, HeadingGroundState]
    outgoing: dict[int, tuple[HeadingEdge, ...]]
    forward_candidate_checks: int = 0
    phase_cells: tuple[int, int] = (0, 0)


def build_heading_lattice(world: WorldModel, config: WalkBuildConfig, *, headings: int = 4,
                          positions=None, validator=None, phase_cells=(0, 0), position_checker=None) -> HeadingLattice:
    """Lift each valid position into H yaw bins and validate explicit directed actions."""
    if type(headings) is not int or headings not in (4, 8):
        raise ValueError("headings must be 4 or 8")
    stride = config.node_stride_cells
    if len(phase_cells) != 2 or any(type(p) is not int or not 0 <= p < stride for p in phase_cells):
        raise ValueError("row and column phases must lie within the lattice stride")
    if positions is None:
        checker = position_checker if position_checker is not None else DeterministicWalkBuilder(config)
        if phase_cells == (0, 0):
            _, positions = checker.sample_positions(world)
        else:
            from .walk_graph import WalkNode

            grid = world.geometry
            positions = []
            for row in range(phase_cells[0], grid.rows, stride):
                for col in range(phase_cells[1], grid.cols, stride):
                    x, y = grid.cell_to_xy(row, col)
                    state = checker.check_state(world, x, y)
                    if state.valid:
                        positions.append(WalkNode(row * grid.cols + col, row, col, x, y, state.ground_z_m))
    by_cell = {(p.row, p.col): p for p in positions}
    step_angle = math.tau / headings
    offsets = OFFSETS_8[::8 // headings]
    states = {p.id * headings + h: HeadingGroundState(p.x_m, p.y_m, p.z_m, h * step_angle)
              for p in positions for h in range(headings)}
    outgoing = {}
    forward_candidate_checks = 0
    if validator is None:
        validator = HeadingGroundValidator(config)
    for p in positions:
        base = p.id * headings
        for h, (dr, dc) in enumerate(offsets):
            source = states[base + h]
            arcs = []
            for direction in (-1, 1):
                target_id = base + (h + direction) % headings
                if validator.check_rotation(world, source, states[target_id]):
                    arcs.append(HeadingEdge(target_id, HeadingMotion.ROTATE, 0.0, direction * step_angle))

            row, col = p.row + dr * stride, p.col + dc * stride
            target = by_cell.get((row, col))
            # Preserve the original lattice's conservative diagonal corner rule.
            corner_clear = not (dr and dc) or ((p.row, col) in by_cell and (row, p.col) in by_cell)
            if target is not None and corner_clear:
                target_id = target.id * headings + h
                forward_candidate_checks += 1
                if validator.check_forward(world, source, states[target_id]):
                    length = math.dist((p.x_m, p.y_m, p.z_m), (target.x_m, target.y_m, target.z_m))
                    arcs.append(HeadingEdge(target_id, HeadingMotion.FORWARD, length, 0.0))
            outgoing[base + h] = tuple(arcs)
    return HeadingLattice(config, headings, len(positions), states, outgoing, forward_candidate_checks, phase_cells)


@dataclass(frozen=True)
class HeadingAttachmentStep:
    source: HeadingGroundState
    target: HeadingGroundState
    motion: HeadingMotion


@dataclass(frozen=True)
class HeadingAttachment:
    """A single primitive, a compound link in travel order, or an empty pose alias."""

    node_id: int
    motion: HeadingMotion | None
    steps: tuple[HeadingAttachmentStep, ...] = ()

    def directed_steps(self, source: HeadingGroundState, target: HeadingGroundState
                       ) -> tuple[HeadingAttachmentStep, ...]:
        if self.motion is not None:
            return (HeadingAttachmentStep(source, target, self.motion),)
        return self.steps


def _xyz(state: HeadingGroundState) -> tuple[float, float, float]:
    return state.x_m, state.y_m, state.z_m


def connect_heading_poses(world: WorldModel, validator: HeadingGroundValidator,
                          source: HeadingGroundState, target: HeadingGroundState, *,
                          max_distance_m: float) -> tuple[HeadingAttachmentStep, ...] | None:
    """Build a directed connection, with an empty tuple for an alias and None for failure."""
    if not math.isfinite(max_distance_m) or max_distance_m < 0:
        raise ValueError("attachment distance must be finite and nonnegative")
    if not all(math.isfinite(v) for state in (source, target) for v in (*_xyz(state), state.yaw_rad)):
        return None
    distance = math.dist(_xyz(source), _xyz(target))
    if distance > max_distance_m:
        return None

    if distance == 0:
        angle = abs(math.remainder(target.yaw_rad - source.yaw_rad, math.tau))
        if angle <= ANGLE_TOLERANCE_RAD:
            return () if source.mode is target.mode and validator.check_state(world, source) else None
        if validator.check_rotation(world, source, target):
            return (HeadingAttachmentStep(source, target, HeadingMotion.ROTATE),)
        return None

    dx, dy = target.x_m - source.x_m, target.y_m - source.y_m
    if dx == dy == 0:
        return None
    heading = math.atan2(dy, dx)
    start_turn = abs(math.remainder(heading - source.yaw_rad, math.tau))
    end_turn = abs(math.remainder(heading - target.yaw_rad, math.tau))
    if start_turn <= ANGLE_TOLERANCE_RAD and validator.check_forward(world, source, target):
        return (HeadingAttachmentStep(source, target, HeadingMotion.FORWARD),)

    departure = replace(source, yaw_rad=heading) if start_turn > ANGLE_TOLERANCE_RAD else source
    arrival = replace(target, yaw_rad=heading) if end_turn > ANGLE_TOLERANCE_RAD else target
    if not validator.check_forward(world, departure, arrival):
        return None
    steps = []
    # The disk model permits a shortest turn in place. Lattice bin width only governs lattice edges.
    if source != departure:
        if not validator.check_rotation(world, source, departure):
            return None
        steps.append(HeadingAttachmentStep(source, departure, HeadingMotion.ROTATE))
    steps.append(HeadingAttachmentStep(departure, arrival, HeadingMotion.FORWARD))
    if arrival != target:
        if not validator.check_rotation(world, arrival, target):
            return None
        steps.append(HeadingAttachmentStep(arrival, target, HeadingMotion.ROTATE))
    return tuple(steps)


class HeadingAttachmentGraph(Protocol):
    @property
    def config(self) -> WalkBuildConfig: ...

    @property
    def states(self) -> dict[int, HeadingGroundState]: ...


def heading_attachments(world: WorldModel, lattice: HeadingAttachmentGraph, endpoint: HeadingGroundState, *,
                        outgoing: bool, max_distance_m: float,
                        validator: HeadingGroundValidator | None = None) -> tuple[HeadingAttachment, ...]:
    """Find validated start-to-grid or grid-to-goal connections without snapping."""
    if not math.isfinite(max_distance_m) or max_distance_m < 0:
        raise ValueError("attachment distance must be finite and nonnegative")
    if validator is None:
        validator = HeadingGroundValidator(lattice.config)
    if not validator.check_state(world, endpoint):
        return ()

    links = []
    for node_id, state in lattice.states.items():
        source, target = (endpoint, state) if outgoing else (state, endpoint)
        steps = connect_heading_poses(world, validator, source, target, max_distance_m=max_distance_m)
        if steps is None:
            continue
        if not steps:
            return (HeadingAttachment(node_id, None),)
        if len(steps) == 1:
            links.append(HeadingAttachment(node_id, steps[0].motion))
        else:
            links.append(HeadingAttachment(node_id, None, steps))
    return tuple(links)
