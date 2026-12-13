"""Compare WALK builder output with the independent analytic room geometry."""

from dataclasses import dataclass
import math

from .analytic_geometry import Point, check_point, check_segment
from .test_rooms import GroundRoom
from .walk_graph import DeterministicWalkBuilder, WalkGraph, WalkNode


@dataclass(frozen=True)
class Finding:
    kind: str
    node_ids: tuple[int, ...]
    points_m: tuple[Point, ...]
    rule: str
    region: str | None = None
    edge_index: int | None = None
    distance_m: float | None = None


@dataclass(frozen=True)
class WalkAudit:
    candidates: int
    nodes: int
    edges: int
    comparable_edge_candidates: int | None
    false_accepts: tuple[Finding, ...]
    false_rejects: tuple[Finding, ...] | None
    metric_mismatches: tuple[Finding, ...]

    @property
    def passed(self) -> bool:
        return not self.false_accepts and not self.metric_mismatches


def _xyz(node: WalkNode) -> Point:
    return node.x_m, node.y_m, node.z_m


def audit_walk(room: GroundRoom) -> tuple[WalkGraph, WalkAudit]:
    """Screen every emitted record and compare rejects on flat fixtures."""
    graph = DeterministicWalkBuilder(room.settings).build(room.to_world())
    nodes = {node.id: node for node in graph.nodes}
    by_cell = {(node.row, node.col): node for node in graph.nodes}
    radius = room.clearance_m
    false_accepts = []
    false_rejects = []
    metric_mismatches = []

    for node in graph.nodes:
        result = check_point(room.space, _xyz(node)[:2], radius)
        if not result.valid:
            false_accepts.append(Finding("node", (node.id,), (_xyz(node),),
                                         result.reason, result.region, distance_m=result.distance_m))

    for index, edge in enumerate(graph.edges):
        source, target = nodes[edge.source_id], nodes[edge.target_id]
        start, end = _xyz(source), _xyz(target)
        result = check_segment(room.space, start[:2], end[:2], radius)
        ids = source.id, target.id
        if not result.valid:
            false_accepts.append(Finding("edge", ids, (start, end),
                                         result.reason, result.region, index, result.distance_m))
        for feature, expected in (("length_m", math.dist(start, end)),
                                  ("horizontal_length_m", math.dist(start[:2], end[:2]))):
            if not math.isclose(getattr(edge, feature), expected, rel_tol=1e-12, abs_tol=1e-12):
                metric_mismatches.append(Finding("edge", ids, (start, end), feature,
                                                 edge_index=index))

    compared = None
    if room.surface.flat:
        for candidate in graph.candidates:
            node_id = candidate.row * graph.geometry.cols + candidate.col
            point = candidate.x_m, candidate.y_m
            if node_id not in nodes and check_point(room.space, point, radius).valid:
                false_rejects.append(Finding("node", (node_id,), (point,),
                                             candidate.check.reason or "node not emitted"))

        # Restrict rejected edges to the legacy lattice's actual candidate policy.
        # Check all emitted edges above, even if they fall outside this policy.
        emitted = {(edge.source_id, edge.target_id) for edge in graph.edges}
        stride = room.settings.node_stride_cells
        offsets = ((0, stride), (stride, 0), (stride, stride), (stride, -stride))
        compared = 0
        for source in graph.nodes:
            for dr, dc in offsets:
                target = by_cell.get((source.row + dr, source.col + dc))
                if target is None:
                    continue
                if dr and dc and ((source.row + dr, source.col) not in by_cell
                                  or (source.row, source.col + dc) not in by_cell):
                    continue
                compared += 1
                ids = source.id, target.id
                start, end = _xyz(source), _xyz(target)
                if (ids not in emitted
                        and check_segment(room.space, start[:2], end[:2], radius).valid):
                    false_rejects.append(Finding("edge", ids, (start, end), "edge not emitted"))

    return graph, WalkAudit(
        candidates=len(graph.candidates), nodes=len(nodes), edges=len(graph.edges),
        comparable_edge_candidates=compared, false_accepts=tuple(false_accepts),
        false_rejects=tuple(false_rejects) if room.surface.flat else None,
        metric_mismatches=tuple(metric_mismatches),
    )
