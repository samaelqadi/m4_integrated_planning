"""Heading-aware ground roadmap over the production PRM sample stream."""

from dataclasses import dataclass, replace
from itertools import pairwise
import math

from .sampling_options import BridgeReport, neighbor_count
from .graph import Node, NodeMode
from .heading_lattice import HeadingEdge, HeadingMotion
from .heading_validation import HeadingGroundState, HeadingGroundValidator, shortest_turn
from .prm import PrmBuildConfig, PrmMethod, WalkMotion, sample_prm_walk, walk_neighbor_checks
from .walk_graph import WalkBuildConfig, WalkNode
from .world import WorldModel


@dataclass(frozen=True)
class HeadingPrm:
    settings: PrmBuildConfig
    positions: tuple[WalkNode, ...]
    states: dict[int, HeadingGroundState]
    outgoing: dict[int, tuple[HeadingEdge, ...]]
    walk_motions: tuple[WalkMotion, ...]
    sampling_attempts: int
    bridge: BridgeReport = BridgeReport()

    @property
    def config(self) -> WalkBuildConfig:
        return self.settings.walk

    @property
    def physical_positions(self) -> int:
        return len(self.positions)


def build_heading_prm(world: WorldModel, config: PrmBuildConfig,
                      method: PrmMethod | str, *, sampling=None, validator=None,
                      candidate_arcs=None) -> HeadingPrm:
    if sampling is None:
        sampling = sample_prm_walk(world, config, PrmMethod(method))
    if config.k_growth is not None:
        k = neighbor_count(config.walk_max_candidate_neighbors, len(sampling.nodes), config.k_growth)
        budget = config.walk_candidate_check_budget
        if config.walk_backfill and budget is not None:
            budget = math.ceil(budget / config.walk_max_candidate_neighbors * k)
        config = replace(config, walk_max_candidate_neighbors=k, walk_candidate_check_budget=budget)
    nodes = tuple(Node(p.id, p.x_m, p.y_m, float(p.z_m), NodeMode.WALK) for p in sampling.nodes)
    if validator is None:
        validator = HeadingGroundValidator(config.walk)
    states = {}
    outgoing = {}
    at_position = {p.id: {} for p in nodes}

    def register(position, pose):
        by_yaw = at_position[position.id]
        if pose.yaw_rad not in by_yaw:
            node_id = len(states)
            by_yaw[pose.yaw_rad] = node_id
            states[node_id] = pose
            outgoing[node_id] = []
        return by_yaw[pose.yaw_rad]

    def connect(source, target):
        yaw = math.atan2(target.y_m - source.y_m, target.x_m - source.x_m)
        a = HeadingGroundState(source.x_m, source.y_m, source.z_m, yaw)
        b = HeadingGroundState(target.x_m, target.y_m, target.z_m, yaw)
        if not validator.check_forward(world, a, b):
            return False
        source_id, target_id = register(source, a), register(target, b)
        distance = math.dist((a.x_m, a.y_m, a.z_m), (b.x_m, b.y_m, b.z_m))
        outgoing[source_id].append(HeadingEdge(target_id, HeadingMotion.FORWARD, distance, 0.0))
        return True

    arcs = candidate_arcs(nodes, config) if candidate_arcs is not None else None
    motions = tuple(walk_neighbor_checks(nodes, config, connect, arcs=arcs))
    for position in nodes:
        by_yaw = at_position[position.id]
        if not by_yaw:
            register(position, HeadingGroundState(position.x_m, position.y_m, position.z_m, 0.0))
        yaws = sorted(by_yaw)
        # Neighboring headings suffice. A gap of at least pi already has a
        # shortest traversal along the other side, including the two-yaw case.
        pairs = list(pairwise(yaws))
        if len(yaws) > 2:
            pairs.append((yaws[-1], yaws[0]))
        for lo, hi in pairs:
            gap = hi - lo if hi > lo else math.fsum((hi, -lo, math.tau))
            if len(yaws) > 2 and gap >= math.pi:
                continue
            a, b = by_yaw[lo], by_yaw[hi]
            for source, target in ((a, b), (b, a)):
                u, v = states[source], states[target]
                if validator.check_rotation(world, u, v, allow_sub_tolerance=True):
                    turn = shortest_turn(u.yaw_rad, v.yaw_rad)
                    outgoing[source].append(HeadingEdge(target, HeadingMotion.ROTATE, 0.0, turn))

    return HeadingPrm(config, sampling.nodes, states,
                      {key: tuple(edges) for key, edges in outgoing.items()}, motions, len(sampling.samples), sampling.bridge)
