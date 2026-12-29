"""Fixed-frame graph updates with dependency-checked reuse of ground validations."""

from copy import copy
from dataclasses import dataclass, replace
import math
from threading import RLock
from types import MappingProxyType
from typing import Mapping

import numpy as np

from .heading_lattice import HeadingMotion, build_heading_lattice
from .heading_prm import build_heading_prm
from .heading_validation import HeadingGroundState, HeadingGroundValidator
from .prm import PrmBuildConfig, PrmMethod, _candidates, sample_walk_to_target, walk_candidate_arcs
from .overhead import OverheadWalk


def changed_cells(before, after):
    """Occupancy and elevation are the features consumed by WALK validators."""
    if before.geometry != after.geometry or before.frame_id != after.frame_id:
        raise ValueError("incremental maintenance requires a fixed ground frame")
    a, b = before.elevation_m, after.elevation_m
    return (before.occupancy != after.occupancy) | ~((a == b) | (np.isnan(a) & np.isnan(b)))


@dataclass(frozen=True)
class Validation:
    result: object
    bounds: tuple[int, int, int, int]


class AffectedWalk(OverheadWalk):
    """Reuse state/swept verdicts outside a conservative dirty-cell dependency box."""

    def __init__(self, config, geometry, dirty, previous, *, height=None, overhead_policy="off"):
        super().__init__(config, height, overhead_policy)
        self.geometry = geometry
        self.previous = previous
        self.entries = {}
        self.dirty = np.pad(dirty.astype(np.int64).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
        self.state_checks = self.motion_checks = self.reused = self.invalidated = 0

    def _bounds(self, coords):
        g = self.geometry
        scale = max(g.resolution_m, self.config.footprint_radius_m,
                    abs(g.origin_x_m), abs(g.origin_y_m), abs(g.origin_x_m + g.cols * g.resolution_m),
                    abs(g.origin_y_m + g.rows * g.resolution_m), *(abs(v) for xy in coords for v in xy))
        radius = self.config.footprint_radius_m + max(1e-9, 8 * math.ulp(scale))
        bounds = []
        for axis, origin, count in ((1, g.origin_y_m, g.rows), (0, g.origin_x_m, g.cols)):
            lo = math.floor((min(p[axis] for p in coords) - origin - radius) / g.resolution_m)
            hi = math.floor((max(p[axis] for p in coords) - origin + radius) / g.resolution_m)
            # Include cells touching either closed bound despite rounding at grid faces.
            bounds.extend((max(0, min(count, lo - 1)), max(0, min(count, hi + 2))))
        return tuple(bounds)

    def _result(self, key, coords, evaluate, motion=False):
        if key in self.entries:
            self.reused += 1
            return self.entries[key].result
        old = self.previous.get(key)
        if old is not None:
            r0, r1, c0, c1 = old.bounds
            area = self.dirty
            if area[r1, c1] - area[r0, c1] - area[r1, c0] + area[r0, c0] == 0:
                self.entries[key] = old
                self.reused += 1
                return old.result
            self.invalidated += 1
        if motion:
            self.motion_checks += 1
        else:
            self.state_checks += 1
        result = evaluate()
        self.entries[key] = Validation(result, old.bounds if old else self._bounds(coords))
        return result

    def check_state(self, world, x_m, y_m):
        fn = super().check_state
        return self._result(("state", x_m, y_m), ((x_m, y_m),), lambda: fn(world, x_m, y_m))

    def check_motion(self, world, source, target):
        # Preserve direction and feature dependencies. Native IDs do not affect WALK.
        a, b = ((n.x_m, n.y_m, n.z_m) for n in (source, target))
        fn = super().check_motion
        return self._result(("motion", a, b), (a[:2], b[:2]), lambda: fn(world, source, target), motion=True)


@dataclass(frozen=True)
class PublishedGround:
    revision: int
    states: Mapping[int, HeadingGroundState]
    edges: Mapping[int, tuple[int, int, HeadingMotion, float, float]]


@dataclass(frozen=True)
class UpdateWork:
    changed_cells: int = 0
    validated_positions: int = 0
    validated_motions: int = 0
    reused_checks: int = 0
    invalidated_checks: int = 0
    nodes_added: int = 0
    nodes_removed: int = 0
    nodes_updated: int = 0
    edges_added: int = 0
    edges_removed: int = 0
    edges_updated: int = 0
    indexed_candidates: int = 0
    topology_reconciled: bool = False
    parameter_changed: bool = False
    fallback: str | None = None


@dataclass(frozen=True)
class Update:
    snapshot: PublishedGround
    graph: object
    settings: object
    work: UpdateWork


def _changed(old, new):
    return (len(new.keys() - old.keys()), len(old.keys() - new.keys()),
            sum(old[i] != new[i] for i in old.keys() & new.keys()))


class GroundMaintainer:
    """Maintain one frozen recipe and paired sample stream.

    resolve(world, checker, previous_context) returns production settings and
    the next calibration context. Heading/position IDs in the native graph
    remain in benchmark order. Consumers use the immutable published IDs.
    """

    def __init__(self, method, seed, resolve, *, height=None, overhead_policy="off", lattice_phase=(0, 0),
                 rotation_enabled=True):
        self.method = method
        self.seed = seed
        self.resolve = resolve
        self.height, self.overhead_policy = height, overhead_policy
        self.lattice_phase = lattice_phase
        self.rotation_enabled = rotation_enabled
        self._lock = RLock()
        self._world = self._walk = self._context = None
        self._entries = self._state_ids = self._edge_ids = {}
        self._next_state = self._next_edge = 0
        self._prefix = ()
        self._candidate_index = None
        self._current = None

    def fork(self, resolve):
        """Start an independent revision stream at this immutable checkpoint."""
        with self._lock:
            branch = copy(self)
            branch._lock = RLock()
            branch.resolve = resolve
            return branch

    @property
    def snapshot(self):
        current = self._current
        return None if current is None else current.snapshot

    def update(self, world, walk, *, expected_revision=None, geometry_reset=False):
        with self._lock:
            previous = self._current
            revision = 0 if previous is None else previous.snapshot.revision
            if expected_revision is not None and expected_revision != revision:
                raise ValueError("stale expected graph revision")
            physical = replace(walk, node_stride_cells=1)
            dirty = (np.zeros(world.occupancy.shape, dtype=bool) if previous is None or geometry_reset
                     else changed_cells(self._world, world))
            air_changed = False
            if previous is not None and self.overhead_policy != "off":
                old, new = self._world.airspace, world.airspace
                air_changed = (old is None) != (new is None) or (
                    old is not None and new is not None and (
                        old.geometry != new.geometry or not np.array_equal(old.occupancy, new.occupancy)))
            changed = int(dirty.sum())
            if previous is not None and not geometry_reset and not changed and not air_changed and walk == self._walk:
                return replace(previous, work=UpdateWork())
            reset = previous is None or geometry_reset or air_changed or physical != replace(self._walk, node_stride_cells=1)
            checker = AffectedWalk(physical, world.geometry, dirty, {} if reset else self._entries,
                                   height=self.height, overhead_policy=self.overhead_policy)
            settings, context = self.resolve(world, checker, None if reset else self._context)
            validator = HeadingGroundValidator(settings.walk, walk=checker, rotation_enabled=self.rotation_enabled)
            candidate_index = None if geometry_reset else self._candidate_index
            indexed_candidates = 0

            def candidates(nodes, config):
                nonlocal candidate_index, indexed_candidates
                key = (nodes, config.walk_neighbor_radius_m, config.walk_max_candidate_neighbors,
                       config.walk_candidate_check_budget, config.walk_backfill)
                if candidate_index is None or candidate_index[0] != key:
                    arcs = tuple(walk_candidate_arcs(nodes, config))
                    candidate_index = key, arcs
                    indexed_candidates = len(arcs)
                return iter(candidate_index[1])

            prefix = () if geometry_reset else self._prefix
            if isinstance(settings, PrmBuildConfig):
                sampler = PrmMethod.HALTON if "halton" in self.method else PrmMethod.UNIFORM
                cap = settings.walk_attempts
                if cap > len(prefix):
                    g = world.geometry
                    origin = g.origin_x_m, g.origin_y_m
                    upper = origin[0] + g.cols * g.resolution_m, origin[1] + g.rows * g.resolution_m
                    seed = np.random.SeedSequence(self.seed).spawn(2)[0]
                    prefix = tuple(_candidates(sampler, cap, seed, origin, upper))
                target = settings.walk_target_positions
                sampling = sample_walk_to_target(world, settings.walk, sampler, self.seed,
                                                 target=cap if target is None else target, attempt_cap=cap,
                                                 candidates=iter(prefix), checker=checker, bridge=settings.bridge)
                graph = build_heading_prm(world, settings, sampler, sampling=sampling, validator=validator,
                                          candidate_arcs=candidates)
            else:
                # The inherited position sampler calls the dependency checker.
                checker.config = settings.walk
                if self.lattice_phase == (0, 0):
                    _, positions = checker.sample_positions(world)
                    checker.config = physical
                    graph = build_heading_lattice(world, settings.walk, headings=int(self.method[-1]),
                                                  positions=positions, validator=validator)
                else:
                    graph = build_heading_lattice(world, settings.walk, headings=int(self.method[-1]),
                                                  position_checker=checker, validator=validator,
                                                  phase_cells=self.lattice_phase)
                    checker.config = physical
            result, state_ids, edge_ids, next_state, next_edge = self._publish(graph, revision + 1)
            published, state_changes, edge_changes = result
            work = UpdateWork(changed, checker.state_checks, checker.motion_checks, checker.reused, checker.invalidated,
                              *state_changes, *edge_changes, indexed_candidates, True,
                              previous is not None and previous.settings != settings,
                              "cold_start" if previous is None else "geometry_growth" if geometry_reset else "overhead_changed" if air_changed else
                              "walk_constraints_changed" if reset else None)
            current = Update(published, graph, settings, work)
            self._world, self._walk, self._context = world, walk, context
            self._entries, self._prefix, self._candidate_index = checker.entries, prefix, candidate_index
            self._state_ids, self._edge_ids = state_ids, edge_ids
            self._next_state, self._next_edge = next_state, next_edge
            self._current = current
            return current

    def _publish(self, graph, revision):
        state_ids, native, states = {}, {}, {}
        next_state, next_edge = self._next_state, self._next_edge
        for i, state in graph.states.items():
            # The complete physical pose is the published identity. Native IDs
            # and the PRM position index are independent of revision IDs.
            published = self._state_ids.get(state)
            if published is None:
                published, next_state = next_state, next_state + 1
            state_ids[state] = native[i] = published
            states[published] = state
        edge_ids, edges = {}, {}
        for source, arcs in graph.outgoing.items():
            for edge in arcs:
                identity = native[source], native[edge.target_id], edge.motion
                published = self._edge_ids.get(identity)
                if published is None:
                    published, next_edge = next_edge, next_edge + 1
                edge_ids[identity] = published
                edges[published] = (*identity, edge.length_m, edge.turn_rad)
        before = self.snapshot
        state_changes = _changed({} if before is None else before.states, states)
        edge_changes = _changed({} if before is None else before.edges, edges)
        snapshot = PublishedGround(revision, MappingProxyType(states), MappingProxyType(edges))
        return (snapshot, state_changes, edge_changes), state_ids, edge_ids, next_state, next_edge
