"""Independent truth/observation audit for the parameterized Mission 1 fixtures."""

from dataclasses import replace
from functools import lru_cache
from itertools import combinations
import math

from .analytic_geometry import AnalyticSpace, Box, check_segment, segment_box_distance
from .graph import MovementType, NodeMode, validate_graph
from .mission1_environments import GROUND_RESOLUTION
from .test_rooms import AirRoom, GroundRoom
from .transition_fixtures import TransitionCase, analytic_transition_reason


def _lerp(a, b, t):
    return tuple(x + (y - x) * t for x, y in zip(a, b))


def _contact_interval(a, b, box, radius):
    # The disk/box contact set is convex. Prefix/suffix intersection tests are
    # monotone, and the segment-to-box oracle is independent of the WALK builder.
    radius += 1e-9
    if a == b:
        return (0.0, 1.0) if segment_box_distance(a, b, box) <= radius else None
    if segment_box_distance(a, b, box) > radius:
        return None
    ends = []
    for u, v in ((a, b), (b, a)):
        lo, hi = 0.0, 1.0
        for _ in range(35):
            mid = (lo + hi) / 2
            if segment_box_distance(u, _lerp(u, v, mid), box) <= radius:
                hi = mid
            else:
                lo = mid
        ends.append(lo)
    return ends[0], 1 - ends[1]


@lru_cache(maxsize=128)
def _terrain_rectangles(bounds, relief, resolution=GROUND_RESOLUTION):
    xs, ys = [{bounds.lower[i], bounds.upper[i]} for i in range(2)]
    if relief.slope_x:
        xs.update(bounds.lower[0] + i * resolution
                  for i in range(1, round(bounds.size[0] / resolution)))
    for box, _ in relief.patches:
        xs.update((box.lower[0], box.upper[0]))
        ys.update((box.lower[1], box.upper[1]))
    xs, ys = sorted(xs), sorted(ys)
    return tuple((Box((x1, y1), (x2, y2)), relief.height((x1+x2)/2, (y1+y2)/2))
                 for x1, x2 in zip(xs, xs[1:]) for y1, y2 in zip(ys, ys[1:]))


def ground_height(environment, xy):
    resolution = getattr(environment, "resolution_m", GROUND_RESOLUTION)
    origin = environment.ground_truth.bounds.lower
    centres = tuple(o + (math.floor((v - o) / resolution) + .5) * resolution for v, o in zip(xy, origin))
    return environment.relief.height(*centres)


def _terrain_reason(environment, a, b):
    if any(not math.isclose(p[2], ground_height(environment, p[:2]), rel_tol=0, abs_tol=1e-9)
           for p in (a, b)):
        return "ground_height"
    if not (environment.relief.slope_x or environment.relief.patches):
        return None
    cfg = environment.config.walk
    resolution = getattr(environment, "resolution_m", GROUND_RESOLUTION)
    regions = _terrain_rectangles(environment.ground_truth.bounds, environment.relief, resolution)
    active = [(interval, height) for box, height in regions
              if (interval := _contact_interval(a[:2], b[:2], box, cfg.footprint_radius_m)) is not None]
    for ((lo, hi), z), ((other_lo, other_hi), other_z) in combinations(active, 2):
        if abs(z-other_z) > cfg.max_support_variation_m + 1e-12 and max(lo, other_lo) <= min(hi, other_hi):
            return "uneven_support"
    # Enumerate represented grid faces and evaluate the terrain between them.
    cuts = {0.0, 1.0}
    for axis, origin in enumerate(environment.ground_truth.bounds.lower):
        delta = b[axis] - a[axis]
        if delta == 0:
            continue
        count = round(environment.ground_truth.bounds.size[axis] / resolution)
        for i in range(1, count):
            t = (origin+i*resolution-a[axis]) / delta
            if 0 < t < 1:
                cuts.add(t)
    cuts = sorted(cuts)
    heights = [a[2], *(ground_height(environment, _lerp(a[:2], b[:2], (lo+hi)/2))
                       for lo, hi in zip(cuts, cuts[1:])), b[2]]
    return ("step_limit" if any(abs(z-other) > cfg.max_step_height_m + 1e-12
                                for z, other in zip(heights, heights[1:])) else None)


@lru_cache(maxsize=128)
def _reference_rooms(environment, observed):
    ground = environment.ground_truth
    air = environment.air_truth
    if observed:
        ground = replace(ground, unknown=environment.ground_hidden)
        if air is not None:
            air = replace(air, unknown=environment.air_hidden)
    return (GroundRoom(environment.name, ground, getattr(environment, "resolution_m", GROUND_RESOLUTION), environment.config.walk, ()),
            AirRoom(environment.name, air, environment.config.fly_clearance_m, ()) if air else None)


def reference_motion(environment, move, a, b, *, observed):
    """Return a reason or None. The independent oracle consumes physical shapes."""
    ground, air = _reference_rooms(environment, observed)
    if move is MovementType.WALK:
        check = check_segment(ground.space, a[:2], b[:2], ground.clearance_m)
        return check.reason or _terrain_reason(environment, a, b)
    if air is None:
        return "no_aerial_evidence"
    if move is MovementType.FLY:
        return check_segment(air.space, a, b, air.clearance_m).reason
    if environment.relief.slope_x or environment.relief.patches:
        return "unsupported_transition_oracle"
    takeoff = move is MovementType.TAKEOFF
    walk, fly = (a, b) if takeoff else (b, a)
    if walk[:2] != fly[:2]:
        return "nonvertical_transition"
    limits = environment.config.takeoff if takeoff else environment.config.land
    return analytic_transition_reason(TransitionCase(environment.name, move.value, ground, air, walk, fly, limits))


def motion_verdict(environment, move, a, b):
    if move is not MovementType.WALK and environment.air_truth is None:
        return ("observation", "no_aerial_evidence")
    physical = reference_motion(environment, move, a, b, observed=False)
    if physical:
        return ("physical", physical)
    observation = reference_motion(environment, move, a, b, observed=True)
    return ("observation", observation) if observation else None


def witness_verdict(environment, query):
    for a, b, move in zip(query.waypoints, query.waypoints[1:], query.moves, strict=False):
        violation = motion_verdict(environment, move, a, b)
        if violation:
            return violation
    return None


def audit_records(environment, graph):
    """Check all published states and arcs, including non-proposed forged records."""
    validate_graph(graph)
    findings = []
    seen = set()

    def record(category, key, result):
        if result:
            findings.append({"record": category, "id": key, "category": result[0], "reason": result[1]})

    for node in graph.nodes.values():
        point = node.x_m, node.y_m, node.z_m
        move = MovementType.WALK if node.mode is NodeMode.WALK else MovementType.FLY
        record("node", node.id, motion_verdict(environment, move, point, point))
    for edge in graph.edges.values():
        u, v = graph.nodes[edge.source_id], graph.nodes[edge.target_id]
        a, b = (u.x_m, u.y_m, u.z_m), (v.x_m, v.y_m, v.z_m)
        arc = edge.source_id, edge.target_id, edge.movement_type
        record("edge", edge.id, motion_verdict(environment, edge.movement_type, a, b))
        if arc in seen or u.id == v.id or not math.isclose(edge.length_m, math.dist(a, b), abs_tol=1e-12):
            record("edge", edge.id, ("structure", "duplicate, loop, or incorrect length"))
        seen.add(arc)
    return findings
