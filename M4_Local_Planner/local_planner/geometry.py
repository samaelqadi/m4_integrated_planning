"""Deterministic swept-volume and evidence checks used by planner fixtures."""
from __future__ import annotations

import hashlib
import json
import math

from .contracts import BodyEnvelope, Box, Capabilities, DynamicTrack, Mode, Movement, ObservationEvidence, Pose, Trajectory


def add(a, b): return tuple(x + y for x, y in zip(a, b))
def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def scale(a, s): return tuple(x * s for x in a)
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def norm2(a): return dot(a, a)
def norm(a): return math.sqrt(norm2(a))
def distance(a, b): return norm(sub(a, b))


def dilated_unknown_region(box: Box, evidence: ObservationEvidence, end_s: float,
                           counters: dict[str,int] | None = None) -> Box:
    """Grow only missed dynamic-return regions over the open-loop interval."""
    if box.source_id!="untracked_dynamic":
        return box
    elapsed=max(0.0,end_s-float(evidence.sensor_tick))
    growth=(evidence.untracked_motion_speed_bound_mps*elapsed+
            .5*evidence.untracked_motion_acceleration_bound_mps2*elapsed*elapsed)
    if counters is not None:
        counters["dynamic_unknown_dilations"]=counters.get("dynamic_unknown_dilations",0)+1
    if growth<=0:
        return box
    return Box(tuple(v-growth for v in box.low),tuple(v+growth for v in box.high),box.source_id)


def point_box_distance_sq(point: tuple[float, ...], box: Box) -> float:
    return sum((lo - x if x < lo else x - hi if x > hi else 0.0) ** 2
               for x, lo, hi in zip(point, box.low, box.high))


def segment_box_distance_sq(a: tuple[float, ...], b: tuple[float, ...], box: Box) -> float:
    """Exact squared distance from a segment to an axis-aligned box.

    The active nearest face is constant between the parameter values where a
    coordinate crosses a box face. On each interval the squared distance is a
    convex quadratic, so checking its clamped minimizer is exact up to float64.
    """
    axes = tuple(zip(a, sub(b, a), box.low, box.high))
    cuts = {0.0, 1.0}
    for x, dx, lo, hi in axes:
        if dx:
            for face in (lo, hi):
                t = (face - x) / dx
                if 0.0 < t < 1.0:
                    cuts.add(t)

    def distance_at(t):
        return sum((lo - q if q < lo else q - hi if q > hi else 0.0) ** 2
                   for x, dx, lo, hi in axes for q in (x + dx * t,))

    ordered = sorted(cuts)
    best = min(distance_at(t) for t in ordered)
    if best == 0.0:
        return best
    for left, right in zip(ordered, ordered[1:]):
        middle = (left + right) * 0.5
        aa = bb = 0.0
        for x, dx, lo, hi in axes:
            q = x + middle * dx
            bound = lo if q < lo else hi if q > hi else None
            if bound is not None:
                r = x - bound
                aa += dx * dx
                bb += r * dx
        if aa:
            t = min(right, max(left, -bb / aa))
            best = min(best, distance_at(t))
            if best == 0.0:
                return best
    return best


def _inside_inset(point, box: Box, margin: tuple[float, float, float]) -> bool:
    return all(lo + m <= x <= hi - m for x, lo, hi, m in zip(point, box.low, box.high, margin))


def segment_covered(a, b, regions: tuple[Box, ...], margin: tuple[float, float, float]) -> bool:
    """Require every point of the swept centerline to lie in known-free evidence."""
    if not regions:
        return False
    d = sub(b, a)
    cuts = {0.0, 1.0}
    for box in regions:
        for x, dx, lo, hi, m in zip(a, d, box.low, box.high, margin):
            if dx:
                for face in (lo + m, hi - m):
                    t = (face - x) / dx
                    if 0.0 < t < 1.0:
                        cuts.add(t)
    ordered = sorted(cuts)
    probes = ordered + [(x + y) * .5 for x, y in zip(ordered, ordered[1:])]
    return all(any(_inside_inset(add(a, scale(d, t)), box, margin) for box in regions)
               for t in probes)


def _relative_segment_point_distance_sq(a, b, point_a, point_b):
    r0 = sub(a, point_a)
    rd = sub(sub(b, a), sub(point_b, point_a))
    den = norm2(rd)
    t = 0.0 if den == 0.0 else min(1.0, max(0.0, -dot(r0, rd) / den))
    return norm2(add(r0, scale(rd, t)))


def _segment_dynamic_safe(a, b, start_s, duration_s, track: DynamicTrack,
                          radius_m: float) -> bool:
    if start_s < track.observed_at_tick or start_s + duration_s > track.valid_through_tick:
        return False
    center_a = add(track.position, scale(track.velocity_mps, start_s - track.observed_at_tick))
    center_b = add(track.position, scale(track.velocity_mps,
                                         start_s + duration_s - track.observed_at_tick))
    elapsed=max(0.0,start_s+duration_s-track.observed_at_tick)
    prediction_uncertainty=(track.uncertainty_m+track.velocity_uncertainty_mps*elapsed+
                            .5*track.acceleration_uncertainty_mps2*elapsed*elapsed)
    radius = radius_m + track.radius_m + prediction_uncertainty
    return _relative_segment_point_distance_sq(a, b, center_a, center_b) > radius * radius


def _box_segment_hits(a, b, body: Box, obstacle: Box, margin) -> bool:
    """Translate the swept body to a point and expand the obstacle instead."""
    entry, exit = 0., 1.
    for index, (start, end) in enumerate(zip(a, b)):
        low = obstacle.low[index] - body.high[index] - margin[index] - 1e-10
        high = obstacle.high[index] - body.low[index] + margin[index] + 1e-10
        delta = end - start
        if delta == 0.:
            if not low <= start <= high:
                return False
            continue
        t0, t1 = (low - start) / delta, (high - start) / delta
        entry, exit = max(entry, min(t0, t1)), min(exit, max(t0, t1))
        if entry > exit:
            return False
    return True


def _remove_known_box(piece: Box, region: Box):
    """Split an uncovered volume along the six faces of its intersection."""
    lo = [max(a, b) for a, b in zip(piece.low, region.low)]
    hi = [min(a, b) for a, b in zip(piece.high, region.high)]
    if any(a >= b for a, b in zip(lo, hi)):
        yield piece
        return
    inner_lo, inner_hi = list(piece.low), list(piece.high)
    for axis in range(3):
        if inner_lo[axis] < lo[axis]:
            upper = inner_hi.copy()
            upper[axis] = lo[axis]
            yield Box(tuple(inner_lo), tuple(upper))
            inner_lo[axis] = lo[axis]
        if inner_hi[axis] > hi[axis]:
            lower = inner_lo.copy()
            lower[axis] = hi[axis]
            yield Box(tuple(lower), tuple(inner_hi))
            inner_hi[axis] = hi[axis]


def _expanded_region_bounds(region):
    lx, ly, lz = region.low
    hx, hy, hz = region.high
    return ((math.nextafter(lx, -math.inf), math.nextafter(ly, -math.inf), math.nextafter(lz, -math.inf)),
            (math.nextafter(hx, math.inf), math.nextafter(hy, math.inf), math.nextafter(hz, math.inf)))


def _swept_box_covered(a, b, body: Box, regions, counters, *, expanded_bounds=None):
    ax, ay, az = a
    bx, by, bz = b
    lx, ly, lz = body.low
    hx, hy, hz = body.high
    sweep = Box((min(ax, bx) + lx, min(ay, by) + ly, min(az, bz) + lz),
                (max(ax, bx) + hx, max(ay, by) + hy, max(az, bz) + hz))
    sx, sy, sz = sweep.low
    ex, ey, ez = sweep.high
    uncovered = [sweep]
    if expanded_bounds is None:
        if isinstance(regions, (tuple, list)) and len(regions) == 1:
            expanded_bounds = (_expanded_region_bounds(regions[0]),)
        else:
            expanded_bounds = (
                _expanded_region_bounds(region) for region in regions
                if not any(math.nextafter(lo, -math.inf) >= end or
                           math.nextafter(hi, math.inf) <= start
                           for lo, hi, start, end in zip(region.low, region.high, sweep.low, sweep.high)))
    for low, high in expanded_bounds:
        # The mapping fixture removes blocked closed boxes using nextafter()
        # at their faces. Restore the single representable boundary step
        # for union coverage, then check the actual blocked volumes and
        # uncertainty independently. Metric-scale gaps remain uncovered.
        # Compare the expanded faces first. Most observed boxes do not
        # intersect this sweep and need no temporary Box or tuple allocation.
        lx, ly, lz = low
        hx, hy, hz = high
        if lx >= ex or hx <= sx or ly >= ey or hy <= sy or lz >= ez or hz <= sz:
            continue
        counters["envelope_coverage_regions_intersecting"] = counters.get(
            "envelope_coverage_regions_intersecting", 0) + 1
        # A single region containing the entire swept bounding box removes
        # every remaining piece in the same union-coverage calculation.
        if (lx <= sx < ex <= hx and ly <= sy < ey <= hy and lz <= sz < ez <= hz
                and math.isfinite(lx) and math.isfinite(ly) and math.isfinite(lz)
                and math.isfinite(hx) and math.isfinite(hy) and math.isfinite(hz)):
            counters["envelope_coverage_piece_checks"] = counters.get(
                "envelope_coverage_piece_checks", 0) + len(uncovered)
            counters["envelope_coverage_containment_hits"] = counters.get(
                "envelope_coverage_containment_hits", 0) + 1
            return True
        region = Box(low, high)
        pieces = []
        for piece in uncovered:
            counters["envelope_coverage_piece_checks"] = counters.get("envelope_coverage_piece_checks", 0) + 1
            for remainder in _remove_known_box(piece, region):
                if _box_segment_hits(a, b, body, remainder, (0., 0., 0.)):
                    pieces.append(remainder)
        if not pieces:
            return True
        if len(pieces) > 256:
            counters["envelope_coverage_budget_exhausted"] = counters.get(
                "envelope_coverage_budget_exhausted", 0) + 1
            return False
        uncovered = pieces
    return False


def _relative_envelope_intervals(yaw_start, turn, count, body):
    """Pure body-local envelopes, independent of translation and evidence."""
    drift = abs(turn) * body.horizontal_radius_m / (2 * count)
    x0, y0, z0 = body.low_m
    x1, y1, z1 = body.high_m
    for i in range(count):
        yaw = yaw_start + turn * (i + .5) / count
        c, s = math.cos(yaw), math.sin(yaw)
        cx0, cx1, sy0, sy1 = c*x0, c*x1, s*y0, s*y1
        sx0, sx1, cy0, cy1 = s*x0, s*x1, c*y0, c*y1
        xs = (cx0 - sy0, cx0 - sy1, cx1 - sy0, cx1 - sy1)
        ys = (sx0 + cy0, sx0 + cy1, sx1 + cy0, sx1 + cy1)
        box = Box((min(xs) - drift, min(ys) - drift, z0),
                  (max(xs) + drift, max(ys) + drift, z1))
        left, right = i / count, (i + 1) / count
        yield box, left, right


def _envelope_intervals(a: Pose, b: Pose, body: BodyEnvelope, *, restricted_view=False,
                        bands=None, counters=None):
    """Enclose every intermediate orientation, including between yaw samples."""
    turn = math.remainder(b.yaw_rad - a.yaw_rad, math.tau)
    count = max(1, math.ceil(abs(turn) / math.radians(7.5)))
    start, end = a.xyz(), b.xyz()
    if restricted_view:
        count = max(count, math.ceil(min(256., distance(start, end) / .20)))
    key = (a.yaw_rad, turn, count, body)
    if bands is not None and key in bands:
        relative = bands[key]
        counters["envelope_band_cache_hits"] = counters.get("envelope_band_cache_hits", 0) + 1
    else:
        relative = _relative_envelope_intervals(a.yaw_rad, turn, count, body)
        if bands is not None and len(bands) < 512:
            relative = bands[key] = tuple(relative)
    x, y, z = start
    dx, dy, dz = sub(end, start)
    for box, left, right in relative:
        first = (x + dx * left, y + dy * left, z + dz * left)
        last = (x + dx * right, y + dy * right, z + dz * right)
        yield first, last, box, left, right


class SweepEvidenceCache:
    """Bounded geometry reuse tied to one immutable observation and body."""

    def __init__(self, evidence, body):
        self.evidence = evidence
        self.body = body
        self.bands = {}
        self.static_intervals = {}
        self.expanded_regions = tuple(_expanded_region_bounds(r) for r in evidence.known_free_regions)
        self.time_dependent_unknown = any(r.source_id == "untracked_dynamic" for r in evidence.unknown_regions)


def _clip_blind_halfplane(polygon, normal):
    """Clip a convex polygon to the closed, unobserved side of a bearing."""
    if not polygon:
        return []
    result = []
    previous = polygon[-1]
    prev_dot = dot(previous, normal)
    for point in polygon:
        value = dot(point, normal)
        if (prev_dot <= 0) != (value <= 0):
            fraction = prev_dot / (prev_dot - value)
            result.append(add(previous, scale(sub(point, previous), fraction)))
        if value <= 0:
            result.append(point)
        previous, prev_dot = point, value
    return result


def _sensor_supports_interval(a, b, extent, evidence, counters):
    """Certify a swept interval in the union of near sphere and bearing sector.

    The interval's bounding box is conservative. Only the blind portions of
    its horizontal rectangle must lie inside the omnidirectional near field.
    """
    counters["sensor_geometry_checks"] = counters.get("sensor_geometry_checks", 0) + 1
    start, end = sub(a, evidence.sensor_origin), sub(b, evidence.sensor_origin)
    lo = tuple(min(x, y) - half for x, y, half in zip(start, end, extent))
    hi = tuple(max(x, y) + half for x, y, half in zip(start, end, extent))
    z_far = max(abs(lo[2]), abs(hi[2]))
    if math.hypot(*(max(abs(x), abs(y)) for x, y in zip(lo, hi))) > evidence.sensor_range_m:
        return False
    fov = evidence.sensor_fov_rad
    if fov >= math.tau - 1e-12:
        return True
    left, right = evidence.sensor_yaw_rad - fov / 2, evidence.sensor_yaw_rad + fov / 2
    normals = ((-math.sin(left), math.cos(left)), (math.sin(right), -math.cos(right)))
    polygon = [(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])]
    if fov <= math.pi:
        blind = [_clip_blind_halfplane(polygon, normal) for normal in normals]
    else:
        blind = [_clip_blind_halfplane(_clip_blind_halfplane(polygon, normals[0]), normals[1])]
    return all(math.hypot(x, y, z_far) <= evidence.sensor_near_range_m
               for portion in blind for x, y in portion)


def _horizontal_sweep_may_hit(a, b, radius, obstacle, margin):
    """All yawed body corners remain inside the body's horizontal circle."""
    expanded = Box((obstacle.low[0]-margin[0], obstacle.low[1]-margin[1], -1.),
                   (obstacle.high[0]+margin[0], obstacle.high[1]+margin[1], 1.))
    return segment_box_distance_sq((*a[:2], 0.), (*b[:2], 0.), expanded) <= radius**2 + 1e-10


def _stationary_rotation_clear(origin, body, first_yaw, last_yaw, obstacle, margin, counters):
    """Certify a fixed-centre yaw sweep against an uncertainty-expanded box.

    A separating axis at the midpoint remains separating throughout an interval
    when its clearance exceeds the maximum displacement of any body point.
    Subdivision is only a refinement of the broad-phase rejection; a contact
    or an unresolved near-contact interval remains blocked.
    """
    low = tuple(x - m - p for x, m, p in zip(obstacle.low, margin, origin))
    high = tuple(x + m - p for x, m, p in zip(obstacle.high, margin, origin))
    if high[2] < body.low_m[2] or low[2] > body.high_m[2]:
        return True
    cx, cy = ((lo + hi) / 2.0 for lo, hi in zip(low[:2], high[:2]))
    hx, hy = ((hi - lo) / 2.0 for lo, hi in zip(low[:2], high[:2]))
    bx, by = ((lo + hi) / 2.0 for lo, hi in zip(body.low_m[:2], body.high_m[:2]))
    ux, uy = ((hi - lo) / 2.0 for lo, hi in zip(body.low_m[:2], body.high_m[:2]))
    radius = body.horizontal_radius_m
    tolerance = max(1e-10, 32.0 * math.ulp(max(abs(v) for v in (*origin, *low, *high, radius))))
    pending = [(first_yaw, last_yaw, 0)]
    while pending:
        left, right, depth = pending.pop()
        middle = (left + right) / 2.0
        c, s = math.cos(middle), math.sin(middle)
        dx = cx - (c * bx - s * by)
        dy = cy - (s * bx + c * by)
        ac, ass = abs(c), abs(s)
        gap = max(abs(dx) - hx - ux * ac - uy * ass,
                  abs(dy) - hy - ux * ass - uy * ac,
                  abs(dx * c + dy * s) - ux - hx * ac - hy * ass,
                  abs(-dx * s + dy * c) - uy - hx * ass - hy * ac)
        counters["rotation_clearance_intervals"] = counters.get("rotation_clearance_intervals", 0) + 1
        if gap <= tolerance:
            return False
        if gap > radius * abs(right - left) / 2.0 + tolerance:
            continue
        if depth >= 12:
            return False
        pending.extend(((left, middle, depth + 1), (middle, right, depth + 1)))
    counters["rotation_clearance_certificates"] = counters.get("rotation_clearance_certificates", 0) + 1
    return True


def _static_envelope_interval_safe(p0, p1, body_box, occupied, radius, evidence,
                                   unknowns, static_margin, sensor_limited, counters,
                                   expanded_bounds, rotation=None):
    localization = evidence.localization_sigma_m
    counters["known_free_queries"] = counters.get("known_free_queries", 0) + 1
    if not _swept_box_covered(p0, p1, occupied, evidence.known_free_regions, counters,
                              expanded_bounds=expanded_bounds):
        counters["envelope_coverage_rejects"] = counters.get("envelope_coverage_rejects", 0) + 1
        return False
    if sensor_limited:
        offset = tuple((lo + hi) / 2 for lo, hi in zip(body_box.low, body_box.high))
        extent = tuple((hi - lo) / 2 + sig
                       for lo, hi, sig in zip(body_box.low, body_box.high, localization))
        if not _sensor_supports_interval(add(p0, offset), add(p1, offset), extent, evidence, counters):
            return False
    checked = 0
    for checked, obstacle in enumerate(evidence.observed_obstacles, 1):
        if (_box_segment_hits(p0, p1, body_box, obstacle, static_margin) and
                _horizontal_sweep_may_hit(p0, p1, radius, obstacle, static_margin)):
            if rotation is not None and _stationary_rotation_clear(p0, *rotation, obstacle, static_margin, counters):
                continue
            counters["observed_obstacle_checks"] = counters.get("observed_obstacle_checks", 0) + checked
            counters["envelope_static_rejects"] = counters.get("envelope_static_rejects", 0) + 1
            return False
    if checked:
        counters["observed_obstacle_checks"] = counters.get("observed_obstacle_checks", 0) + checked
    checked = 0
    for checked, obstacle in enumerate(unknowns, 1):
        if (_box_segment_hits(p0, p1, body_box, obstacle, localization) and
                _horizontal_sweep_may_hit(p0, p1, radius, obstacle, localization)):
            if rotation is not None and _stationary_rotation_clear(p0, *rotation, obstacle, localization, counters):
                continue
            counters["unknown_region_checks"] = counters.get("unknown_region_checks", 0) + checked
            counters["envelope_unknown_rejects"] = counters.get("envelope_unknown_rejects", 0) + 1
            return False
    if checked:
        counters["unknown_region_checks"] = counters.get("unknown_region_checks", 0) + checked
    return True


def _axis_separation_certifies_clear(a, b, box, radius):
    """Reject the exact distance query only for well-separated finite intervals.

    Every coordinate of the relative segment lies between its endpoints.
    Eight ulps of the operand scale cover rounded subtraction and interpolation;
    a near contact or nonfinite calculation on an axis cannot certify clearance.
    """
    if not math.isfinite(radius) or radius < 0.0:
        return False
    for x, y, lo, hi in zip(a, b, box.low, box.high):
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(lo) and math.isfinite(hi)):
            continue
        gap = max(lo - max(x, y), min(x, y) - hi)
        tolerance = 8.0 * math.ulp(max(abs(x), abs(y), abs(lo), abs(hi), radius))
        if math.isfinite(gap) and gap > radius + tolerance:
            return True
    return False


def envelope_evidence_safe(a: Pose, b: Pose, body: BodyEnvelope, duration_s: float,
                           evidence: ObservationEvidence, counters: dict[str, int],
                           *, start_s: float, sweep_reuse=None) -> bool:
    """Require coverage of the full envelope and check timed obstacle evidence."""
    end_s = start_s + duration_s
    if any(start_s < track.observed_at_tick or end_s > track.valid_through_tick
           for track in evidence.dynamic_tracks):
        return False
    localization = evidence.localization_sigma_m
    sigma_x, sigma_y, sigma_z = localization
    static_margin = tuple(value + evidence.obstacle_uncertainty_m for value in localization)
    if sweep_reuse is not None and (sweep_reuse.evidence is not evidence or sweep_reuse.body != body):
        raise ValueError("sweep cache requires its original evidence and body")
    if sweep_reuse is not None and not sweep_reuse.time_dependent_unknown:
        unknowns = evidence.unknown_regions
    else:
        unknowns = tuple(dilated_unknown_region(box, evidence, end_s, counters)
                         for box in evidence.unknown_regions)
    counters["geometry_segments"] = counters.get("geometry_segments", 0) + 1
    sensor_limited = evidence.sensor_origin is not None and evidence.sensor_range_m is not None
    body_radius = body.horizontal_radius_m
    turn = math.remainder(b.yaw_rad - a.yaw_rad, math.tau)
    stationary_rotation = a.xyz() == b.xyz()
    static_cache = (sweep_reuse.static_intervals if sweep_reuse is not None and
                    not sweep_reuse.time_dependent_unknown and evidence.dynamic_tracks else None)
    for p0, p1, body_box, f0, f1 in _envelope_intervals(
            a, b, body, restricted_view=sensor_limited and evidence.sensor_fov_rad < math.tau - 1e-12,
            bands=None if sweep_reuse is None else sweep_reuse.bands, counters=counters):
        counters["envelope_intervals"] = counters.get("envelope_intervals", 0) + 1
        x0, y0, z0 = body_box.low
        x1, y1, z1 = body_box.high
        occupied = Box((x0 - sigma_x, y0 - sigma_y, z0 - sigma_z),
                       (x1 + sigma_x, y1 + sigma_y, z1 + sigma_z))
        rotation = (body, a.yaw_rad + turn * f0, a.yaw_rad + turn * f1) if stationary_rotation else None
        key = (p0, p1, body_box, rotation) if static_cache is not None else None
        if static_cache is not None and key in static_cache:
            static_ok = static_cache[key]
            counters["envelope_static_interval_cache_hits"] = counters.get(
                "envelope_static_interval_cache_hits", 0) + 1
        else:
            static_ok = _static_envelope_interval_safe(
                p0, p1, body_box, occupied, body_radius, evidence, unknowns, static_margin,
                sensor_limited, counters, None if sweep_reuse is None else sweep_reuse.expanded_regions,
                rotation)
            if static_cache is not None and len(static_cache) < 8192:
                static_cache[key] = static_ok
        if not static_ok:
            return False
        for track in evidence.dynamic_tracks:
            counters["dynamic_prediction_checks"] = counters.get("dynamic_prediction_checks", 0) + 1
            elapsed0 = start_s + f0 * duration_s - track.observed_at_tick
            elapsed1 = start_s + f1 * duration_s - track.observed_at_tick
            tx, ty, tz = track.position
            vx, vy, vz = track.velocity_mps
            relative_start = (tx + vx * elapsed0 - p0[0], ty + vy * elapsed0 - p0[1],
                              tz + vz * elapsed0 - p0[2])
            relative_end = (tx + vx * elapsed1 - p1[0], ty + vy * elapsed1 - p1[1],
                            tz + vz * elapsed1 - p1[2])
            radius = (track.radius_m + track.uncertainty_m + track.velocity_uncertainty_mps * elapsed1
                      + .5 * track.acceleration_uncertainty_mps2 * elapsed1**2)
            clearance_radius = radius + 1e-10
            if _axis_separation_certifies_clear(relative_start, relative_end, occupied, clearance_radius):
                counters["dynamic_axis_clearance_certificates"] = counters.get(
                    "dynamic_axis_clearance_certificates", 0) + 1
                continue
            if segment_box_distance_sq(relative_start, relative_end, occupied) <= clearance_radius**2:
                counters["envelope_dynamic_rejects"] = counters.get("envelope_dynamic_rejects", 0) + 1
                return False
    return True


def segment_evidence_safe(a: Pose, b: Pose, duration_s: float, evidence: ObservationEvidence,
                          capabilities: Capabilities, counters: dict[str, int], *,
                          start_s: float = 0.0, sweep_reuse=None) -> bool:
    mode = a.mode
    if b.mode != mode:
        return False
    if capabilities.robot_geometry is not None:
        return envelope_evidence_safe(a, b, capabilities.robot_geometry.for_mode(mode),
                                      duration_s, evidence, counters, start_s=start_s, sweep_reuse=sweep_reuse)
    radius = capabilities.radius(mode)
    if radius is None:
        return False
    margin = tuple(radius + sig for sig in evidence.localization_sigma_m)
    known_free_margin = ((0.0, 0.0, 0.0)
                         if evidence.sensor_origin is not None and
                         evidence.sensor_range_m is not None else margin)
    counters["geometry_segments"] = counters.get("geometry_segments", 0) + 1
    counters["known_free_queries"] = counters.get("known_free_queries", 0) + 1
    # With a sensor origin/range, this partition represents which centerline
    # points were observed. Obstacle and unknown volumes are checked below
    # against exact swept-volume margins, so insetting the same AABB partition
    # by the robot footprint again can reject a safe path near a box corner.
    if not segment_covered(a.xyz(), b.xyz(), evidence.known_free_regions,
                           known_free_margin):
        return False
    if evidence.sensor_origin is not None and evidence.sensor_range_m is not None:
        sensor_margin=max(margin)
        length=distance(a.xyz(),b.xyz())
        count=max(1,math.ceil(length/max(.05,evidence.sensor_range_m/40)))
        for i in range(count+1):
            point=tuple(a.xyz()[j]+(b.xyz()[j]-a.xyz()[j])*i/count for j in range(3))
            dx,dy=point[0]-evidence.sensor_origin[0],point[1]-evidence.sensor_origin[1]
            sensor_distance=math.dist(point,evidence.sensor_origin)
            # A point at the sensor origin has no bearing. In particular, an
            # in-place rotation must not fail a FOV test on an arbitrary atan2(0,0).
            if sensor_distance<=sensor_margin:
                continue
            bearing=math.atan2(dy,dx)
            angular_margin=(math.asin(min(1.0,sensor_margin/sensor_distance))
                            if sensor_distance>sensor_margin else 0.0)
            counters["sensor_geometry_checks"] = counters.get("sensor_geometry_checks",0)+1
            if (sensor_distance > evidence.sensor_range_m-sensor_margin or
                    abs(math.remainder(bearing-evidence.sensor_yaw_rad,math.tau)) + angular_margin >
                    evidence.sensor_fov_rad/2):
                return False
    for unknown in evidence.unknown_regions:
        counters["unknown_region_checks"] = counters.get("unknown_region_checks", 0) + 1
        unknown_margin = radius + max(evidence.localization_sigma_m)
        checked=dilated_unknown_region(unknown,evidence,start_s+duration_s,counters)
        if segment_box_distance_sq(a.xyz(), b.xyz(), checked) <= unknown_margin * unknown_margin:
            return False
    for obstacle in evidence.observed_obstacles:
        counters["observed_obstacle_checks"] = counters.get("observed_obstacle_checks", 0) + 1
        expanded = (radius + evidence.obstacle_uncertainty_m +
                    max(evidence.localization_sigma_m))
        if segment_box_distance_sq(a.xyz(), b.xyz(), obstacle) <= expanded * expanded:
            return False
    for track in evidence.dynamic_tracks:
        counters["dynamic_prediction_checks"] = counters.get("dynamic_prediction_checks", 0) + 1
        if not _segment_dynamic_safe(a.xyz(), b.xyz(), start_s, duration_s, track,
                                     radius + max(evidence.localization_sigma_m)):
            return False
    return True


def fixed_heading_crawl_safe(a: Pose, b: Pose) -> bool:
    """A rotation-disabled crawl can advance only along its supplied heading."""
    if abs(math.remainder(b.yaw_rad-a.yaw_rad, math.tau)) > 1e-8:
        return False
    dx,dy=b.x_m-a.x_m,b.y_m-a.y_m
    if math.hypot(dx,dy) <= 1e-9:
        return distance(a.xyz(),b.xyz()) <= 1e-9
    return abs(math.remainder(math.atan2(dy,dx)-a.yaw_rad,math.tau)) <= 1e-8


def trajectory_evidence_safe(trajectory: Trajectory, evidence: ObservationEvidence,
                             capabilities: Capabilities, counters: dict[str, int],
                             *, segment_cache=None) -> bool:
    if (evidence.stale or evidence.graph_id != trajectory.parent_ticket.graph_id
            or evidence.frame_id != trajectory.parent_ticket.frame_id):
        return False
    if evidence.map_revision != trajectory.parent_ticket.map_revision:
        return False
    if segment_cache is not None:
        context = segment_cache.get("context")
        if context is None or context[0] is not evidence or context[1] is not capabilities:
            segment_cache.clear()
            segment_cache["context"] = (evidence, capabilities)
    def checked_segment(a, b, duration, start_s):
        if segment_cache is None:
            return segment_evidence_safe(a, b, duration, evidence, capabilities, counters, start_s=start_s)
        key = (a, b, duration, start_s)
        if key in segment_cache:
            counters["segment_cache_hits"] = counters.get("segment_cache_hits", 0) + 1
            return segment_cache[key]
        result = segment_evidence_safe(a, b, duration, evidence, capabilities, counters, start_s=start_s)
        if len(segment_cache) <= 4096:
            segment_cache[key] = result
            counters["segment_cache_inserts"] = counters.get("segment_cache_inserts", 0) + 1
            counters["segment_cache_peak_entries"] = max(
                counters.get("segment_cache_peak_entries", 0), len(segment_cache)-1)
        return result
    tick = float(evidence.sensor_tick)
    for i, (a, b, duration, movement) in enumerate(zip(
            trajectory.poses, trajectory.poses[1:], trajectory.durations_s, trajectory.movements)):
        if movement not in capabilities.movement_types:
            return False
        if a.mode not in capabilities.modes or b.mode not in capabilities.modes:
            return False
        if (movement is Movement.FORWARD and a.mode is Mode.WALK and not capabilities.can_rotate
                and not fixed_heading_crawl_safe(a,b)):
            return False
        if (capabilities.robot_geometry is not None
                and capabilities.robot_geometry.for_segment(a.mode, b.mode, movement) is None):
            return False
        if movement in (Movement.TAKEOFF, Movement.LAND):
            # A transition remains bound to its directed Global Planner edge.
            if (movement != trajectory.parent_ticket.movement or i != 0 or
                    trajectory.parent_ticket.edge_id not in capabilities.authorized_transition_edge_ids):
                return False
            speeds=(capabilities.speed(a.mode),capabilities.speed(b.mode))
            accelerations=(capabilities.acceleration(a.mode),capabilities.acceleration(b.mode))
            if any(value is None or value<=0 for value in (*speeds,*accelerations)):
                return False
            length=distance(a.xyz(),b.xyz())
            minimum=max(length/min(speeds),2.0*math.sqrt(length/min(accelerations))) if length else 0.0
            if duration+1e-9<minimum:
                return False
            yaw_rates=(capabilities.yaw_rate(a.mode),capabilities.yaw_rate(b.mode))
            turn=abs(math.remainder(b.yaw_rad-a.yaw_rad,math.tau))
            if turn>1e-8 and (any(value is None or value<=0 for value in yaw_rates) or
                              turn/duration>min(yaw_rates)+1e-9):
                return False
            if capabilities.robot_geometry is not None:
                envelope = capabilities.robot_geometry.for_segment(a.mode, b.mode, movement)
                if envelope is None or not envelope_evidence_safe(
                        a, b, envelope, duration, evidence, counters, start_s=tick):
                    return False
                tick += duration
                continue
            radii=(capabilities.radius(a.mode),capabilities.radius(b.mode))
            if any(r is None for r in radii):
                return False
            footprint=max(radii)
            margin=tuple(footprint+sig for sig in evidence.localization_sigma_m)
            counters["geometry_segments"] = counters.get("geometry_segments", 0) + 1
            known_free_margin=((0.0,0.0,0.0)
                if evidence.sensor_origin is not None and evidence.sensor_range_m is not None
                else margin)
            if not segment_covered(a.xyz(),b.xyz(),evidence.known_free_regions,
                                   known_free_margin):
                return False
            if evidence.sensor_origin is not None and evidence.sensor_range_m is not None:
                sensor_margin=max(margin)
                length=distance(a.xyz(),b.xyz())
                count=max(1,math.ceil(length/max(.05,evidence.sensor_range_m/40)))
                for sample in range(count+1):
                    point=tuple(a.xyz()[j]+(b.xyz()[j]-a.xyz()[j])*sample/count
                                for j in range(3))
                    dx=point[0]-evidence.sensor_origin[0]
                    dy=point[1]-evidence.sensor_origin[1]
                    sensor_distance=distance(point,evidence.sensor_origin)
                    if sensor_distance<=sensor_margin:
                        continue
                    bearing=math.atan2(dy,dx)
                    angular_margin=(math.asin(min(1.0,sensor_margin/sensor_distance))
                                    if sensor_distance>sensor_margin else 0.0)
                    counters["sensor_geometry_checks"] = counters.get(
                        "sensor_geometry_checks",0)+1
                    if (sensor_distance>evidence.sensor_range_m-sensor_margin or
                            abs(math.remainder(bearing-evidence.sensor_yaw_rad,math.tau))+
                            angular_margin>evidence.sensor_fov_rad/2):
                        return False
            observed_margin=footprint+max(evidence.localization_sigma_m)+evidence.obstacle_uncertainty_m
            unknown_margin=footprint+max(evidence.localization_sigma_m)
            for obstacle in evidence.observed_obstacles:
                counters["transition_obstacle_checks"] = counters.get("transition_obstacle_checks",0)+1
                if segment_box_distance_sq(a.xyz(),b.xyz(),obstacle) <= observed_margin**2:
                    return False
            for obstacle in evidence.unknown_regions:
                counters["transition_obstacle_checks"] = counters.get("transition_obstacle_checks",0)+1
                checked=dilated_unknown_region(obstacle,evidence,tick+duration,counters)
                if segment_box_distance_sq(a.xyz(),b.xyz(),checked) <= unknown_margin**2:
                    return False
            tick=float(evidence.sensor_tick)
            for track in evidence.dynamic_tracks:
                counters["dynamic_prediction_checks"] = counters.get("dynamic_prediction_checks",0)+1
                if not _segment_dynamic_safe(a.xyz(),b.xyz(),tick,duration,track,
                                             max(radii)+max(evidence.localization_sigma_m)):
                    return False
        elif movement == Movement.ROTATE:
            if not capabilities.can_rotate or distance(a.xyz(), b.xyz()) > 1e-9:
                return False
            if not checked_segment(a, b, duration, tick):
                return False
        elif not checked_segment(a, b, duration, tick):
            return False
        tick += duration
    return True


def trajectory_digest(trajectory: Trajectory) -> str:
    payload = {
        "ticket": [trajectory.parent_ticket.graph_id, trajectory.parent_ticket.graph_revision,
                   trajectory.parent_ticket.map_revision, trajectory.parent_ticket.execution_id,
                   trajectory.parent_ticket.edge_id, trajectory.parent_ticket.edge_revision],
        "poses": [[p.x_m, p.y_m, p.z_m, p.yaw_rad, p.mode.value] for p in trajectory.poses],
        "durations": list(trajectory.durations_s),
        "movements": [m.value for m in trajectory.movements],
    }
    raw = json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    return hashlib.sha256(raw).hexdigest()


def pose_digest(pose: Pose) -> str:
    raw = json.dumps([pose.x_m, pose.y_m, pose.z_m, pose.yaw_rad, pose.mode.value],
                     separators=(",", ":"), allow_nan=False).encode()
    return hashlib.sha256(raw).hexdigest()

