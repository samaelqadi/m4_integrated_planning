"""Experimental, no-ROS local generators. The common planner owns every safety gate."""

from dataclasses import dataclass
import hashlib
import math

import numpy as np
from scipy.optimize import least_squares

from .contracts import Mode, Movement, Pose, Trajectory

DWA = "reachable_dynamic_window"
MPPI = "path_integral_mppi"
TEB = "timed_elastic_band"
EXPERIMENTAL = {DWA, MPPI, TEB}
CONTROL_DT = .65
HORIZON = 8
MPPI_SAMPLES = 96
MPPI_UPDATES = 4
TEB_KNOTS = 7
TEB_EVALUATIONS = 24


def _count(counters, name, n=1):
    counters[name] = counters.get(name, 0) + int(n)


def _wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def _norm(x):
    return np.linalg.norm(x, axis=-1)


@dataclass
class Model:
    request: object
    counters: dict

    def __post_init__(self):
        r = self.request
        self.ticket = r.ticket
        self.walk = r.ticket.source.mode is Mode.WALK
        self.start = np.array(r.ticket.source.xyz())
        self.goal = np.array(r.ticket.target.xyz())
        self.yaw = r.ticket.source.yaw_rad
        c = r.capabilities
        mode = r.ticket.source.mode
        self.speed = c.speed(mode) or 0.
        self.accel = c.acceleration(mode) or 0.
        self.omega = c.yaw_rate(mode) or 0.
        body = c.robot_geometry
        self.radius = (body.rolling if self.walk else body.flying).horizontal_radius_m if body else c.radius(mode)
        self.margin = max(r.evidence.localization_sigma_m) + r.evidence.obstacle_uncertainty_m
        self.obstacles = (*r.evidence.observed_obstacles, *r.evidence.unknown_regions)
        self.box_low = np.array([b.low for b in self.obstacles], dtype=float)
        self.box_high = np.array([b.high for b in self.obstacles], dtype=float)
        self.tracks = r.evidence.dynamic_tracks

    def time_floor(self, diff, yaw_diff):
        lengths = _norm(diff)
        movement_time = np.maximum(lengths / self.speed, 2. * np.sqrt(lengths / self.accel))
        turn_time = np.abs(yaw_diff) / self.omega if self.omega else 0.
        return np.maximum(.05, np.maximum(movement_time, turn_time))

    def clearance_penalty(self, positions, elapsed):
        """A smooth-ish rollout objective. The actual swept oracle is independent."""
        count = positions.size // 3
        if self.obstacles:
            below = self.box_low - positions[..., None, :]
            above = positions[..., None, :] - self.box_high
            separation = np.maximum(below, above)
            distances = _norm(np.maximum(separation, 0.)) + np.minimum(0., np.max(separation, axis=-1))
            terms = np.maximum(0., self.radius + self.margin + .10 - distances)
            _count(self.counters, "objective_obstacle_terms", count * len(self.obstacles))
        else:
            terms = np.empty(positions.shape[:-1] + (0,))
        if self.tracks:
            origins = np.array([t.position for t in self.tracks])
            velocities = np.array([t.velocity_mps for t in self.tracks])
            times = elapsed[..., None] + self.request.evidence.sensor_tick
            ages = times - np.array([t.observed_at_tick for t in self.tracks])
            center = origins + ages[..., None] * velocities
            uncertainty = np.array([t.uncertainty_m + t.radius_m for t in self.tracks])
            uncertainty = (uncertainty + np.maximum(0., ages)
                           * np.array([t.velocity_uncertainty_mps for t in self.tracks])
                           + .5 * np.maximum(0., ages)**2
                           * np.array([t.acceleration_uncertainty_mps2 for t in self.tracks]))
            dynamic = np.maximum(0., self.radius + self.margin + .12 + uncertainty - _norm(positions[..., None, :] - center))
            _count(self.counters, "objective_dynamic_terms", count * len(self.tracks))
            return np.concatenate([terms, dynamic], axis=-1)
        return terms

    def make_trajectory(self, xyz, yaws, durations, *, finish=False):
        if len(durations) == 0 or not np.all(np.isfinite(xyz)) or not np.all(np.isfinite(durations)):
            return None
        poses = [self.ticket.source]
        moves = []
        kept = []
        for point, yaw, duration in zip(xyz[1:], yaws[1:], durations):
            p = Pose(*map(float, point), float(_wrap(yaw)), self.ticket.source.mode)
            if math.dist(poses[-1].xyz(), p.xyz()) < 1e-7:
                if abs(float(_wrap(p.yaw_rad - poses[-1].yaw_rad))) < 1e-7:
                    continue
                if not self.request.capabilities.can_rotate:
                    return None
                movement = Movement.ROTATE
            else:
                movement = Movement.FORWARD if self.walk else Movement.FLY
            poses.append(p)
            kept.append(float(duration))
            moves.append(movement)
        if not kept:
            return None
        if finish:
            poses[-1] = self.ticket.target
        return Trajectory(tuple(poses), tuple(kept), tuple(moves), self.ticket)


def _take_step(model, velocity, yaw, control):
    accel = model.accel
    if model.walk:
        next_speed = np.clip(velocity + CONTROL_DT * accel * control[:, 0], 0., model.speed)
        omega = model.omega * control[:, 1]
        mid = yaw + .5 * CONTROL_DT * omega
        next_yaw = yaw + CONTROL_DT * omega
        distance = .5 * (velocity + next_speed) * CONTROL_DT
        increment = distance[:, None] * np.stack((np.cos(mid), np.sin(mid), np.zeros(len(mid))), axis=-1)
        return next_speed, next_yaw, increment
    acceleration = control * accel / np.maximum(1., _norm(control))[:, None]
    updated = velocity + CONTROL_DT * acceleration
    next_velocity = updated * np.minimum(1., model.speed / np.maximum(1e-12, _norm(updated)))[:, None]
    return next_velocity, yaw, .5 * (velocity + next_velocity) * CONTROL_DT


def _rollouts(model, controls):
    samples, steps, _ = controls.shape
    xyz = np.empty((samples, steps + 1, 3))
    yaws = np.empty((samples, steps + 1))
    xyz[:, 0], yaws[:, 0] = model.start, model.yaw
    speed = np.zeros(samples) if model.walk else np.zeros((samples, 3))
    for i in range(steps):
        speed, yaws[:, i+1], delta = _take_step(model, speed, yaws[:, i], controls[:, i])
        xyz[:, i+1] = xyz[:, i] + delta
    durations = model.time_floor(np.diff(xyz, axis=1), _wrap(np.diff(yaws, axis=1)))
    times = np.column_stack((np.zeros(samples), np.cumsum(durations, axis=1)))
    separation = model.clearance_penalty((xyz[:, 1:] + xyz[:, :-1]) * .5,
                                         (times[:, 1:] + times[:, :-1]) * .5)
    depth = model.clearance_penalty(xyz[:, 1:], times[:, 1:])
    penalty = (separation**2 + depth**2).sum(axis=(1, 2))
    distances = _norm(xyz[:, 1:] - model.goal)
    cost = 7. * distances[:, -1] + .18 * distances.sum(axis=1)
    cost += 190. * penalty + .12 * durations.sum(axis=1) + .08 * (controls**2).sum(axis=(1, 2))
    _count(model.counters, "control_rollouts", samples)
    _count(model.counters, "control_rollout_steps", samples * steps)
    return cost, xyz, yaws, durations


def _prefix(model, xyz, yaw, dts, *, steps):
    # Stops and hovers remain contingent on the fixture's capability snapshot.
    if math.dist(xyz[0], xyz[steps]) < .04:
        return None
    return model.make_trajectory(xyz[:steps+1], yaw[:steps+1], dts[:steps])


def dynamic_window(model):
    """Sample velocities reachable from the fixture's confirmed stopped state."""
    from itertools import product

    if model.walk:
        points = np.array(list(product((.25, .5, .75, 1.), np.linspace(-1., 1., 9))))
    else:
        points = np.array(list(product((-1., 0., 1.), repeat=3)))
        points = points[_norm(points) > 0.]
        points = (points / _norm(points)[:, None])
        points = np.vstack((points, .5 * points))
    # Apply the sampled reachable velocity for the rest of the horizon.
    # The first acceleration sample moves from zero to that velocity.
    controls = np.zeros((len(points), 5, points.shape[1]))
    controls[:, 0] = points
    if model.walk:
        controls[:, 1:, 1] = points[:, 1, None]
    cost, xyz, yaw, dts = _rollouts(model, controls)
    _count(model.counters, "dwa_velocity_samples", len(points))
    for i in np.argsort(cost, kind="stable"):
        prefix = _prefix(model, xyz[i], yaw[i], dts[i], steps=3)
        if prefix is not None:
            return [prefix]
    return []


def mppi(model):
    """Information-theoretic cost-weighted updates of noisy control sequences."""
    ticket = model.ticket
    key = f"{model.request.master_seed}|{ticket.graph_id}|{ticket.map_revision}|{ticket.execution_id}|mppi"
    seed = int.from_bytes(hashlib.sha256(key.encode()).digest()[:8], "big")
    rng = np.random.default_rng(seed)
    temperature, sigma = 1.2, .55
    dim = 2 if model.walk else 3
    nominal = np.zeros((HORIZON, dim))
    delta = model.goal - model.start
    if model.walk:
        nominal[:2, 0] = .65
        nominal[:2, 1] = np.clip(float(_wrap(math.atan2(delta[1], delta[0]) - model.yaw)), -1., 1.)
    else:
        nominal[:2] = .65 * delta / max(1e-9, _norm(delta))
    for _ in range(MPPI_UPDATES):
        noise = rng.normal(0., sigma, size=(MPPI_SAMPLES, HORIZON, dim))
        samples = np.clip(nominal + noise, -1., 1.)
        perturbations = samples - nominal
        cost, _, _, _ = _rollouts(model, samples)
        cost += temperature / sigma**2 * (nominal * perturbations).sum(axis=(1, 2))
        weights = np.exp(-(cost - cost.min()) / temperature)
        weights /= weights.sum()
        nominal = np.clip(nominal + np.einsum("i,ijk->jk", weights, perturbations), -1., 1.)
        _count(model.counters, "mppi_updates")
        _count(model.counters, "mppi_weighted_samples", len(weights))
    _, xyz, yaw, dts = _rollouts(model, nominal[None, ...])
    candidate = _prefix(model, xyz[0], yaw[0], dts[0], steps=3)
    return [candidate] if candidate is not None else []


def timed_elastic_band(model):
    """Optimize the band pose vertices and positive interval vertices together."""
    goal = model.ticket.target
    base = np.linspace(model.start, model.goal, TEB_KNOTS)
    delta = model.goal - model.start
    normal = np.array([-delta[1], delta[0], 0.])
    normal /= max(1e-9, _norm(normal))
    width = 2 if model.walk else 3
    k = TEB_KNOTS - 2
    bend = np.sin(np.linspace(0., math.pi, TEB_KNOTS))
    end_yaw = model.yaw + float(_wrap(goal.yaw_rad - model.yaw))

    def unpack(x):
        points = base.copy()
        points[1:-1, :width] = x[:k * width].reshape(k, width)
        angles = np.r_[model.yaw, x[k * width:k * (width + 1)], end_yaw]
        return points, angles, x[k * (width + 1):]

    def residual(x):
        _count(model.counters, "teb_residual_calls")
        p, angles, intervals = unpack(x)
        u = np.diff(p, axis=0)
        yaw_delta = _wrap(np.diff(angles))
        elapsed = np.r_[0., np.cumsum(intervals)]
        velocity = u / intervals[:, None]
        mid_yaw = angles[:-1] + .5 * yaw_delta
        clearance = model.clearance_penalty((p[:-1] + p[1:]) * .5, (elapsed[:-1] + elapsed[1:]) * .5)
        at_knots = model.clearance_penalty(p, elapsed)
        minimum = model.time_floor(u, yaw_delta)
        terms = [
            .35 * intervals,
            .45 * np.diff(u, axis=0).ravel(),
            .35 * np.diff(velocity, axis=0).ravel(),
            18. * np.maximum(0., minimum + .005 - intervals),
            30. * clearance.ravel(),
            30. * at_knots.ravel(),
        ]
        if model.walk:
            lateral = -np.sin(mid_yaw)*u[:, 0] + np.cos(mid_yaw)*u[:, 1]
            forward = np.cos(mid_yaw)*u[:, 0] + np.sin(mid_yaw)*u[:, 1]
            terms.extend([4. * lateral, 7. * np.minimum(0., forward)])
        return np.concatenate(terms)

    result = []
    seed_offsets = [(0., normal), (-1.1, normal), (1.1, normal)]
    if not model.walk:
        seed_offsets += [(-.85, np.array([0., 0., 1.])), (.85, np.array([0., 0., 1.]))]
    for offset, direction in seed_offsets:
        p = base + offset * bend[:, None] * direction
        angles = np.linspace(model.yaw, end_yaw, TEB_KNOTS)
        if model.walk:
            tangents = p[2:] - p[:-2]
            angles[1:-1] = model.yaw + _wrap(np.arctan2(tangents[:, 1], tangents[:, 0]) - model.yaw)
        dt = model.time_floor(np.diff(p, axis=0), _wrap(np.diff(angles))) + .1
        x0 = np.r_[p[1:-1, :width].ravel(), angles[1:-1], dt]
        lower = np.r_[np.full(k * (width + 1), -np.inf), np.full(len(dt), .04)]
        upper = np.full(len(x0), np.inf)
        solved = least_squares(residual, x0, bounds=(lower, upper), max_nfev=TEB_EVALUATIONS)
        p, angles, optimized_dt = unpack(solved.x)
        # Numerical tolerances in the soft constraints cannot waive the provider limit.
        feasible_dt = np.maximum(optimized_dt, model.time_floor(np.diff(p, axis=0), _wrap(np.diff(angles))))
        _count(model.counters, "teb_bands")
        _count(model.counters, "teb_time_vertices", len(optimized_dt))
        _count(model.counters, "teb_intervals_repaired", (feasible_dt > optimized_dt + 1e-7).sum())
        candidate = model.make_trajectory(p, angles, feasible_dt, finish=True)
        if candidate is not None:
            result.append(candidate)
    return result


def generate(name, request, counters):
    model = Model(request, counters)
    if model.speed <= 0. or model.accel <= 0. or model.radius is None:
        _count(counters, "comparison_model_unavailable")
        return []
    if not request.capabilities.can_stop or (not model.walk and not request.capabilities.can_hover):
        _count(counters, "comparison_confirmed_stop_unavailable")
        return []
    if name == DWA:
        return dynamic_window(model)
    if name == MPPI:
        return mppi(model)
    if name == TEB:
        return timed_elastic_band(model)
    raise ValueError(f"unknown experimental generator {name}")
