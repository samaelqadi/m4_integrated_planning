"""Independent simulation oracle, intentionally separate from planner geometry."""
from __future__ import annotations

import math

from .contracts import BodyEnvelope, Box, Capabilities, DynamicTrack, Mode, Movement, Pose


def _distance_point_box(point, box: Box):
    total=0.0
    for value,lo,hi in zip(point,box.low,box.high):
        gap=lo-value if value<lo else value-hi if value>hi else 0.0
        total += gap*gap
    return math.sqrt(total)


def _segment_box_distance(a,b,box):
    """Independent convex minimization by golden-section search."""
    def value(t):
        p=tuple(x+t*(y-x) for x,y in zip(a,b))
        return _distance_point_box(p,box)
    left,right=0.0,1.0
    ratio=(math.sqrt(5.0)-1.0)/2.0
    x1=right-ratio*(right-left); x2=left+ratio*(right-left)
    f1,f2=value(x1),value(x2)
    for _ in range(72):
        if f1>f2:
            left=x1; x1=x2; f1=f2
            x2=left+ratio*(right-left); f2=value(x2)
        else:
            right=x2; x2=x1; f2=f1
            x1=right-ratio*(right-left); f1=value(x1)
    return min(value(0.0),value(1.0),f1,f2)


def _relative_segment_min(a,b,p0,p1):
    """Distance to a moving point in relative coordinates."""
    r0=tuple(x-y for x,y in zip(a,p0))
    rd=tuple((y-x)-(q-p) for x,y,p,q in zip(a,b,p0,p1))
    den=sum(x*x for x in rd)
    t=0.0 if den==0 else min(1.0,max(0.0,-sum(x*y for x,y in zip(r0,rd))/den))
    return math.sqrt(sum((x+t*y)**2 for x,y in zip(r0,rd)))


def _pose_at(a: Pose, b: Pose, turn: float, fraction: float):
    origin = tuple(x + fraction * (y - x) for x, y in zip(a.xyz(), b.xyz()))
    yaw = a.yaw_rad + fraction * turn
    return origin, math.cos(yaw), math.sin(yaw)


def _static_separation(body: BodyEnvelope, origin, cosine, sine, obstacle: Box):
    """Signed separating-axis gap for the two boxes at one pose."""
    bx, by, bz = ((lo + hi) / 2 for lo, hi in zip(body.low_m, body.high_m))
    lx, ly, lz = ((hi - lo) / 2 for lo, hi in zip(body.low_m, body.high_m))
    hx, hy, hz = ((hi - lo) / 2 for lo, hi in zip(obstacle.low, obstacle.high))
    ox, oy, oz = ((lo + hi) / 2 - p for lo, hi, p in
                  zip(obstacle.low, obstacle.high, origin))
    dx, dy, dz = ox - (bx*cosine - by*sine), oy - (bx*sine + by*cosine), oz - bz
    c, s = abs(cosine), abs(sine)
    return max(abs(dx) - (hx + lx*c + ly*s),
               abs(dy) - (hy + lx*s + ly*c),
               abs(dx*cosine + dy*sine) - (lx + hx*c + hy*s),
               abs(dy*cosine - dx*sine) - (ly + hx*s + hy*c),
               abs(dz) - (lz + hz))


def _continuous_clearance(gap_at, rate, left, right, counters):
    """Certify an interval using motion bounds, or narrow it around contact."""
    unresolved = False
    pending = [(left, right, 0)]
    while pending:
        lo, hi, depth = pending.pop()
        mid = (lo + hi) / 2
        counters["envelope_oracle_intervals"] += 1
        gap = gap_at(mid)
        if gap <= 1e-10:
            return "CONTACT"
        if gap > rate * (hi - lo) / 2 + 1e-10:
            continue
        if depth == 12:
            unresolved = True
        else:
            pending.append((mid, hi, depth + 1))
            pending.append((lo, mid, depth + 1))
    return "UNVERIFIED" if unresolved else "CLEAR"


class MissionOracle:
    """Ground truth is held only by the simulator/oracle; planners never receive it."""
    def __init__(self, obstacles: tuple[Box,...], dynamic_truth: tuple[DynamicTrack,...],
                 capabilities: Capabilities):
        self.obstacles=obstacles
        self.dynamic_truth=dynamic_truth
        self.capabilities=capabilities
        self.counters={"segments_checked":0,"static_volume_checks":0,
                       "dynamic_volume_checks":0,"collisions":0,
                       "mission_completion_checks":0,"mission_goals_checked":0,
                       "mission_goals_missing":0}

    def audit(self, poses: tuple[Pose,...], *, start_tick: float=0.0,
              durations: tuple[float,...] | None=None,
              movements: tuple[Movement,...] | None=None):
        segment_count = max(0, len(poses) - 1)
        if durations is None:
            durations = (1.0,) * segment_count
        if len(durations) != segment_count or any(
                not math.isfinite(duration) or duration <= 0 for duration in durations):
            raise ValueError("oracle requires one positive finite duration per segment")
        if not math.isfinite(start_tick) or start_tick < 0:
            raise ValueError("oracle start tick must be finite and nonnegative")
        if movements is not None and len(movements) != segment_count:
            raise ValueError("oracle requires one movement per segment")
        collisions=[]
        tick=start_tick
        for i, (a,b,duration) in enumerate(zip(poses,poses[1:],durations)):
            self.counters["segments_checked"]+=1
            if self.capabilities.robot_geometry is not None:
                movement = movements[i] if movements is not None else None
                collisions.extend(self._audit_body(a, b, tick, duration, movement))
                tick += duration
                continue
            radii=[self.capabilities.radius(a.mode) or 0.0,
                   self.capabilities.radius(b.mode) or 0.0]
            radius=max(radii)
            for obstacle in self.obstacles:
                self.counters["static_volume_checks"]+=1
                if _segment_box_distance(a.xyz(),b.xyz(),obstacle) <= radius:
                    collisions.append(("STATIC",obstacle.source_id))
            for track in self.dynamic_truth:
                self.counters["dynamic_volume_checks"]+=1
                active_start=max(tick,float(track.observed_at_tick))
                active_end=min(tick+duration,float(track.valid_through_tick))
                if active_end<active_start:
                    continue
                start_fraction=(active_start-tick)/duration
                end_fraction=(active_end-tick)/duration
                robot_start=tuple(a.xyz()[j]+(b.xyz()[j]-a.xyz()[j])*start_fraction
                                  for j in range(3))
                robot_end=tuple(a.xyz()[j]+(b.xyz()[j]-a.xyz()[j])*end_fraction
                                for j in range(3))
                p0=tuple(track.position[j]+track.velocity_mps[j]*(active_start-track.observed_at_tick)
                         for j in range(3))
                p1=tuple(track.position[j]+track.velocity_mps[j]*(active_end-track.observed_at_tick)
                         for j in range(3))
                if _relative_segment_min(robot_start,robot_end,p0,p1) <= radius+track.radius_m:
                    collisions.append(("DYNAMIC",track.track_id))
            tick += duration
        if collisions:
            self.counters["collisions"] += sum(not event.startswith("UNVERIFIED") for event, _ in collisions)
            unresolved = sum(event.startswith("UNVERIFIED") for event, _ in collisions)
            if unresolved:
                self.counters["unverified_sweeps"] = self.counters.get("unverified_sweeps", 0) + unresolved
        return collisions

    def _audit_body(self, a, b, tick, duration, movement):
        geometry = self.capabilities.robot_geometry
        if movement is Movement.TAKEOFF or (movement is None and a.mode is Mode.WALK and b.mode is Mode.FLY):
            body = geometry.takeoff
        elif movement is Movement.LAND or (movement is None and a.mode is Mode.FLY and b.mode is Mode.WALK):
            body = geometry.land
        else:
            body = geometry.for_mode(a.mode) if a.mode is b.mode else None
        if body is None:
            return [("UNVERIFIED_ENVELOPE", movement.value if movement is not None else "mode change")]
        self.counters.setdefault("envelope_oracle_intervals", 0)
        turn = math.remainder(b.yaw_rad - a.yaw_rad, math.tau)
        angular_rate = abs(turn) * body.horizontal_radius_m
        dx = tuple(y - x for x, y in zip(a.xyz(), b.xyz()))
        failures = []
        for obstacle in self.obstacles:
            self.counters["static_volume_checks"] += 1
            result = _continuous_clearance(
                lambda f: _static_separation(body, *_pose_at(a, b, turn, f), obstacle),
                math.hypot(*dx) + angular_rate, 0., 1., self.counters)
            if result != "CLEAR":
                failures.append(("STATIC" if result == "CONTACT" else "UNVERIFIED_STATIC", obstacle.source_id))
        for track in self.dynamic_truth:
            self.counters["dynamic_volume_checks"] += 1
            lo = max(0., (track.observed_at_tick - tick) / duration)
            hi = min(1., (track.valid_through_tick - tick) / duration)
            if lo > hi:
                continue
            relative = tuple(d - v * duration for d, v in zip(dx, track.velocity_mps))
            local_bounds = Box(body.low_m, body.high_m)

            def dynamic_separation(f):
                origin, c, s = _pose_at(a, b, turn, f)
                x, y, z = (p + v * (tick + f*duration - track.observed_at_tick) - o
                           for p, v, o in zip(track.position, track.velocity_mps, origin))
                return _distance_point_box((c*x + s*y, c*y - s*x, z), local_bounds) - track.radius_m

            result = _continuous_clearance(dynamic_separation, math.hypot(*relative) + angular_rate,
                                           lo, hi, self.counters)
            if result != "CLEAR":
                failures.append(("DYNAMIC" if result == "CONTACT" else "UNVERIFIED_DYNAMIC", track.track_id))
        return failures

    def verify_mission_completion(self, targets: tuple[Pose,...],
                                  confirmed_poses: tuple[Pose,...], *,
                                  tolerance_m: float=1e-6) -> tuple[bool,tuple[int,...]]:
        """Independent route-goal certificate from confirmed provider poses.

        This checks the standalone waypoint task only. It is not a mapless
        exploration-completion claim; integrated exploration uses the Stack's
        separate hidden-truth coverage certificate.
        """
        self.counters["mission_completion_checks"]+=1
        missing=[]
        self.counters["mission_goals_checked"]+=len(targets)
        for index,target in enumerate(targets):
            reached=any(p.mode is target.mode and
                        math.dist(p.xyz(),target.xyz())<=tolerance_m and
                        abs(math.remainder(p.yaw_rad-target.yaw_rad,math.tau))<=tolerance_m
                        for p in confirmed_poses)
            if not reached:
                missing.append(index)
        self.counters["mission_goals_missing"]+=len(missing)
        return (not missing and self.counters["collisions"] == 0
                and self.counters.get("unverified_sweeps", 0) == 0), tuple(missing)

    @staticmethod
    def segment_defect_detected(a: Pose,b: Pose,obstacle: Box,radius: float) -> bool:
        """Test hook: intentionally checks a known bad path without planner code."""
        return _segment_box_distance(a.xyz(),b.xyz(),obstacle) <= radius

