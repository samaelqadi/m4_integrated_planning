"""Independent checks for heading lattice records and directed endpoint links."""

from collections import defaultdict
from functools import lru_cache
from itertools import combinations, pairwise
import math

from scipy.spatial import cKDTree

from .analytic_geometry import Box, segment_box_distance
from .graph import MovementType, NodeMode
from .heading_lattice import HeadingAttachment, HeadingAttachmentStep, HeadingEdge, HeadingMotion
from .heading_validation import HeadingGroundState
from .mission1_oracle import _contact_interval, _lerp, motion_verdict
from .world import Occupancy


def _xyz(state):
    return state.x_m, state.y_m, state.z_m


def _raster_reason(world, config, a, b):
    grid = world.geometry
    origin = grid.origin_x_m, grid.origin_y_m
    res = grid.resolution_m
    counts = grid.cols, grid.rows
    radius = config.footprint_radius_m
    if any(v < lo + radius - 1e-9 or v > lo + n*res - radius + 1e-9
           for point in (a,b) for v,lo,n in zip(point[:2],origin,counts)):
        return "outside_bounds"

    def height(pt):
        x,y = (math.floor((v-lo)/res) for v,lo in zip(pt,origin))
        return float(world.elevation_m[y,x]) if 0 <= x < counts[0] and 0 <= y < counts[1] else math.nan

    bounds = [range(max(0, math.floor((min(u,v)-r-lo)/res)-1),
                    min(n, math.floor((max(u,v)+r-lo)/res)+2))
              for u,v,lo,n,r in zip(a[:2],b[:2],origin,counts,(radius,radius))]
    touched = []
    for col in bounds[0]:
        for row in bounds[1]:
            x,y = origin[0]+col*res,origin[1]+row*res
            box = Box((x,y),(x+res,y+res))
            if segment_box_distance(a[:2],b[:2],box) > radius+1e-9:
                continue
            code = world.occupancy[row,col]
            if code != Occupancy.FREE:
                return "unknown" if code == Occupancy.UNKNOWN else "occupied"
            z = float(world.elevation_m[row,col])
            if not math.isfinite(z):
                return "missing_elevation"
            touched.append((box,z))
    if any(not math.isclose(pt[2],height(pt[:2]),abs_tol=1e-9,rel_tol=0) for pt in (a,b)):
        return "height_mismatch"
    heights = [z for _,z in touched]
    if max(heights)-min(heights) > config.max_support_variation_m:
        contacts = [(_contact_interval(a[:2],b[:2],box,radius),z) for box,z in touched]
        for ((lo,hi),z),((lo2,hi2),z2) in combinations(contacts,2):
            if abs(z-z2) > config.max_support_variation_m and max(lo,lo2) <= min(hi,hi2):
                return "uneven_support"
    if max(heights)-min(heights) <= config.max_step_height_m:
        return None
    cuts = {0.0,1.0}
    for i,(lo,n) in enumerate(zip(origin,counts)):
        if a[i] != b[i]:
            cuts.update(t for j in range(1,n)
                        if 0 < (t := (lo+j*res-a[i])/(b[i]-a[i])) < 1)
    cuts = sorted(cuts)
    centres = [a[2], *(height(_lerp(a[:2],b[:2],(lo+hi)/2)) for lo,hi in zip(cuts,cuts[1:])), b[2]]
    if any(abs(z-z2) > config.max_step_height_m+1e-12 for z,z2 in zip(centres,centres[1:])):
        return "step_limit"
    return None


def _motion_reason(source, target, motion, max_turn, *, min_turn=1e-9):
    if not isinstance(source, HeadingGroundState) or not isinstance(target, HeadingGroundState):
        return "invalid motion endpoint"
    a,b = _xyz(source),_xyz(target)
    if not all(math.isfinite(v) for v in (*a, *b, source.yaw_rad, target.yaw_rad)):
        return "non-finite pose"
    turn = math.atan2(math.sin(target.yaw_rad-source.yaw_rad), math.cos(target.yaw_rad-source.yaw_rad))
    if source.mode is not NodeMode.WALK or target.mode is not NodeMode.WALK:
        return "wrong mode"
    if motion is None:
        return None if a == b and abs(turn) <= 1e-9 else "non-identical alias"
    if motion is HeadingMotion.ROTATE:
        return None if a == b and min_turn < abs(turn) <= max_turn+1e-9 else "invalid in-place turn"
    dx,dy = b[0]-a[0],b[1]-a[1]
    ux,uy = math.cos(source.yaw_rad),math.sin(source.yaw_rad)
    if (motion is not HeadingMotion.FORWARD or abs(turn)>1e-9 or dx*ux+dy*uy <= 0
            or abs(dx*uy-dy*ux) > 1e-9*math.hypot(dx,dy)):
        return "invalid forward alignment"
    return None


def _safety_xyz(environment, world, config, a, b):
    physical = motion_verdict(environment, MovementType.WALK, a,b)
    raster = _raster_reason(world,config,a,b)
    return physical or (("raster",raster) if raster else None)


def _safety(environment, world, config, source, target):
    return _safety_xyz(environment, world, config, _xyz(source), _xyz(target))


def snapshot_safety(environment, world):
    """Reuse ordered XYZ verdicts within one immutable audit snapshot."""
    from dataclasses import replace

    @lru_cache(maxsize=65536)
    def check(config, a, b):
        return _safety_xyz(environment, world, config, a, b)

    @lru_cache(maxsize=16)
    def physical_config(config):
        # Stride does not participate in either swept-footprint oracle.
        return replace(config, node_stride_cells=1)

    def validate(env, raster, config, source, target):
        if env is not environment or raster is not world:
            raise ValueError("audit cache cannot cross snapshots")
        return check(physical_config(config), _xyz(source), _xyz(target))

    return validate


def audit_attachment(environment, world, lattice, endpoint, link, *, outgoing, max_distance_m, safety=_safety):
    if not isinstance(link, HeadingAttachment) or not isinstance(endpoint, HeadingGroundState):
        return "structure", "invalid attachment record or endpoint"
    state = lattice.states.get(link.node_id)
    if not isinstance(state, HeadingGroundState):
        return "structure", "missing or invalid attachment node"
    source,target = (endpoint,state) if outgoing else (state,endpoint)
    if (not math.isfinite(max_distance_m) or max_distance_m < 0
            or math.dist(_xyz(source), _xyz(target)) > max_distance_m):
        return "structure", "attachment exceeds distance cap"
    if not isinstance(link.steps, tuple) or any(not isinstance(step, HeadingAttachmentStep) for step in link.steps):
        return "structure", "invalid attachment sequence"
    if not link.steps:
        if reason := _motion_reason(source, target, link.motion, math.pi):
            return "structure", reason
        return safety(environment, world, lattice.config, source, target)

    rotate, forward = HeadingMotion.ROTATE, HeadingMotion.FORWARD
    motions = tuple(step.motion for step in link.steps)
    if (link.motion is not None or any(m is not rotate and m is not forward for m in motions)
            or motions not in ((rotate, forward), (forward, rotate), (rotate, forward, rotate))):
        return "structure", "invalid attachment sequence"
    pose = source
    for step in link.steps:
        if step.source != pose:
            return "structure", "discontinuous attachment sequence"
        if reason := _motion_reason(step.source, step.target, step.motion, math.pi):
            return "structure", reason
        if reason := safety(environment, world, lattice.config, step.source, step.target):
            return reason
        pose = step.target
    if pose != target:
        return "structure", "incorrect attachment destination"
    return None


def audit_heading_graph(environment, world, lattice, *, safety=_safety):
    findings = []
    turn_step = math.tau/lattice.headings
    grid = world.geometry
    res = grid.resolution_m*lattice.config.node_stride_cells

    def record(kind, node_id, result):
        if result:
            findings.append({"id":node_id,"record":kind,"category":result[0],"reason":result[1]})

    if lattice.states.keys() != lattice.outgoing.keys():
        record("heading_graph",None,("structure","adjacency keys do not match states"))
    positions = {(s.x_m,s.y_m) for s in lattice.states.values()}
    for node_id,source in lattice.states.items():
        if not all(math.isfinite(v) for v in (*_xyz(source), source.yaw_rad)):
            record("heading_node", node_id, ("structure", "non-finite pose"))
            continue
        fractions = [(coordinate - origin - grid.resolution_m * (phase + .5)) / res
                     for coordinate, origin, phase in
                     zip(_xyz(source)[:2], (grid.origin_x_m, grid.origin_y_m), lattice.phase_cells[::-1])]
        heading_bin = source.yaw_rad / turn_step
        if any(abs(v-round(v)) > 1e-9 for v in (*fractions,heading_bin)):
            record("heading_node",node_id,("structure","off-lattice position or yaw"))
        record("heading_node",node_id,safety(environment,world,lattice.config,source,source))
        seen = set()
        for edge in lattice.outgoing.get(node_id,()):
            target = lattice.states.get(edge.target_id)
            if target is None or edge.target_id in seen:
                record("heading_edge",node_id,("structure","missing destination or duplicate edge"))
                continue
            seen.add(edge.target_id)
            reason = _motion_reason(source,target,edge.motion,turn_step)
            if not reason and edge.motion is HeadingMotion.ROTATE:
                delta = math.remainder(target.yaw_rad-source.yaw_rad,math.tau)
                if edge.length_m != 0 or not math.isclose(delta,edge.turn_rad,abs_tol=1e-9) or not math.isclose(abs(delta),turn_step,abs_tol=1e-9):
                    reason = "rotation feature or non-adjacent bins"
            elif not reason:
                dx,dy = target.x_m-source.x_m,target.y_m-source.y_m
                if (edge.motion is not HeadingMotion.FORWARD or edge.turn_rad != 0
                        or not math.isclose(max(abs(dx),abs(dy)),res,abs_tol=1e-9)
                        or not math.isclose(edge.length_m,math.dist(_xyz(source),_xyz(target)),abs_tol=1e-9)):
                    reason = "translation feature or wrong stride"
                elif abs(dx) > 1e-9 and abs(dy) > 1e-9:
                    if not ((source.x_m,target.y_m) in positions and (target.x_m,source.y_m) in positions):
                        reason = "diagonal corner positions missing"
            record("heading_edge",node_id,("structure",reason) if reason else
                   safety(environment,world,lattice.config,source,target))
    return findings


def audit_heading_prm(environment, world, build, *, safety=_safety):
    """Check sampled heading records and swept motions without the production validator."""
    findings = []

    def record(kind, node_id, category, reason):
        findings.append({"id": node_id, "record": kind, "category": category, "reason": reason})

    if build.states.keys() != build.outgoing.keys():
        record("heading_graph", None, "structure", "adjacency keys do not match states")
    positions = {_xyz(p): p.id for p in build.positions}
    groups = defaultdict(set)
    valid = {}
    seen_states = set()
    rotations = set()
    forwards = set()
    for node_id, pose in build.states.items():
        if (not isinstance(pose, HeadingGroundState) or pose.mode is not NodeMode.WALK
                or not all(math.isfinite(v) for v in (*_xyz(pose), pose.yaw_rad))
                or not -math.pi <= pose.yaw_rad < math.pi):
            record("heading_node", node_id, "structure", "invalid sampled heading state")
            continue
        xyz = _xyz(pose)
        if xyz not in positions or pose in seen_states:
            record("heading_node", node_id, "structure", "unknown position or duplicate heading state")
            continue
        seen_states.add(pose)
        valid[node_id] = pose
        groups[xyz].add(node_id)
        if reason := safety(environment, world, build.config, pose, pose):
            record("heading_node", node_id, *reason)
    if groups.keys() != positions.keys() or len(positions) != len(build.positions):
        record("heading_graph", None, "structure", "sampled positions do not match heading states")

    for node_id, source in valid.items():
        seen_targets = set()
        arcs = build.outgoing.get(node_id, ())
        if not isinstance(arcs, tuple):
            record("heading_node", node_id, "structure", "invalid outgoing edge collection")
            continue
        for edge in arcs:
            if (not isinstance(edge, HeadingEdge) or type(edge.target_id) is not int or edge.target_id not in valid
                    or edge.target_id in seen_targets or not all(math.isfinite(v) for v in (edge.length_m, edge.turn_rad))
                    or (edge.motion is not HeadingMotion.ROTATE and edge.motion is not HeadingMotion.FORWARD)):
                record("heading_edge", node_id, "structure", "invalid edge record, destination or duplicate edge")
                continue
            seen_targets.add(edge.target_id)
            target = valid[edge.target_id]
            reason = _motion_reason(source, target, edge.motion, math.pi, min_turn=0.0)
            if not reason and edge.motion is HeadingMotion.FORWARD:
                length = math.dist(_xyz(source), _xyz(target))
                if (edge.turn_rad != 0 or edge.length_m <= 0 or source.yaw_rad != target.yaw_rad
                        or length > build.settings.walk_neighbor_radius_m
                        or not math.isclose(edge.length_m, length, rel_tol=0, abs_tol=1e-9)):
                    reason = "invalid forward length, rotation or radius"
                arc = positions[_xyz(source)], positions[_xyz(target)]
                if arc in forwards:
                    reason = "duplicate physical forward connection"
                forwards.add(arc)
            elif not reason:
                raw = target.yaw_rad - source.yaw_rad
                turn = (math.fsum((target.yaw_rad, -source.yaw_rad, -math.copysign(math.tau, raw)))
                        if abs(raw) > math.pi else raw)
                if (edge.length_m != 0 or edge.turn_rad == 0
                        or not math.isclose(edge.turn_rad, turn, rel_tol=1e-9, abs_tol=0)):
                    reason = "invalid rotation feature"
                rotations.add((node_id, edge.target_id))
            if reason:
                record("heading_edge", node_id, "structure", reason)
            elif verdict := safety(environment, world, build.config, source, target):
                record("heading_edge", node_id, *verdict)

    accepted = [(motion.source_id, motion.target_id) for motion in build.walk_motions if motion.valid]
    if forwards != set(accepted) or len(forwards) != len(accepted):
        record("heading_graph", None, "structure", "forward edges do not match accepted physical checks")
    expected_rotations = set()
    for members in groups.values():
        ordered = sorted(members, key=lambda i: valid[i].yaw_rad)
        adjacent = list(pairwise(ordered))
        if len(ordered) > 2:
            adjacent.append((ordered[-1], ordered[0]))
        for a, b in adjacent:
            u, v = valid[a].yaw_rad, valid[b].yaw_rad
            gap = v - u if v > u else math.fsum((v, -u, math.tau))
            if len(ordered) <= 2 or gap < math.pi:
                expected_rotations.update(((a, b), (b, a)))
    if rotations != expected_rotations:
        record("heading_graph", None, "structure", "missing or extra adjacent-bearing rotations")
    return findings

def audit_prm_candidate_policy(environment, world, build, *, safety=_safety):
    """Enumerate XYZ neighbors independently and replay the per-source stop rule."""
    settings = build.settings
    positions = {point.id: point for point in build.positions}
    observed = defaultdict(list)
    for check in build.walk_motions:
        observed[check.source_id].append((check.target_id, check.valid))
    findings = []
    k, budget = settings.walk_max_candidate_neighbors, settings.walk_candidate_check_budget
    nearest_first = k is not None or budget is not None
    ids = list(positions)
    cap = settings.walk_neighbor_radius_m
    neighborhoods = (cKDTree([_xyz(positions[i]) for i in ids]).query_ball_point(
        [_xyz(positions[i]) for i in ids], cap + max(1e-12, cap * 1e-12)) if ids else [])
    for source_id, indices in zip(ids, neighborhoods, strict=True):
        source = positions[source_id]
        neighbors = [(distance, target_id) for index in indices
                     if (target_id := ids[index]) != source_id
                     and (distance := math.dist(_xyz(source), _xyz(positions[target_id]))) <= cap]
        if nearest_first:
            neighbors.sort()
        expected = []
        valid_count = 0
        for _, target_id in neighbors[:budget]:
            if k is not None and (valid_count if settings.walk_backfill else len(expected)) == k:
                break
            valid = safety(environment, world, build.config, source, positions[target_id]) is None
            expected.append((target_id, valid))
            valid_count += valid
        actual = observed.pop(source_id, [])
        if (actual if nearest_first else sorted(actual)) != (expected if nearest_first else sorted(expected)):
            findings.append({"id": source_id, "record": "candidate_policy", "category": "policy",
                             "reason": "independent XYZ candidates, validation or stop rule disagree",
                             "expected": expected, "actual": actual})
    for source_id in observed:
        findings.append({"id": source_id, "record": "candidate_policy", "category": "policy",
                         "reason": "unknown physical source"})
    return findings


def audit_lattice_candidate_policy(environment, world, build, *, safety=_safety):
    """Reconstruct stride candidates from occupied lattice positions and their bearings."""
    grid = world.geometry
    by_cell_yaw = {(*grid.xy_to_cell(p.x_m, p.y_m), p.yaw_rad): i for i, p in build.states.items()}
    cells = {key[:2] for key in by_cell_yaw}
    stride = build.config.node_stride_cells
    yaw_list = tuple(HeadingGroundState(0., 0., 0., k * math.tau / build.headings).yaw_rad
                     for k in range(build.headings))
    expected_poses = set()
    for row in range(build.phase_cells[0], grid.rows, stride):
        for col in range(build.phase_cells[1], grid.cols, stride):
            z = float(world.elevation_m[row, col])
            if not math.isfinite(z):
                continue
            pose = HeadingGroundState(*grid.cell_to_xy(row, col), z, 0.)
            if safety(environment, world, build.config, pose, pose) is None:
                expected_poses.update((row, col, yaw) for yaw in yaw_list)
    if (len(cells) != build.physical_positions or len(by_cell_yaw) != len(build.states)
            or set(by_cell_yaw) != expected_poses):
        return [{"id": None, "record": "candidate_policy", "category": "policy",
                 "reason": "lattice cells or heading bins incomplete",
                 "missing_count": len(expected_poses - set(by_cell_yaw)),
                 "extra_count": len(set(by_cell_yaw) - expected_poses)}]
    for (row, col, yaw), source in by_cell_yaw.items():
        k = yaw_list.index(yaw)
        expected_turns = {by_cell_yaw[row, col, yaw_list[(k + offset) % build.headings]] for offset in (-1, 1)}
        actual_turns = {edge.target_id for edge in build.outgoing[source] if edge.motion is HeadingMotion.ROTATE}
        if actual_turns != expected_turns:
            return [{"id": source, "record": "candidate_policy", "category": "policy",
                     "reason": "lattice adjacent-bin turns incomplete"}]
    expected = set()
    checks = 0
    stride = build.config.node_stride_cells
    for (row, col, yaw), source in by_cell_yaw.items():
        dr, dc = round(math.sin(yaw)) * stride, round(math.cos(yaw)) * stride
        target = by_cell_yaw.get((row + dr, col + dc, yaw))
        if target is None or (dr and dc and ((row + dr, col) not in cells or (row, col + dc) not in cells)):
            continue
        checks += 1
        if safety(environment, world, build.config, build.states[source], build.states[target]) is None:
            expected.add((source, target))
    actual = {(source, edge.target_id) for source, edges in build.outgoing.items() for edge in edges
              if edge.motion is HeadingMotion.FORWARD}
    if checks == build.forward_candidate_checks and actual == expected:
        return []
    return [{"id": None, "record": "candidate_policy", "category": "policy",
             "reason": "independent stride candidates or validation disagree",
             "expected_checks": checks, "actual_checks": build.forward_candidate_checks,
             "missing": sorted(expected - actual), "extra": sorted(actual - expected)}]
