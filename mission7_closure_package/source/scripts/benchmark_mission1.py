"""Reusable Mission 1 smoke runner. Only development fixtures are executed."""

import argparse
from collections import Counter
import csv
import heapq
from dataclasses import asdict, replace
from importlib import metadata
from itertools import product
import json
import math
from pathlib import Path
import platform
from time import perf_counter, process_time
import tracemalloc

from scipy.sparse.csgraph import connected_components, dijkstra

from m4_planning_core.graph import MovementType, NodeMode
from m4_planning_core.heading_lattice import HeadingMotion, build_heading_lattice, heading_attachments
from m4_planning_core.heading_prm import build_heading_prm
from m4_planning_core.heading_reference import (
    audit_attachment, audit_heading_graph, audit_heading_prm, audit_lattice_candidate_policy,
    audit_prm_candidate_policy, snapshot_safety,
)
from m4_planning_core.heading_validation import HeadingGroundState
from m4_planning_core.mission1_environments import AIR_RESOLUTION, GROUND_RESOLUTION, environments
from m4_planning_core.mission1_oracle import audit_records, ground_height, motion_verdict, reference_motion, witness_verdict
from m4_planning_core.multimodal import build_multimodal_graph
from m4_planning_core.mission1_parameters import flight_radius, flight_sample_target
from m4_planning_core.prm_calibration import original_radius, target_accepted_nodes, xyz_calibration_check
from m4_planning_core.prm import PrmBuildConfig, PrmMethod, build_prm_graph
from scripts.audit_stage5_prm import sampling_counts
from scripts.benchmark_stage6_analysis import attachments, sparse_graph
from scripts.benchmark_stage8_knn import retained_graph_bytes


GROUND_PRM_POLICIES = ("radius", "knn", "backfill")
HEADING_PRM = tuple(f"heading_{sampler}_{policy}" for sampler, policy in
                    product(("uniform", "halton"), GROUND_PRM_POLICIES))
GROUND = ("grid", "h4", "h8", *(f"{sampler}_{policy}" for sampler, policy in
          product(("uniform", "halton"), GROUND_PRM_POLICIES)), *HEADING_PRM)
AIR = ("direct", "lattice", *(f"{sampler}_{policy}" for sampler, policy in
       product(("uniform", "halton"), ("radius", "knn", "backfill"))))
MULTIMODAL = ("multimodal_lattice", "multimodal_uniform", "multimodal_halton")
SEEDS = (0, 1, 2, 3, 4)
SMOKE_SEED = 7
ATTEMPTS = 24
EXPECTED_WITNESS = {"feasible": None, "unobserved": "observation",
                    "physical_infeasible": "physical", "blocked_motion": "physical"}


def write_rows(path, rows):
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def planning_rows(fixtures, outcomes):
    """Future run slots. Ranges/budgets require review before optimization."""
    for env in fixtures:
        ground = env.air_truth is None
        flow = [(method, "implemented", True) for method in (*GROUND, *MULTIMODAL)]
        flow += [(f"flight_{method}", "embedded" if method in ("lattice", "uniform_radius", "halton_radius")
                  else "planned", not ground) for method in AIR]
        flow += [(f"combine_{walk}_with_{fly}", "planned", not ground)
                 for walk, fly in product(GROUND, AIR)]
        flow += [("incremental_vs_full", "planned", env.replay is not None)]
        for algorithm, maturity, applicable in flow:
            if algorithm in MULTIMODAL and ground:
                applicable = False
            if algorithm in {"h4", "h8"} or algorithm.startswith("heading_"):
                parameters = "spacing; N; H; heading strategy; primitives; R/K/cap and candidate budget where applicable"
            elif algorithm.startswith("flight_"):
                parameters = "valid observed volume; s3d; N; R; K; cap; local region size; check budget"
            elif algorithm.startswith("combine_") or algorithm in MULTIMODAL:
                parameters = "retained ground+flight settings; contact and staging envelope; transition connections"
            elif algorithm == "incremental_vs_full":
                parameters = "replay; update batch; cache policy; latency and full-regeneration equivalence"
            else:
                parameters = "spacing; N; R; K; cap; backfill check budget where applicable"
            status = ("not_applicable" if not applicable else
                      "held_out" if env.split == "held_out" else outcomes.get((env.name, algorithm), "pending"))
            yield {"environment": env.name, "split": env.split, "family": env.family,
                   "algorithm": algorithm, "implementation": maturity, "status": status,
                   "parameter_axes": parameters, "future_seeds": ",".join(map(str, SEEDS)),
                   "selection_strategy": "fixed and adaptive; joint optimization; matched-budget controls"}


def _ground_settings(env, world, method, seed, options):
    cfg = env.config
    if method in ("h4", "h8"):
        config = replace(cfg, walk=replace(cfg.walk, **options)) if options else cfg
        return config
    if method in ("grid", "multimodal_lattice"):
        return cfg
    backfill = method.endswith("_backfill")
    candidate_limit = 4 if backfill or method.endswith("_knn") else None
    method = PrmMethod.HALTON if "halton" in method else PrmMethod.UNIFORM
    defaults = {"walk_attempts": ATTEMPTS, "fly_attempts": ATTEMPTS if world.airspace is not None else 0,
                "walk_neighbor_radius_m": .8, "walk_max_candidate_neighbors": candidate_limit,
                "walk_backfill": backfill}
    defaults.update(options)
    settings = PrmBuildConfig(walk=cfg.walk, fly_neighbor_radius_m=cfg.fly_neighbor_radius_m,
                              fly_clearance_m=cfg.fly_clearance_m, staging_height_m=cfg.staging_height_m,
                              takeoff=cfg.takeoff, land=cfg.land, seed=seed, **defaults)
    return settings


def _build(env, world, method, seed, options):
    settings = _ground_settings(env, world, method, seed, options)
    if method in ("h4", "h8"):
        return build_heading_lattice(world, settings.walk, headings=int(method[-1])), settings
    if method in ("grid", "multimodal_lattice"):
        return build_multimodal_graph(world, settings), settings
    sampler = PrmMethod.HALTON if "halton" in method else PrmMethod.UNIFORM
    builder = build_heading_prm if method in HEADING_PRM else build_prm_graph
    return builder(world, settings, sampler), settings


def _mode(move, source):
    if move is MovementType.WALK:
        return NodeMode.WALK
    if move is MovementType.FLY:
        return NodeMode.FLY
    return NodeMode.WALK if (move is MovementType.TAKEOFF) == source else NodeMode.FLY


def _lexicographic_predecessors(arcs, source, target, objective):
    # Binary floats have power-of-two denominators. Add the represented
    # primitive metrics exactly so arc grouping and addition order cannot break ties.
    ratios = {arc: [(float(m[0]).as_integer_ratio(), abs(float(m[2])).as_integer_ratio()) for m in motions]
              for arc, motions in arcs.items()}
    distance_den = max((d[1] for group in ratios.values() for d, _ in group), default=1)
    rotation_den = max((r[1] for group in ratios.values() for _, r in group), default=1)
    adjacency = {}
    for (a, b), group in sorted(ratios.items()):
        distance = sum(n * (distance_den // d) for (n, d), _ in group)
        rotation = sum(n * (rotation_den // d) for _, (n, d) in group)
        primary, secondary = (distance, rotation) if objective == "distance" else (rotation, distance)
        adjacency.setdefault(a, []).append((b, primary, secondary, len(group)))
    best = {source: (0, 0, 0)}
    predecessor = {}
    pending = [(best[source], source)]
    while pending:
        score, a = heapq.heappop(pending)
        if score != best[a]:
            continue
        if a == target:
            return predecessor
        for b, primary, secondary, actions in adjacency.get(a, ()):
            next_score = (score[0] + primary, score[1] + secondary, score[2] + actions)
            if b not in best or next_score < best[b]:
                best[b], predecessor[b] = next_score, a
                heapq.heappush(pending, (next_score, b))
    return None


def _measure_route(ids, edges, starts, goals, *, heading=False, objective=None):
    if objective is not None:
        if objective not in ("distance", "rotation"):
            raise ValueError("unknown route objective")
        ids = sorted(ids)
    indices = {value: i for i, value in enumerate(ids)}
    source, target = len(ids), len(ids) + 1
    arcs = {(indices[a], indices[b]): ((length, move, angle),) for a, b, length, move, angle in edges}
    arcs.update({(source, indices[i]): motions for i, motions in starts})
    arcs.update({(indices[i], target): motions for i, motions in goals})
    # Contract temporary chains into arcs while retaining every attachment motion.
    if objective is None:
        matrix = sparse_graph([
            (a, b, len(motions) if heading else motions[0][0]) for (a, b), motions in arcs.items()
        ], target + 1)
        distances, predecessor = dijkstra(matrix, indices=source, directed=True, return_predecessors=True)
        reachable = math.isfinite(distances[target])
    else:
        predecessor = _lexicographic_predecessors(arcs, source, target, objective)
        reachable = predecessor is not None
    if not reachable:
        result = {"reachable": False, "path_length_m": None, "flight_distance_m": None,
                  "rotations": None, "rotation_rad": None, "mode_transitions": None}
        if heading:
            result["actions"] = None
        return result
    route = []
    vertex = target
    while vertex != source:
        previous = int(predecessor[vertex])
        route.extend(arcs[previous, vertex])
        vertex = previous
    result = {"reachable": True, "path_length_m": float(sum(x[0] for x in route)),
              "flight_distance_m": sum(x[0] for x in route if x[1] == "FLY"),
              "rotations": sum(x[1] == "ROTATE" for x in route),
              "rotation_rad": sum(abs(x[2]) for x in route),
              "mode_transitions": sum(x[1] in ("TAKEOFF", "LAND") for x in route)}
    if heading:
        result["actions"] = len(route)
    if objective is not None:
        result["path_length_m"] = math.fsum(m[0] for m in route)
        result["rotation_rad"] = math.fsum(abs(m[2]) for m in route)
    return result


def _verdict(query, result, witness):
    if (witness[0] if witness else None) != EXPECTED_WITNESS[query.expected]:
        return "invalid_fixture_witness"
    if query.expected == "physical_infeasible" and result["reachable"]:
        return "invalid_physical_route"
    if result["reachable"]:
        return "reached" if query.expected == "feasible" else "reached_alternate_observed_route"
    return ("missed_known_feasible" if query.expected == "feasible" else
            "unobserved_witness" if query.expected == "unobserved" else
            "physically_infeasible" if query.expected == "physical_infeasible" else "blocked_witness_no_route_claim")


def _connections(env, world, build, query, heading, findings, audit_times=None, audit_options=None):
    links = []
    for index, outgoing in ((0, True), (-1, False)):
        point = query.waypoints[index]
        if heading:
            a,b = query.waypoints[:2] if outgoing else query.waypoints[-2:]
            pose = HeadingGroundState(*point, math.atan2(b[1]-a[1], b[0]-a[0]))
            options = []
            max_distance = .8
            for link in heading_attachments(world, build, pose, outgoing=outgoing,
                                            max_distance_m=max_distance):
                tick = perf_counter()
                reason = audit_attachment(env, world, build, pose, link, outgoing=outgoing,
                                          max_distance_m=max_distance, **(audit_options or {}))
                if audit_times is not None:
                    audit_times.append(perf_counter() - tick)
                if reason:
                    findings.append({"id":getattr(link, "node_id", None), "record":"attachment",
                                     "category":reason[0], "reason":reason[1]})
                    continue
                state = build.states[link.node_id]
                source, target = (pose, state) if outgoing else (state, pose)
                moves = []
                for step in link.directed_steps(source, target):
                    a, b = step.source, step.target
                    angle = (math.remainder(b.yaw_rad - a.yaw_rad, math.tau)
                             if step.motion is HeadingMotion.ROTATE else 0.0)
                    distance = math.dist((a.x_m, a.y_m, a.z_m), (b.x_m, b.y_m, b.z_m))
                    moves.append((distance, step.motion.value, angle))
                options.append((link.node_id, tuple(moves)))
            links.append(options)
            continue
        else:
            move = query.moves[index]
            mode = _mode(move, outgoing)
            candidates = ((node_id, mode.value) for node_id, _ in
                          attachments(env, world, build, point, mode, outgoing))
            def xyz(i):
                s = build.graph.nodes[i]
                return s.x_m, s.y_m, s.z_m
        options = []
        for node_id, motion in candidates:
            position = xyz(node_id)
            a,b = (point, position) if outgoing else (position, point)
            move = MovementType.WALK if mode is NodeMode.WALK else MovementType.FLY
            if reason := motion_verdict(env, move, a, b):
                findings.append({"id": node_id, "record": "attachment", "category": reason[0], "reason": reason[1]})
            options.append((node_id, ((math.dist(a, b), motion, 0.0),)))
        links.append(options)
    return links


def run_trial(env, method, *, seed=SMOKE_SEED, options=None, ground_comparison=False,
              profile_memory=True, observed_world=None, safety=None):
    if env.split == "held_out":
        raise ValueError("held-out fixtures are reserved for post-freeze validation")
    heading_prm = method in HEADING_PRM
    heading = heading_prm or method in ("h4", "h8")
    if ground_comparison and not heading:
        raise ValueError("physical-objective comparison requires a heading-aware ground method")
    start = perf_counter()
    world = env.observed_world() if observed_world is None else observed_world
    if method in GROUND and world.airspace is not None:
        world = replace(world, airspace=None)
    mapping_s = perf_counter()-start
    start, cpu = perf_counter(), process_time()
    build, config = _build(env, world, method, seed, options or {})
    generation_s, cpu_s = perf_counter()-start, process_time()-cpu
    peak_bytes, memory_profile_s = None, None
    if ground_comparison and profile_memory:
        if tracemalloc.is_tracing():
            raise RuntimeError("generation memory profiling requires an untraced process")
        memory_tick = perf_counter()
        tracemalloc.start()
        try:
            profiled_build, _ = _build(env, world, method, seed, options or {})
            peak_bytes = tracemalloc.get_traced_memory()[1]
        finally:
            tracemalloc.stop()
        memory_profile_s = perf_counter() - memory_tick
        if profiled_build != build:
            raise RuntimeError("profiled rebuild differs from timed graph")
        del profiled_build
    return evaluate_trial(env, method, build, config, world, seed=seed, ground_comparison=ground_comparison,
                          safety=safety, mapping_s=mapping_s, generation_s=generation_s, cpu_s=cpu_s,
                          peak_bytes=peak_bytes, memory_profile_s=memory_profile_s)


def evaluate_trial(env, method, build, config, world, *, seed, ground_comparison=True, safety=None,
                   mapping_s=0., generation_s=0., cpu_s=0., peak_bytes=None, memory_profile_s=None):
    heading_prm = method in HEADING_PRM
    heading = heading_prm or method in ("h4", "h8")
    tick = perf_counter()
    audit_options = {}
    if ground_comparison:
        audit_options["safety"] = snapshot_safety(env, world) if safety is None else safety
    audit_times = []
    physical_connections = None
    calibration_check = None
    rejected_heading_prm = False
    if heading:
        findings = (audit_heading_prm if heading_prm else audit_heading_graph)(env, world, build, **audit_options)
        if ground_comparison and not findings:
            policy_audit = audit_prm_candidate_policy if heading_prm else audit_lattice_candidate_policy
            findings.extend(policy_audit(env, world, build, **audit_options))
        audit_times.append(perf_counter() - tick)
        rejected_heading_prm = (heading_prm or ground_comparison) and bool(findings)
        ids = list(build.states)
        edges = [(node_id, edge.target_id, edge.length_m, edge.motion.value, edge.turn_rad)
                 for node_id, arcs in build.outgoing.items() for edge in arcs] if not rejected_heading_prm else []
        physical_positions = build.physical_positions
        retained = None
        candidates, attempts = None, None
        if heading_prm:
            retained = retained_graph_bytes((build.positions, build.states, build.outgoing), include_sequences=True)
            candidates = len(build.walk_motions)
            physical_connections = sum(motion.valid for motion in build.walk_motions)
            attempts = {"walk": build.sampling_attempts, "fly": 0}
            if ground_comparison:
                calibration_check = xyz_calibration_check(
                    [(p.x_m, p.y_m, p.z_m) for p in build.positions], config.walk_neighbor_radius_m)
        if ground_comparison and not heading_prm:
            retained = retained_graph_bytes((build.states, build.outgoing), include_sequences=True)
            candidates = build.forward_candidate_checks
            physical_connections = sum(e.motion is HeadingMotion.FORWARD
                                       for edges_at_node in build.outgoing.values() for e in edges_at_node)
        sampled = {"walk_unique_positions":physical_positions, "fly_unique_positions":0, "added_staging":0}
    else:
        findings = audit_records(env, build.graph)
        ids = list(build.graph.nodes)
        edges = [(e.source_id, e.target_id, e.length_m, e.movement_type.value, 0) for e in build.graph.edges.values()]
        physical_positions = len({(n.x_m,n.y_m,n.z_m,n.mode) for n in build.graph.nodes.values()})
        retained = retained_graph_bytes(build.graph)
        candidates = len(build.walk_motions)+len(build.fly_motions) if hasattr(build, "walk_motions") else None
        counts = sampling_counts(build)
        attempts = {mode:counts[f"{mode}_samples"]["attempts"] for mode in ("walk","fly")}
        sampled = {"walk_unique_positions":counts["walk_samples"]["unique_valid_positions"],
                   "fly_unique_positions":counts["fly_samples"]["unique_valid_positions"],
                   "added_staging":counts["additional_staging_nodes"]}
    queries = []
    query_tick = perf_counter()
    graph_audit_s = sum(audit_times)
    for query in env.queries:
        if method in GROUND and any(move is not MovementType.WALK for move in query.moves):
            queries.append({"name":query.name, "expected":query.expected, "status":"not_applicable"})
            continue
        witness_tick = perf_counter()
        witness = witness_verdict(env, query)
        if ground_comparison:
            audit_times.append(perf_counter() - witness_tick)
        starts, goals = ([], []) if rejected_heading_prm else _connections(
            env, world, build, query, heading, findings, audit_times if ground_comparison else None, audit_options)
        moves = {m.value for m in query.moves}
        allowed = ({"FORWARD", "ROTATE"} if heading else moves)
        allowed_edges = [e for e in edges if e[3] in allowed]
        if ground_comparison:
            routes = {objective: _measure_route(ids, allowed_edges, starts, goals, heading=True, objective=objective)
                      for objective in ("distance", "rotation")}
            result = routes["distance"] | {"routes": routes}
        else:
            result = _measure_route(ids, allowed_edges, starts, goals, heading=heading)
        status = _verdict(query, result, witness)
        queries.append({"name":query.name, "expected":query.expected, "witness":witness,
                        "status":status, "start_links":len(starts), "goal_links":len(goals), **result})
    audit_s = sum(audit_times)
    query_s = max(0.0, perf_counter() - query_tick - (audit_s - graph_audit_s))
    out_degree, in_degree = Counter(e[0] for e in edges), Counter(e[1] for e in edges)
    index = {key:i for i,key in enumerate(ids)}
    adjacency = sparse_graph([(index[a], index[b], 1) for a,b,*_ in edges],len(ids))
    return {"environment":env.name, "family":env.family, "split":env.split, "environment_seed":env.seed,
            "algorithm":method, "sampling_seed":seed, "parameters":asdict(config),
            "mapping_s":mapping_s, "graph_generation_s":generation_s, "graph_cpu_s":cpu_s,
            "audit_and_query_s":perf_counter()-tick, "incremental_update_s":None, "cached_calibration_s":None,
            "physical_positions":physical_positions, "states":len(ids), "edges":len(edges),
            "edges_by_movement":dict(Counter(e[3] for e in edges)), "candidate_checks":candidates,
            "sampling_attempts":attempts, "sampled_positions":sampled,
            "accepted_connections":physical_connections if physical_connections is not None else len(edges),
            "isolates":sum(not in_degree[i] and not out_degree[i] for i in ids),
            "min_out_degree":min((out_degree[i] for i in ids),default=0),
            "max_out_degree":max(out_degree.values(),default=0),
            "weak_components":int(connected_components(adjacency, connection="weak", return_labels=False)),
            "strong_components":int(connected_components(adjacency, connection="strong", return_labels=False)),
            "retained_graph_bytes":retained, "peak_bytes":peak_bytes, "queries":queries, "findings":findings,
            **({"audit_s": audit_s, "query_evaluation_s": query_s, "memory_profile_s": memory_profile_s,
                "xyz_calibration_check": calibration_check}
               if ground_comparison else {}),
            "passed":not findings and not any(q["status"] in ("invalid_fixture_witness", "invalid_physical_route")
                                              for q in queries)}


def coarse_calibration(env, probe_spacing=.25):
    """Illustrative oracle midpoint estimates, never used to select smoke parameters."""
    tick = perf_counter()
    def measure(space, move):
        axes = [tuple(lo + (i+.5)*probe_spacing for i in range(math.floor((hi-lo)/probe_spacing)))
                for lo,hi in zip(space.bounds.lower,space.bounds.upper)]
        valid = total = 0
        for point in product(*axes):
            total += 1
            if move is MovementType.WALK:
                point = (*point, ground_height(env, point))
            valid += reference_motion(env, move, point, point, observed=True) is None
        return valid * probe_spacing**len(axes), valid, total

    ground, ground_valid, ground_total = measure(env.ground_truth, MovementType.WALK)
    n_ground = target_accepted_nodes(ground,.5)
    ground_radius = original_radius(n_ground, ground, 6, max_radius_m=1.10) if n_ground > 1 else None
    volume, air_valid, air_total = measure(env.air_truth, MovementType.FLY) if env.air_truth else (None,None,None)
    n_air = flight_sample_target(volume,.75) if volume is not None else None
    return {"environment":env.name, "probe_spacing_m":probe_spacing,
            "valid_observed_area_estimate_m2":ground, "valid_ground_probes":ground_valid,
            "total_ground_probes":ground_total, "ground_spacing_example_m":.5,
            "ground_target_n_example":n_ground,"ground_radius_example_m":ground_radius.radius_m if ground_radius else None,
            "valid_observed_volume_estimate_m3":volume,"valid_air_probes":air_valid,"total_air_probes":air_total,
            "flight_spacing_example_m":.75, "flight_target_n_example":n_air,
            "flight_radius_example_m":flight_radius(volume,n_air,6,max_radius_m=1.10) if n_air else None,
            "degree_example":6,"calibration_s":perf_counter()-tick}


def run(output):
    from scripts.mission1_atlas import render
    output.mkdir(parents=True)
    fixtures = list(environments())
    visible = [e for e in fixtures if e.split != "held_out"]
    (output / "environment_configs.json").write_text(json.dumps([asdict(e) for e in visible], indent=2)+"\n")
    (output / "versions.json").write_text(json.dumps({"python":platform.python_version(),
        **{name: metadata.version(name) for name in ("numpy","scipy","matplotlib")},
        "ground_resolution_m":GROUND_RESOLUTION,"air_resolution_m":AIR_RESOLUTION}, indent=2)+"\n")
    development = [e for e in visible if e.split == "development"]
    extra = {"open_room":("h4","uniform_radius"), "maze_bottleneck_dead_end":("h8",),
             "unknown_air":("multimodal_halton",), "flight_assisted":("multimodal_uniform",)}
    outcomes = {}
    coverage = []
    with (output / "smoke.jsonl").open("x") as stream:
        for env in development:
            for method in ("multimodal_lattice" if env.air_truth else "grid", *extra.get(env.family, ())):
                result = run_trial(env, method)
                outcomes[env.name,method] = "tested" if result["passed"] else "failed"
                stream.write(json.dumps(result, allow_nan=False)+"\n")
                stream.flush()
    for env in fixtures:
        coverage.append({"environment":env.name,"family":env.family,"split":env.split,
                         "air":env.air_truth is not None, "replay":env.replay, "frame":env.frame,
                         "status":"held_out" if env.split=="held_out" else "failed" if any(
                             key[0]==env.name and v=="failed" for key,v in outcomes.items())
                         else "smoke_tested" if env.split=="development" else "reserved_for_optimization"})
    write_rows(output/"environment_coverage.csv", coverage)
    write_rows(output/"algorithm_parameter_coverage.csv", list(planning_rows(fixtures, outcomes)))
    representative = {}
    for env in development:
        representative.setdefault(env.family, env)
    write_rows(output/"calibration_examples.csv", [coarse_calibration(env) for env in representative.values()])
    render(output, development)
    return int("failed" in outcomes.values())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    raise SystemExit(run(parser.parse_args().output_dir))
