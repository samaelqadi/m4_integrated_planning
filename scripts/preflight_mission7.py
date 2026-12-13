"""Development-only integration preflight for the frozen Mission 7 candidates."""

from collections import Counter
from dataclasses import asdict, replace
import argparse
import fcntl
import hashlib
from itertools import product
import json
from pathlib import Path
from time import perf_counter, process_time

import numpy as np

from m4_planning_core.graph import MovementType
from m4_planning_core.multimodal_heading import Publisher, TransitionPolicy, compose
from scripts.benchmark_mission6 import Components, add, evaluate, maintainer, recipes, replay, verify_ids


GROUND = ("h4", "heading_halton_radius", "heading_halton_backfill")
FLIGHT = ("local_lattice", "halton_radius", "halton_backfill")
ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "artifacts/mission_7"
HARD_LIMIT = 900
PREFLIGHT_OPERATIONS = 24


def frozen():
    ground, flight, hashes = recipes()
    path = ROOT / "artifacts/mission_5_flight/selected.json"
    [backfill] = [row["recommended"]["profile"] for row in json.loads(path.read_text())
                  if row["method"] == "halton_backfill" and row["strategy"] == "adaptive"]
    flight["halton_backfill"] = backfill
    flight.pop("uniform_backfill")
    path = ROOT / "artifacts/mission_6/selected.json"
    policies = [row["policy"] for row in json.loads(path.read_text())]
    assert policies and all(policy == policies[0] for policy in policies)
    hashes[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
    return ground, flight, TransitionPolicy(**policies[0]), hashes


def timed(out, name, fn, *, expected_error=None):
    """Count attempted operations before executing, including expected failures."""
    path = out / "operations.jsonl"
    with path.open("a+", encoding="utf-8") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.seek(0)
        index = sum(1 for _ in stream)
        if index >= HARD_LIMIT:
            raise RuntimeError("Mission 7 timed operation hard limit")
        add(stream, {"operation":index+1, "job":name, "phase":"development_preflight"})
    wall, cpu = perf_counter(), process_time()
    try:
        value = fn()
    except ValueError as error:
        if expected_error is None or expected_error not in str(error):
            raise
        value = None
    else:
        if expected_error:
            raise AssertionError("expected fixed-frame validation failure")
    return value, {"operation":index+1, "wall_s":perf_counter()-wall, "cpu_s":process_time()-cpu}


def write_record(out, row):
    with (out / "preflight.jsonl").open("a", encoding="utf-8") as stream:
        add(stream, row)


def use_native_reference(out, env, ground_profiles, flight_profiles, policy, seed, step):
    comp = Components(env, env.observed_world(), ground_profiles, flight_profiles)
    prefix = f"preflight/reference/{step}"
    grounds = {}
    for method in GROUND:
        parts = {}
        ground, elapsed = timed(out, f"{prefix}/ground/{method}", lambda:comp.ground(method, seed, parts))
        write_record(out, dict(step=step, kind="ground", method=method, elapsed=elapsed, parts=parts,
                               states=len(ground.states)))
        grounds[method] = ground
    parts = {}
    flight, elapsed = timed(out, f"{prefix}/flight/halton_backfill",
                            lambda:comp.flight("halton_backfill", seed, parts))
    write_record(out, dict(step=step, kind="flight", method="halton_backfill", elapsed=elapsed,
                           parts=parts, settings=asdict(flight.config), states=len(flight.graph.nodes),
                           accepted=len(flight.graph.nodes), attempts=len(flight.samples)))
    references = {}
    for method, ground in grounds.items():
        graph, elapsed = timed(out, f"{prefix}/compose/{method}", lambda:compose(
            comp.world, ground, flight, policy, env.config.takeoff, env.config.land))
        findings = comp.audit(graph, ground, flight, policy)
        queries, query_findings = evaluate(comp, graph, ground, flight)
        findings.extend(query_findings)
        write_record(out, dict(step=step, kind="composition", method=method, elapsed=elapsed,
                               references={"ground":method,"flight":"halton_backfill","step":step},
                               findings=findings, queries=queries, poses=len(graph.poses),
                               edges=dict(Counter(edge.movement.value for edge in graph.motions))))
        assert not findings, findings[:3]
        assert any(e.movement is MovementType.LAND for e in graph.motions)
        assert any(e.movement is MovementType.TAKEOFF for e in graph.motions)
        references[method] = (graph, ground, flight, queries)
    return comp, references


def run(out):
    out.mkdir(parents=True, exist_ok=True)
    ground, flight, policy, hashes = frozen()
    seed = 43
    frames = replay()[:2]
    plan = dict(split="development", seed=seed, ground=ground, flight=flight, transition=asdict(policy),
                fixture=frames[1].name, timed_operations=PREFLIGHT_OPERATIONS, hard_limit=HARD_LIMIT,
                source_hashes=hashes, combinations=[list(pair) for pair in product(GROUND, FLIGHT)])
    p = out / "preflight_manifest.json"
    if p.exists() and json.loads(p.read_text()) != plan:
        raise RuntimeError("preflight plan has changed")
    p.write_text(json.dumps(plan, indent=2)+"\n")
    done = out / "preflight_verification.json"
    if done.exists():
        print(done.read_text())
        return
    records_path = out / "preflight.jsonl"
    rows = [json.loads(line) for line in records_path.read_text().splitlines()] if records_path.exists() else []
    proven = {(r.get("method"), r.get("step")) for r in rows if r.get("full_graph_and_queries_equal")}
    no_ops = {r.get("method") for r in rows if r.get("work", {}).get("noop")}
    if proven == set(product(GROUND, range(2))) and no_ops == set(GROUND):
        # An interruption after the graph checks only needs one reconstructed
        # instance for the remaining failed-publication probe.
        flights = {r["step"]:r["settings"] for r in rows if r["kind"]=="flight"}
        verified = {g:dict(
            targets=[flights[i]["accepted_target"] for i in range(2)],
            radii_m=[flights[i]["radius_m"] for i in range(2)],
            feasible_reached=sum(q["shortest"]["reachable"] for q in
                next(r["queries"] for r in rows if r["kind"]=="composition" and r["method"]==g and r["step"]==1)
                if q["expected"]=="feasible")) for g in GROUND}
        env = frames[1]
        world = env.observed_world()
        config = env.config
        engine = maintainer(GROUND[-1], "halton_backfill", seed, policy, ground, flight, env)
        _, elapsed = timed(out,"preflight/incremental/reconstruct_for_failure",lambda:engine.update(
            world,config.walk,config.fly_clearance_m,config.takeoff,config.land,map_revision=2))
        write_record(out,dict(kind="reconstruction",elapsed=elapsed))
    else:
        refs = [use_native_reference(out, env, ground, flight, policy, seed, i)
                for i, env in enumerate(frames)]
        verified = {}
        for method in GROUND:
            engine = maintainer(method, "halton_backfill", seed, policy, ground, flight, frames[0])
            states = []
            for i, (comp, graphs) in enumerate(refs):
                c = comp.env.config
                value, elapsed = timed(out, f"preflight/incremental/{method}/{i}", lambda:engine.update(
                    comp.world, c.walk, c.fly_clearance_m, c.takeoff, c.land, map_revision=i))
                graph, native_ground, native_flight, expected_queries = graphs[method]
                assert value.graph == graph and value.ground == native_ground
                assert value.flight.graph == native_flight.graph and value.flight.config == native_flight.config
                assert np.array_equal(value.context[0].valid_xyz, comp.fc[0].valid_xyz)
                assert np.array_equal(value.context[1].radii_m, comp.fc[1].radii_m)
                assert np.array_equal(value.context[1].pair_probability, comp.fc[1].pair_probability)
                if states:
                    previous = states[-1].revision
                    verify_ids(previous, value.revision, (max(previous.states), max(previous.edges)))
                found_queries, errors = evaluate(comp, value.graph, value.ground, value.flight)
                assert not errors and found_queries == expected_queries
                states.append(value)
                write_record(out, dict(step=i,kind="incremental",method=method,elapsed=elapsed,
                                       full_graph_and_queries_equal=True, work=value.work))
            assert states[1].flight.config.accepted_target > states[0].flight.config.accepted_target
            assert states[1].flight.config.radius_m != states[0].flight.config.radius_m
            comp = refs[1][0]
            c = comp.env.config
            no_op, elapsed = timed(out, f"preflight/incremental/{method}/noop", lambda:engine.update(
                comp.world, c.walk, c.fly_clearance_m, c.takeoff, c.land, map_revision=2))
            assert no_op.work["noop"] and no_op.revision.number == states[1].revision.number
            assert no_op.revision.states == states[1].revision.states
            assert no_op.revision.edges == states[1].revision.edges
            write_record(out, dict(step=2,kind="incremental",method=method,elapsed=elapsed,work=no_op.work))
            verified[method] = dict(
                targets=[r.flight.config.accepted_target for r in states],
                radii_m=[r.flight.config.radius_m for r in states],
                feasible_reached=sum(q["shortest"]["reachable"] for q in refs[1][1][method][3]
                                     if q["expected"]=="feasible"))
        world = comp.world
        config = c
    bad = replace(world, airspace=None, frame_id="mission7_preflight_bad_frame")
    _, elapsed = timed(out, "preflight/incremental/changed_frame", lambda:engine.update(
        bad, config.walk, config.fly_clearance_m, config.takeoff, config.land, map_revision=3), expected_error="fixed ground frame")
    assert engine.snapshot is None
    write_record(out, dict(kind="failed_publication",elapsed=elapsed,current_unavailable=True))
    result = dict(verified=verified, normalized_equivalent_pairs=6, no_ops=3,
                  independent_findings=0, failed_publication_protected=True,
                  attempted_operations=elapsed["operation"])
    done.write_text(json.dumps(result, indent=2)+"\n")
    print(done.read_text())


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=OUTPUT)
    run(parser.parse_args().output)
