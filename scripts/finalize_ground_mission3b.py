"""Run only the added Mission 3B validation and diagnostic panels."""

import argparse
import hashlib
import json
from statistics import median
from pathlib import Path

from scripts.optimize_ground_mission3b import phase_rows, signature, summarize, write_json


PANEL = ("corridor_above_development", "multiroom_optimization", "uneven_surface_development")
SEEDS = (43, 59)


def challenger(method, strategy):
    if method in ("h4", "h8"):
        return {"stride": 2} if strategy == "fixed" else {"stride": 3, "span_factor": 1.0}
    halton = "halton" in method
    radius = method.endswith("_radius")
    backfill = method.endswith("_backfill")
    if strategy == "fixed":
        if halton:
            p = {"n": 64, "radius": 1.0 if radius else .8}
            k = 6
        else:
            p = {"n": 88 if radius else 96, "radius": .925 if radius else 1.0}
            k = 8
    elif halton:
        p, k = {"spacing": .425, "degree": 10, "cap": 1.175}, 7
    elif radius:
        p, k = {"spacing": .35, "degree": 16, "cap": 1.3}, None
    else:
        p, k = {"spacing": .4, "degree": 12, "cap": 1.3}, 8
    if not radius:
        p["k"] = k
    if backfill:
        p["budget"] = (20 if strategy == "adaptive" and not halton else 2 * k)
    return p


def controls():
    result = []
    for policy in ("radius", "knn", "backfill"):
        method = f"heading_uniform_{policy}"
        result.append((method, "adaptive", challenger(method, "adaptive")))
        if policy == "radius":
            continue
        fixed = {"n": 42, "radius": 1.50, "k": 7}
        bigger = {"n": 62, "radius": 1.1260110196135025, "k": 7}
        if policy == "backfill":
            fixed["budget"] = bigger["budget"] = 14
        result.extend((method, "fixed", options) for options in (fixed, bigger))
    result.append(("heading_uniform_backfill", "fixed",
                   {"n": 42, "radius": 1.1260110196135025, "k": 7, "budget": 24}))
    return result


def run(base, workers):
    output = base / "final_targeted"
    output.mkdir(exist_ok=True)
    source = base / "initial_selected.json"
    if not source.exists():
        source.write_bytes((base / "selected.json").read_bytes())
    initial = json.loads(source.read_text())
    assignments = [(m, s, p) for r in initial for m, s in [(r["algorithm"], r["strategy"])]
                   for p in (r["recommended"]["profile"], challenger(m, s))]
    manifest = {"panel": PANEL, "seeds": SEEDS, "assignments": assignments,
                "control_panel": ("maze_bottleneck_dead_end_development",), "control_seeds": (11,),
                "controls": controls(), "initial_selection_sha256": hashlib.sha256(source.read_bytes()).hexdigest()}
    plan_path = output / "manifest.json"
    if plan_path.exists() and signature(json.loads(plan_path.read_text())) != signature(manifest):
        raise ValueError("the targeted manifest changed")
    write_json(plan_path, manifest)
    validation = phase_rows(output, "validation", PANEL, assignments, SEEDS, workers)
    diagnostic = phase_rows(output, "control", manifest["control_panel"], controls(), (11,), 1)
    print(f"{len(validation)} validation and {len(diagnostic)} control records", flush=True)


def pairing(baseline, trial):
    def reached(rows):
        return {(r["environment"], r["seed"], q["name"]): q for r in rows for q in r["queries"]
                if q["expected"] == "feasible" and q.get("reachable")}
    before, after = reached(baseline), reached(trial)
    shared = sorted(before.keys() & after.keys())
    metrics = ("path_length_m", "rotation_rad", "actions")
    quality = {objective: {metric: median(after[key]["routes"][objective][metric] -
                                          before[key]["routes"][objective][metric] for key in shared)
                           if shared else None for metric in metrics}
               for objective in ("distance", "rotation")}
    incumbent = {(r["environment"], r["seed"]): r for r in baseline}
    resource = {metric: median(r[metric] - incumbent[r["environment"], r["seed"]][metric] for r in trial)
                if all(r["passed"] for r in baseline + trial) else None
                for metric in ("graph_cpu_s", "graph_generation_s", "retained_graph_bytes", "states",
                               "physical_positions", "candidate_checks")}
    return {"matched": len(shared), "gained": sorted(after.keys() - before.keys()),
            "lost": sorted(before.keys() - after.keys()), "quality_delta": quality, "resource_delta": resource}


def decision(delta, safe, historical_loss, repaired):
    if not safe or historical_loss or delta["lost"]:
        return False
    if delta["gained"] or repaired:
        return True
    quality = delta["quality_delta"]
    distances = (quality["distance"]["path_length_m"], quality["rotation"]["rotation_rad"])
    resource = delta["resource_delta"]
    cpu, memory = resource["graph_cpu_s"], resource["retained_graph_bytes"]
    return (all(v is not None and v <= 1e-12 for v in distances)
            and cpu <= 1e-12 and memory <= 0 and (min(distances) < -1e-12 or cpu < 0 or memory < 0))


def freeze(base):
    output = base / "final_targeted"

    def records(phase):
        return [json.loads(line) for path in sorted(output.glob(f"{phase}_*.jsonl"))
                for line in path.read_text().splitlines()]
    validation, control, memory, tuned, corridor = (records(p) for p in (
        "validation", "control", "profile", "tuned", "corridor_control"))
    assert tuple(map(len, (validation, control, memory, tuned, corridor))) == (168, 8, 6, 12, 4)
    all_records = validation + control + memory + tuned + corridor
    assert len({r["job_id"] for r in all_records}) == 198
    assert all(r["split"] in ("development", "optimization") for r in all_records)
    initial = json.loads((base / "initial_selected.json").read_text())
    history = {(r["algorithm"], r["strategy"], r["profile_id"]): r
               for r in json.loads((base / "refinement_coverage.json").read_text())}
    panel = validation + tuned
    summary = summarize(panel)
    final, comparisons = [], []
    for group in initial:
        m, s = group["algorithm"], group["strategy"]
        bucket = (m, s)
        champion = group["recommended"]
        old_id = champion["profile_id"]
        candidates = [r for r in summary if (r["algorithm"], r["strategy"]) == bucket]
        old = next(r for r in candidates if r["profile_id"] == old_id)

        def panel_rows(profile_id):
            return [r for r in panel if (r["algorithm"], r["strategy"], r["profile_id"]) == bucket + (profile_id,)]

        first = panel_rows(old_id)
        assert len(first) == (3 if m in ("h4", "h8") else 6)
        compared = []
        for new in candidates:
            new_id = new["profile_id"]
            if new_id == old_id:
                continue
            second = panel_rows(new_id)
            assert len(first) == len(second)
            delta = pairing(first, second)
            prior = history.get(bucket + (new_id,))
            historical_loss = bool(prior and set(champion["reach_cases"]) - set(prior["reach_cases"]))
            repaired = (s == "adaptive" and m.startswith("heading_uniform") and any(
                r["algorithm"] == m and r["strategy"] == s and r["profile_id"] == new_id and r["passed"]
                and r["queries"][0]["reachable"] for r in control))
            safe = new["safe"] and all(r["passed"] for r in memory + corridor
                                     if (r["algorithm"], r["strategy"], r["profile_id"]) == bucket + (new_id,))
            eligible = decision(delta, safe, historical_loss, repaired)
            compared.append({"algorithm": m, "strategy": s, "incumbent": old, "challenger": new,
                             "eligible": eligible, "historical_coverage_loss": historical_loss,
                             "maze_repaired": repaired, **delta})
        promoted = sorted((r for r in compared if r["eligible"]), key=lambda r: (
            -len(r["gained"]), not r["maze_repaired"], r["quality_delta"]["distance"]["path_length_m"],
            r["quality_delta"]["rotation"]["rotation_rad"], r["resource_delta"]["graph_cpu_s"]))
        winner = promoted[0]["challenger"] if promoted else old
        alternatives = []
        used = {winner["profile_id"], old_id, *(r["challenger"]["profile_id"] for r in compared)}
        for r in compared:
            other = r["challenger"]
            factors = (r["quality_delta"]["distance"]["path_length_m"],
                       r["quality_delta"]["rotation"]["rotation_rad"],
                       r["resource_delta"]["graph_cpu_s"], r["resource_delta"]["retained_graph_bytes"])
            if other["profile_id"] == winner["profile_id"]:
                if r["lost"] or any(x is not None and x > 1e-12 for x in factors):
                    alternatives.append(old | {"evidence": "final_targeted"})
            elif other["safe"] and (r["gained"] or any(x is not None and x < -1e-12 for x in factors)):
                alternatives.append(other | {"evidence": "final_targeted"})
        for candidate in group["alternatives"]:
            if candidate["profile_id"] not in used:
                alternatives.append(candidate | {"evidence": "initial_refinement"})
                used.add(candidate["profile_id"])
        final.append({"algorithm": m, "strategy": s, "recommended": winner,
                      "alternatives": alternatives, "checkpoint": "final_targeted"})
        comparisons.extend(r | {"recommended": winner["profile"],
                                "challenger_promoted": winner["profile_id"] == r["challenger"]["profile_id"]}
                           for r in compared)
    write_json(output / "parameter_coverage.json", {"summaries": summary, "paired": comparisons})
    write_json(base / "selected.json", final)
    print(f"Frozen {len(final)} profiles, {sum(r['challenger_promoted'] for r in comparisons)} promotions")


def extras(base, workers):
    output = base / "final_targeted"
    for phase in ("corridor_control", "tuned"):
        plan = json.loads((output / f"{phase}_plan.json").read_text())
        phase_rows(output, phase, plan["panel"], plan["assignments"], tuple(plan["seeds"]), workers)
    plan = json.loads((output / "manifest.json").read_text())
    keys = {("h8", "fixed"), ("heading_halton_radius", "fixed"), ("heading_uniform_backfill", "adaptive")}
    profiles = [r for r in plan["assignments"] if tuple(r[:2]) in keys]
    phase_rows(output, "profile", ("corridor_above_development",), profiles, (43,), 1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, default=Path("artifacts/mission_3b_ground"))
    parser.add_argument("--workers", type=int, default=3)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--freeze", action="store_true")
    mode.add_argument("--extras", action="store_true")
    args = parser.parse_args()
    if args.freeze:
        freeze(args.base)
    elif args.extras:
        extras(args.base, args.workers)
    else:
        run(args.base, args.workers)
