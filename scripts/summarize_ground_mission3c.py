"""Verify Mission 3C.1 records and produce matched comparisons and Pareto tables."""

import argparse
from collections import Counter, defaultdict
import csv
from itertools import combinations
import json
from pathlib import Path
from statistics import median

import numpy as np
from scipy.stats import spearmanr

from scripts.compare_ground_mission3c import HEADING_PRM, METHODS, verify_options
from scripts.optimize_ground_mission3b import write_json


METRICS = ("path_length_m", "rotation_rad", "rotations", "actions", "forward_actions")
RESOURCES = ("graph_cpu_s", "graph_generation_s", "retained_graph_bytes", "physical_positions",
             "states", "edges", "candidate_checks", "accepted_connections")
TELEMETRY = (*RESOURCES, "mapping_s", "audit_s", "query_evaluation_s", "cold_calibration_s",
             "cached_calibration_s", "audit_and_query_s")
ROUTES = ("distance", "rotation")


def read_rows(output, type_):
    return [json.loads(line) for path in sorted(output.glob(f"{type_}_*.jsonl"))
            for line in path.read_text().splitlines()]


def verify(manifest, rows, peak):
    expected_slots = {(env, method, strategy, seed)
                      for env, seeds in manifest["panel"].items() for method in METHODS
                      for strategy in ("fixed", "adaptive") for seed in (seeds if method in HEADING_PRM else (None,))}
    recommended = [(r["environment"], r["algorithm"], r["strategy"], r["seed"])
                   for r in rows if r["role"] == "recommended"]
    if set(recommended) != expected_slots or len(recommended) != len(expected_slots):
        raise ValueError("unpaired or incomplete recommended strategy panel")
    for actual, plan in ((rows, manifest["jobs"]), (peak, manifest["peak_jobs"])):
        planned = {r["job_id"]: r for r in plan}
        if len(actual) != len(planned) or {r["job_id"] for r in actual} != set(planned):
            raise ValueError("missing or duplicate scheduled records")
        for row in actual:
            job = planned[row["job_id"]]
            if any(row[k] != v for k, v in job.items()) or row["split"] not in ("development", "optimization"):
                raise ValueError("record differs from manifest or fixture isolation")
            if not row.get("error"):
                verify_options(row, job)
                expected = manifest["snapshots"][row["environment"]]["query_names"]
                if [q["name"] for q in row["queries"]] != expected:
                    raise ValueError("record query list differs from snapshot")
                for q in row["queries"]:
                    if q.get("status") == "not_applicable":
                        continue
                    a, b = (q["routes"][objective] for objective in ROUTES)
                    if (a["reachable"] != b["reachable"] or a["reachable"] != q["reachable"]
                            or (a["reachable"] and (a["path_length_m"] > b["path_length_m"] + 1e-12
                                                    or b["rotation_rad"] > a["rotation_rad"] + 1e-12))):
                        raise ValueError("lexicographic route objectives disagree")
    built = sum(r["measurement"] == "new" for r in rows)
    if built > manifest["new_timed_build_ceiling"] or built > manifest["budget"]:
        raise ValueError("new timed-build budget exceeded")
    reference = {r["effective_id"]: r for r in rows}
    equivalent_fields = ("physical_positions", "states", "edges_by_movement", "candidate_checks",
                         "accepted_connections", "sampling_attempts", "queries", "findings")
    for a in rows + peak:
        b = reference[a["effective_id"]]
        if (not a.get("error") and not b.get("error") and
                any(a[field] != b[field] for field in equivalent_fields)):
            raise ValueError(f'graph or query results changed for equivalent build {a["effective_id"]}')


def labeled(rows):
    index = defaultdict(list)
    for row in rows:
        index[(row["algorithm"], row["strategy"], row["role"])].append(row)
    return index


def key(row):
    return row["algorithm"], row["strategy"], row["role"]


def percentile(values, q):
    return float(np.quantile(values, q)) if values else None


def telemetry(group):
    result = {}
    for metric in TELEMETRY:
        available = [r[metric] for r in group if r.get(metric) is not None]
        result[metric + "_median"] = median(available) if available else None
        result[metric + "_p95"] = percentile(available, .95)
        result[metric + "_max"] = max(available) if available else None
    return result


def aggregated(group):
    queries = [q for r in group for q in r["queries"]]
    status = Counter(q["status"] for q in queries)
    known = [q for q in queries if q["expected"] == "feasible" and q["status"] != "not_applicable"]
    out = {"records": len(group), "new": sum(r["measurement"] == "new" for r in group),
           "historical": sum(r["measurement"] == "historical" for r in group),
           "equivalent": sum(r["measurement"] == "equivalent" for r in group),
           "failed_audit_or_error": sum(not r["passed"] for r in group),
           "errors": sum(bool(r.get("error")) for r in group),
           "feasible_queries": len(known), "feasible_reached": sum(q.get("reachable", False) for q in known),
           "shortfall_builds": sum(bool(r["calibration"].get("accepted_shortfall")) for r in group),
           "xyz_lost_pairs": sum((r.get("xyz_calibration_check") or {}).get("xy_only_directed_pairs", 0)
                                 for r in group)}
    for name in ("reached", "missed_known_feasible", "unobserved_witness", "physically_infeasible",
                 "reached_alternate_observed_route", "blocked_witness_no_route_claim", "invalid_fixture_witness",
                 "invalid_physical_route", "not_applicable"):
        out[name] = status[name]
    return out | telemetry(group)


def case_index(rows, panel):
    cases, builds = {}, {}
    for r in rows:
        # Copy lattice observations into paired slots for comparison only.
        for seed in panel[r["environment"]] if r["seed"] is None else (r["seed"],):
            case = r["environment"], seed
            builds[case] = r
            for q in r["queries"]:
                if q["expected"] == "feasible" and q["status"] != "not_applicable":
                    cases[(*case, q["name"])] = q
    return cases, builds


def compare(left, right):
    cases_a, builds_a = left
    cases_b, builds_b = right
    shared = cases_a.keys() & cases_b.keys()
    reached_a = {k for k in shared if cases_a[k].get("reachable")}
    reached_b = {k for k in shared if cases_b[k].get("reachable")}
    both = reached_a & reached_b
    result = {"matched_feasible": len(shared), "both_reached": len(both),
              "only_a": len(reached_a - reached_b), "only_b": len(reached_b - reached_a),
              "neither_reached": len(shared - reached_a - reached_b),
              "only_a_cases": json.dumps(sorted(reached_a - reached_b)),
              "only_b_cases": json.dumps(sorted(reached_b - reached_a))}
    def route_metric(route, metric):
        if metric == "forward_actions":
            return route["actions"] - route["rotations"]
        return route[metric]

    for objective in ROUTES:
        for metric in METRICS:
            delta = [route_metric(cases_b[k]["routes"][objective], metric) -
                     route_metric(cases_a[k]["routes"][objective], metric) for k in both]
            prefix = f"b_minus_a_{objective}_{metric}"
            result.update({prefix + "_median": median(delta) if delta else None,
                           prefix + "_min": min(delta) if delta else None,
                           prefix + "_max": max(delta) if delta else None})
    matched_builds = builds_a.keys() & builds_b.keys()
    for metric in RESOURCES:
        delta = [builds_b[k][metric] - builds_a[k][metric] for k in matched_builds
                 if builds_a[k].get(metric) is not None and builds_b[k].get(metric) is not None]
        result[f"b_minus_a_{metric}_median"] = median(delta) if delta else None
    result["matched_build_slots"] = len(matched_builds)
    return result


def pareto(indices):
    recommended = {k: v for k, v in indices.items() if k[2] == "recommended"}
    coverage = {key: {k for k, q in cases.items() if q.get("reachable")}
                for key, (cases, _) in recommended.items()}
    core = set.intersection(*coverage.values())
    vectors = {}
    for group, (cases, builds) in recommended.items():
        vectors[group] = [
            median(cases[k]["routes"]["distance"]["path_length_m"] for k in core) if core else None,
            median(cases[k]["routes"]["rotation"]["rotation_rad"] for k in core) if core else None,
            median(r["graph_cpu_s"] for r in builds.values() if r.get("graph_cpu_s") is not None),
            median(r["retained_graph_bytes"] for r in builds.values() if r.get("retained_graph_bytes") is not None),
        ]
    result = []
    for group, values in vectors.items():
        safe = all(r["passed"] for r in recommended[group][1].values())
        dominates = []
        for other, ref in vectors.items():
            if (other != group and all(r["passed"] for r in recommended[other][1].values())
                    and coverage[other] >= coverage[group]
                    and all(a <= b for a, b in zip(ref, values, strict=True) if a is not None and b is not None)
                    and (coverage[other] != coverage[group] or ref != values)):
                dominates.append("/".join(other[:2]))
        result.append({"algorithm": group[0], "strategy": group[1], "audit_clean": safe,
                       "paired_feasible": len(recommended[group][0]), "paired_reached": len(coverage[group]),
                       "common_success_cases": len(core), "common_distance_median": values[0],
                       "common_rotation_median": values[1], "paired_cpu_median": values[2],
                       "paired_retained_median": values[3], "front": safe and not dominates,
                       "dominated_by": ", ".join(dominates)})
    return result


def write_csv(path, rows):
    if rows:
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            writer.writeheader()
            writer.writerows(rows)


def failure_rows(rows):
    for r in rows:
        base = {k: r[k] for k in ("environment", "family", "algorithm", "strategy", "role", "seed",
                                  "measurement", "job_id")}
        if r.get("error"):
            yield base | {"cause": "execution_error", "detail": r["error"]}
        for finding in r.get("findings", ()):
            yield base | {"cause": "audit_finding", "detail": json.dumps(finding, sort_keys=True)}
        for q in r["queries"]:
            status = q["status"]
            if status in ("reached", "not_applicable"):
                continue
            cause = status
            if status == "missed_known_feasible":
                start, goal = q["start_links"], q["goal_links"]
                cause = ("both_endpoint_links_missing" if not start and not goal else
                         "start_links_missing" if not start else "goal_links_missing" if not goal else
                         "no_directed_path_between_attached_endpoints")
            yield base | {"query": q["name"], "expected": q["expected"], "status": status, "cause": cause,
                          "start_links": q.get("start_links"), "goal_links": q.get("goal_links"),
                          "weak_components": r.get("weak_components"), "strong_components": r.get("strong_components"),
                          "shortfall": r["calibration"].get("accepted_shortfall"),
                          "realized_n": r.get("physical_positions"), "options": json.dumps(r["options"], sort_keys=True)}


def run(output):
    plan = json.loads((output / "manifest.json").read_text())
    rows, peak = read_rows(output, "trial"), read_rows(output, "peak")
    verify(plan, rows, peak)
    groups = labeled(rows)
    indices = {k: case_index(g, plan["panel"]) for k, g in groups.items()}
    aggregates = []
    detailed = {"family": [], "environment": []}
    area_rows, correlations = [], []
    for (method, strategy, role), group in sorted(groups.items()):
        label = {"algorithm": method, "strategy": strategy, "role": role}
        aggregates.append(label | aggregated(group))
        for dimension, table in detailed.items():
            for value in sorted({r[dimension] for r in group}):
                subset = [r for r in group if r[dimension] == value]
                table.append(label | {dimension: value, "valid_area_m2": median(r["valid_area_m2"] for r in subset)}
                             | aggregated(subset))
        if role != "recommended":
            continue
        for start, end in ((0, 5), (5, 10), (10, 15), (15, float("inf"))):
            subset = [r for r in group if start <= r["valid_area_m2"] < end]
            if subset:
                area_rows.append(label | {"area_band_m2": f"{start}–{end}"} | aggregated(subset))
        sizes = []
        resource_samples = {metric: [] for metric in ("graph_cpu_s", "retained_graph_bytes",
                                                         "candidate_checks", "states")}
        for env in sorted({r["environment"] for r in group}):
            selected = [r for r in group if r["environment"] == env and r.get("graph_cpu_s") is not None]
            if selected:
                sizes.append(selected[0]["valid_area_m2"])
                for metric, values in resource_samples.items():
                    values.append(median(r[metric] for r in selected))
        correlations.append(label | {"snapshots": len(sizes)} | {
            f"area_vs_{metric}_spearman": float(spearmanr(sizes, values).statistic)
            if len(set(sizes)) > 1 and len(set(values)) > 1 else None
            for metric, values in resource_samples.items()})
    pairs = []
    for a, b in combinations(sorted(groups), 2):
        if "alternative" in (a[2], b[2]) and a[:2] != b[:2]:
            continue
        pairs.append({"a": "/".join(a), "b": "/".join(b)} | compare(indices[a], indices[b]))

    failures = list(failure_rows(rows))
    front = pareto(indices)
    for name, data in (("by_algorithm", aggregates), ("by_environment", detailed["environment"]),
                       ("by_family", detailed["family"]), ("paired", pairs), ("failures", failures),
                       ("pareto", front), ("area_bands", area_rows), ("area_scaling", correlations),
                       ("peak_memory", [{k: r.get(k) for k in (
                           "algorithm", "strategy", "role", "environment", "profile", "passed", "peak_bytes",
                           "retained_graph_bytes", "memory_profile_s")} for r in peak]),
                       ("record_coverage", [{k: r.get(k) for k in (
                           "job_id", "snapshot_digest", "algorithm", "strategy", "role", "environment", "seed",
                           "measurement", "passed", "effective_id", "options", "reuse")} for r in rows])):
        write_csv(output / (name + ".csv"), data)
    recommendations = [r for r in rows if r["role"] == "recommended"]
    status = Counter(q["status"] for r in recommendations for q in r["queries"])
    misses = Counter(r["cause"] for r in failures if r.get("status") == "missed_known_feasible"
                     and r["role"] == "recommended")
    worst = {}
    for field in ("graph_generation_s", "graph_cpu_s", "query_evaluation_s", "audit_s", "retained_graph_bytes"):
        row = max((r for r in recommendations if r.get(field) is not None), key=lambda r: r[field])
        worst[field] = {k: row[k] for k in ("algorithm", "strategy", "environment", "seed", "measurement", field)}
    compact = {"records": len(rows), "measurements": dict(Counter(r["measurement"] for r in rows)),
               "peak_profiles": len(peak), "audit_failures": sum(not r["passed"] for r in rows + peak),
               "families": len({r["family"] for r in rows}), "unrun_fixtures": len(plan["unrun_fixtures"]),
               "recommended_status": dict(status), "recommended_miss_causes": dict(misses),
               "pareto": front, "worst": worst}
    write_json(output / "summary.json", compact)
    print(f'Checked {len(rows)} comparison and {len(peak)} peak records; {compact["audit_failures"]} audit/error records.')


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("artifacts/mission_3c_1"))
    run(parser.parse_args().output)
