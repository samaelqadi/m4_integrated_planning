"""Focused checks for frozen comparison and matching semantics."""

from dataclasses import replace
import json

import pytest

from scripts.compare_ground_mission3c import HISTORY, check_frozen, fixtures, ground_world, identity
from scripts.optimize_ground_mission3b import context, resolve
from scripts.summarize_ground_mission3c import case_index, compare


def test_uniform_radius_degree_16_is_resolved_and_mixed_fixture_is_ground_only():
    selected = json.loads((HISTORY / "selected.json").read_text())
    check_frozen(selected)
    uniform = next(r for r in selected if r["algorithm"] == "heading_uniform_radius"
                   and r["strategy"] == "adaptive")
    inventory = fixtures()
    assert all(e.split in ("development", "optimization") for e in inventory.values())
    env = inventory["flight_assisted_optimization"]
    world = ground_world(env)
    assert world.airspace is None
    assert identity(env, world) == identity(env, ground_world(env))
    occupancy = world.occupancy.copy()
    occupancy[0, 0] = (int(occupancy[0, 0]) + 1) % 3
    assert identity(env, world) != identity(env, replace(world, occupancy=occupancy))
    _, calibration = resolve(uniform["algorithm"], uniform["recommended"]["profile"], context(env, world))
    assert calibration["target_candidate_degree"] == 16
    uniform["recommended"]["profile"]["degree"] = 12
    with pytest.raises(ValueError, match="approved checkpoint"):
        check_frozen(selected)


def test_quality_delta_only_pairs_successes_and_counts_deterministic_slots():
    def query(reachable, length, expected="feasible"):
        route = {"path_length_m": length, "rotation_rad": .2, "actions": 3, "rotations": 1}
        return {"name": expected, "status": "reached" if reachable else "missed_known_feasible",
                "expected": expected, "reachable": reachable, "routes": {"distance": route, "rotation": route}}

    panel = {"scene": [1, 2]}
    a = [{"environment": "scene", "seed": None, "queries": [query(True, 2.)]}]
    b = [{"environment": "scene", "seed": 1, "queries": [query(True, 2.25), query(True, 10., "unobserved")]},
         {"environment": "scene", "seed": 2, "queries": [query(False, None)]}]
    paired = compare(case_index(a, panel), case_index(b, panel))
    assert (paired["matched_feasible"], paired["both_reached"], paired["only_a"]) == (2, 1, 1)
    assert paired["b_minus_a_distance_path_length_m_median"] == .25
