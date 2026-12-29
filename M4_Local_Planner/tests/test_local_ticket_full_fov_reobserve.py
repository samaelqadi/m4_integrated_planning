"""Regression for stationary turns that cannot add full-circle sensor coverage."""
from dataclasses import replace
import math

from local_planner.algorithms import LocalPlanner, _reobserve_rotations
from local_planner.providers import SimMotionControl
from scripts.local_ticket_pilot import _build_cases, _ticket


def test_full_fov_unknown_region_does_not_generate_stationary_reobserve_turns():
    item = next(case for case in _build_cases("development") if case.level == 2)
    scenario = item.case
    ticket = _ticket(scenario)
    evidence = scenario.observe(scenario.start, 0, map_revision=1,
        obstacle_revision=1, localization_revision=1)
    assert evidence.sensor_fov_rad == math.tau
    assert evidence.unknown_regions

    counters = {}
    rotations = _reobserve_rotations(
        ((ticket.source.xyz(), ticket.target.xyz()),), ticket,
        scenario.capabilities(True), counters, evidence)
    assert rotations == []
    assert counters["reobserve_full_fov_suppressed"] == 1

    # A limited-FOV sensor still gains a new view from an authorized in-place turn.
    limited_fov = replace(evidence, sensor_fov_rad=math.pi / 2)
    assert _reobserve_rotations(
        ((ticket.source.xyz(), ticket.target.xyz()),), ticket,
        scenario.capabilities(True), {}, limited_fov)


def test_static_blocker_reobserve_excludes_direct_prefix_when_detour_prefix_is_safe():
    item = next(case for case in _build_cases("development") if case.level == 2)
    scenario = item.case
    capabilities = scenario.capabilities(False)
    ticket = _ticket(scenario)
    evidence = scenario.observe(scenario.start, 0, map_revision=1,
        obstacle_revision=1, localization_revision=1)

    class Quote:
        def quote(self, trajectory):
            # Test double for the quote interface. Campaign evaluation uses
            # the unchanged integrated V5 adapter to price these candidates.
            return math.fsum(trajectory.durations_s)

    planner = LocalPlanner("deterministic_trajectory_sampling",
        SimMotionControl(capabilities), Quote())
    decision = planner.plan(ticket, evidence, scenario.start)

    assert decision["kind"] == "EXECUTE"
    assert decision["source"] == "local_prefix_to_reobserve"
    endpoint = decision["trajectory"].poses[-1]
    assert abs(endpoint.y_m - scenario.start.y_m) > 0.4
    assert planner.counters["reobserve_static_direct_blocked"] == 1
    assert planner.counters["reobserve_alternative_prefix_candidates"] > 0
