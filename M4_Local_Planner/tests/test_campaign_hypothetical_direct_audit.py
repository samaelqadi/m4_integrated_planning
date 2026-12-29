from scripts.local_ticket_pilot import _build_cases
from local_planner.campaign import run_mission


def test_hypothetical_direct_route_collisions_are_separate_from_execution():
    item = next(case for case in _build_cases("development") if case.level == 4)
    record = run_mission(item.case, "global_replan_only", False)

    assert record["global_replans"] == 1
    assert record["provider_operations"]["execution_calls"] == 0
    assert record["unsafe_approvals"] == 0
    assert record["execution_collisions"] == 0
    assert record["oracle_operations"]["collisions"] == 0

    diagnostics = record["oracle_diagnostics"]
    assert diagnostics["hypothetical_direct_route_audit_calls"] == 1
    assert diagnostics["hypothetical_direct_route_collision_events"] == 2
    audit, = diagnostics["hypothetical_direct_route_audits"]
    assert audit["poses"][0][:3] == [item.case.start.x_m,
                                     item.case.start.y_m,
                                     item.case.start.z_m]
    assert audit["poses"][-1][:3] == [item.case.targets[0].x_m,
                                      item.case.targets[0].y_m,
                                      item.case.targets[0].z_m]
    assert {obstacle_id for _, obstacle_id in audit["collision_events"]} == {
        "foreground_occluder", "hidden_rear_blocker"}
