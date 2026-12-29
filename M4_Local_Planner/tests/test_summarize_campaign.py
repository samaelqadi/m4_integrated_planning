from scripts.summarize_campaign import pareto_front


def row(method, *, coverage, distance, repeats, geometry, candidates, quotes,
        memory, unsafe=0, collisions=0):
    return {"scenario": method, "method": method, "rotation_enabled": True,
        "rotation_cost_per_rad": .5, "completed": False,
        "coverage_fraction": coverage, "movement_distance_m": distance,
        "repeated_path_segments": repeats, "decisions": 1,
        "unsafe_approvals": unsafe, "execution_collisions": collisions,
        "fault_events": 0, "recovered_faults": 0,
        "peak_traced_bytes": memory,
        "local_operations": {"geometry_segments": geometry,
            "candidate_trajectories": candidates,"v5_quote_requests": quotes}}


def test_pareto_omits_unobserved_recovery_and_completed_cost_axes():
    arms={
        "dominant":[row("a",coverage=.8,distance=2.,repeats=0,geometry=10,
                         candidates=3,quotes=2,memory=100)],
        "dominated":[row("b",coverage=.7,distance=3.,repeats=1,geometry=20,
                          candidates=4,quotes=4,memory=200)],
        "unsafe":[row("c",coverage=1.,distance=1.,repeats=0,geometry=1,
                       candidates=1,quotes=1,memory=50,unsafe=1)],
    }

    result=pareto_front(arms)

    assert result["nondominated"]==["dominant"]
    assert "fault_recovery_rate" in result["omitted_not_available"]
    assert "completed_mission_v5_cost_median" in result["omitted_not_available"]
    assert result["safety_rejected"]==["unsafe"]
