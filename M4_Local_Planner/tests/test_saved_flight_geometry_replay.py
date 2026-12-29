from scripts.audit_saved_flight_geometry import _lowest_cost


def _edge(edge_id, target, kind, weight):
    return {"edge_id":edge_id,"target_node_id":target,
            "motion":{"movement":kind},"v5_weight":{"weight":weight}}


def test_route_cost_uses_directed_full_flight_and_both_transition_prices():
    graph={1:[_edge(1,2,"TAKEOFF",3.),_edge(2,5,"FORWARD",6.),
              _edge(3,3,"FLY",.1)],
           2:[_edge(4,3,"FLY",1.)],
           3:[_edge(5,4,"FLY",1.),_edge(6,5,"FORWARD",.1)],
           4:[_edge(7,5,"LAND",3.)]}
    assert _lowest_cost(graph,1,5,False)=={"cost_v5":6.,"edge_ids":[2]}
    assert _lowest_cost(graph,1,5,True)=={"cost_v5":8.,"edge_ids":[1,4,5,7]}


def test_republished_airborne_route_requires_a_directed_landing_without_a_second_takeoff():
    revised={2:[_edge(19,4,"FLY",1.5),_edge(20,5,"FORWARD",.2)],
             4:[_edge(21,5,"LAND",2.)]}

    assert _lowest_cost(revised,2,5,True,initial_stage=2)=={"cost_v5":3.5,"edge_ids":[19,21]}
    assert _lowest_cost(revised,2,5,True) is None
    revised[4]=[]
    assert _lowest_cost(revised,2,5,True,initial_stage=2) is None
