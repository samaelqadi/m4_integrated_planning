"""Edge observation fallback retains the actual graph and V5 movement costs."""
from integration.exploration import edge_observation_target


def test_interior_views_target_actual_reachable_edges_and_respect_v5():
    states={1:(0.,0.,0.,0.,"WALK"),2:(1.,0.,0.,0.,"WALK"),
            3:(0.,1.,0.,0.,"WALK"),4:(1.,1.,0.,0.,"WALK"),
            5:(10.,0.,0.,0.,"WALK"),6:(11.,0.,0.,0.,"WALK")}
    edges=[(10,1,2,4.,"FORWARD"),(11,1,3,1.,"ROTATE"),
           (12,3,4,1.,"FORWARD"),(13,5,6,.1,"FORWARD")]
    def visible(samples):
        return set(samples)
    result=edge_observation_target(states,edges,1,visible,.25)
    assert (result["edge_id"],result["source_id"],result["target_id"])==(12,3,4)
    next_result=edge_observation_target(states,edges,1,visible,.25,[result["pose_key"]])
    assert next_result["edge_id"]==10
    assert edge_observation_target(states,edges,1,lambda points:set(),.25) is None


def test_retreat_nominates_existing_reachable_node_and_respects_directed_cost():
    from integration.exploration import retreat_target
    states={1:(3.,0.,0.,0.,"WALK"),2:(2.,0.,0.,0.,"WALK"),
            3:(1.,0.,0.,0.,"WALK"),4:(1.,0.,0.,1.,"WALK"),5:(0.,0.,0.,0.,"WALK")}
    edges=[(1,1,2,1.,"FORWARD"),(2,2,3,5.,"FORWARD"),(3,2,4,2.,"FORWARD"),(4,5,1,1.,"FORWARD")]
    assert retreat_target(states,edges,1,(0.,0.,0.))==4
    assert retreat_target(states,edges,1,(0.,0.,0.),[states[4]])==3
    assert retreat_target(states,edges,1,(3.,0.,0.)) is None


def test_local_observation_approach_retains_existing_graph_edge():
    from integration.exploration import local_observation_approach
    states={1:(0.,0.,0.,0.,"WALK"),2:(1.,0.,0.,0.,"WALK"),3:(2.,0.,0.,0.,"WALK")}
    edges=[(11,1,2,1.,"FORWARD"),(12,2,3,1.,"FORWARD")]
    view=(1.2,.2,0.)
    decision=local_observation_approach(states,edges,1,[(view,2)],lambda a,b:True,max_distance_m=.5)
    assert decision["source_id"]==2 and decision["edge_id"]==12 and decision["target_id"]==3
    assert decision["waypoint"]==view
    assert local_observation_approach(states,edges,1,[(view,2)],lambda a,b:False) is None
    guarded=local_observation_approach(states,edges,1,[(view,2)],lambda a,b:(True,-.4),max_distance_m=.5)
    assert guarded["departure_yaw_rad"]==-.4
