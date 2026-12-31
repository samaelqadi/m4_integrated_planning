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
