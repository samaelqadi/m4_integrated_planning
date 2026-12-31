"""Recover continuous observed-map visibility and verify actual execution binding."""
import math
import numpy as np

from integration.exploration import edge_observation_target
from local_planner.contracts import Pose, Mode
from scripts.edge_visibility import EdgeVisibility
from scripts.integrated_mission_smoke import _confirmed_edge_observation


def test_continuous_query_returns_a_visible_interior_point():
    grid=np.zeros((6,6),dtype=int)
    grid[2,1:4]=1
    grid[2,3]=0
    grid[4,3]=-1
    start=(.5,1.5,0.,0.,'WALK')
    end=(4.5,1.5,0.,0.,'WALK')
    query=EdgeVisibility(grid,1.,4.)
    pose=query(start,end)
    assert pose is not None and start[0]<pose[0]<end[0]
    target=np.array((3.5,4.5))
    assert np.linalg.norm(target-pose[:2])<=4.
    f=np.arange(1,8)/8
    cells=np.floor(np.asarray(pose[:2])+f[:,None]*(target-pose[:2])).astype(int)
    assert all(grid[y,x]==0 or (x,y)==(3,4) for x,y in cells)


def test_precise_view_fallback_keeps_actual_edge_ids_and_execution_pose():
    states={1:(0.,0.,0.,0.,'WALK'),2:(1.,0.,0.,0.,'WALK')}
    result=edge_observation_target(states,[(9,1,2,1.,'FORWARD')],1,lambda _:set(),.25,
        interior_view=lambda a,b:(.371,0.,0.,0.,'WALK'))
    assert result['edge_id']==9 and result['observation_pose'][0]==.371
    poses=(Pose(0.,0.,0.,0.,Mode.WALK),Pose(1.,0.,0.,0.,Mode.WALK))
    assert math.isclose(_confirmed_edge_observation(poses,result['observation_pose'])[0],.371)
    assert _confirmed_edge_observation((poses[0],Pose(.2,0.,0.,0.,Mode.WALK)),result['observation_pose']) is None
    assert _confirmed_edge_observation((poses[0],Pose(1.,.1,0.,0.,Mode.WALK)),result['observation_pose']) is None


def test_randomized_continuous_views_match_independent_ray_checks():
    rng=np.random.default_rng(433455)
    for _ in range(100):
        grid=rng.choice((-1,0,1),size=(8,8),p=(.12,.76,.12))
        start=(*rng.uniform(.1,7.9,size=2),0.,0.,'WALK')
        end=(*rng.uniform(.1,7.9,size=2),0.,0.,'WALK')
        radius=2.6
        query=EdgeVisibility(grid,1.,radius)
        fractions=np.arange(1,math.ceil(2*radius))/math.ceil(2*radius)
        unknown=np.argwhere(grid<0)[:,::-1]
        points=unknown+.5

        def visible(point):
            delta=points-point
            ids=np.flatnonzero(np.einsum('ij,ij->i',delta,delta)<=radius**2)
            for i in ids:
                indices=np.floor(point+fractions[:,None]*delta[i]).astype(int)
                clear=(grid[tuple(indices.T[::-1])]==0)|np.all(indices==unknown[i],axis=1)
                if clear.all():
                    return True
            return False

        pose=query(start,end)
        if pose is not None:
            assert visible(np.asarray(pose[:2]))
        # A non-boundary uniformly sampled witness is already sufficient to
        # demonstrate that the continuous interval query must find a view.
        elif any(visible(np.asarray(start[:2])+f*(np.asarray(end[:2])-start[:2]))
                 for f in np.arange(1,100)/100):
            raise AssertionError('interior visibility missed')


def test_optimistic_observation_never_adds_unknown_movement_support():
    from scripts.edge_visibility import local_viewpoints
    grid=np.array([[0,0,-1,-1], [0,0,-1,-1], [1,1,1,1]])
    def support(x,y):
        assert grid[int(y),int(x)]==0
        return 0.
    guaranteed=local_viewpoints(grid,1.,4.,support,subdivisions=2)
    optimistic=local_viewpoints(grid,1.,4.,support,subdivisions=2,optimistic=True)
    assert max(g for _,g in optimistic)>max(g for _,g in guaranteed)
    assert all(grid[int(p[1]),int(p[0])]==0 for p,_ in optimistic)
