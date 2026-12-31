"""Frontier viewpoints from observed occupancy only. No motion authorization."""
import math
import numpy as np
from scipy.ndimage import binary_dilation
from scipy.spatial import cKDTree


def candidates(states, seen, observations, radius, near):
    result=set()
    for grid,origin,pitch in observations:
        if grid.ndim == 3 and not any(p[4] == "FLY" for p in states.values()):
            continue
        # Unknown cells bordering confirmed free space, never movement cells.
        cells=np.argwhere((grid==-1) & binary_dilation(grid==0))[:,::-1]
        if not len(cells):
            continue
        dim=grid.ndim
        points=origin+(cells+.5)*pitch
        tree=cKDTree(points)
        groups={}
        for i,p in states.items():
            if p in seen or (dim==3 and p[4]!='FLY'):
                continue
            groups.setdefault(p[:dim],[]).append((i,p[3]))
        if not groups:
            continue
        nearby=tree.query_ball_point(list(groups),radius)
        steps=math.ceil(2*radius/pitch)
        fractions=np.arange(1,steps)/steps
        for (start,poses),ids in zip(groups.items(),nearby):
            if not ids:
                continue
            delta=points[ids]-start
            # An unknown endpoint can be sensed, but cannot be seen through.
            ray=(np.asarray(start)-origin+delta[:,None,:]*fractions[None,:,None])/pitch
            indices=np.floor(ray).astype(int)
            if (indices<0).any() or (indices>=grid.shape[::-1]).any():
                continue
            free=grid[tuple(indices.T[::-1])].T==0
            visible=np.all(free | np.all(indices==cells[ids,None,:],axis=2),axis=1)
            d=delta[visible]
            if not len(d):
                continue
            if np.any(np.sum(d*d,axis=1)<=near**2):
                result.update(i for i,_ in poses)
                continue
            for i,yaw in poses:
                if np.any(d[:,0]*math.cos(yaw)+d[:,1]*math.sin(yaw)>=0):
                    result.add(i)
    return result


def _directed_walk_costs(states,edges,anchor):
    import heapq
    from collections import defaultdict
    adjacency=defaultdict(list)
    for _,a,b,weight,move in edges:
        if move in ("FORWARD","ROTATE") and states[a][4]==states[b][4]=="WALK":
            adjacency[a].append((b,weight))
    costs={anchor:0.}
    queue=[(0.,anchor)]
    while queue:
        cost,node=heapq.heappop(queue)
        if cost!=costs[node]:
            continue
        for target,weight in adjacency[node]:
            total=cost+weight
            if total<costs.get(target,math.inf):
                costs[target]=total
                heapq.heappush(queue,(total,target))
    return costs


def edge_observation_target(states, directed_edges, anchor, visible_views, sample_step_m, attempted=(),
                            *, interior_view=None):
    """Select an existing walk edge with an observable interior viewpoint.

    directed_edges contains (edge ID, source ID, target ID, V5 weight, movement).
    Sampled points are observation queries only. The returned source and target
    are actual graph IDs; the native planner retains weighted route selection.
    An optional Mapping query can find a narrow interior view after the regular
    samples are exhausted. Its returned pose is for observation only.
    """
    if anchor not in states or not math.isfinite(sample_step_m) or sample_step_m<=0:
        return None
    edges=list(directed_edges)
    costs=_directed_walk_costs(states,edges,anchor)
    samples={}
    sample_edges={}
    eligible_edges=[]
    attempted=set(attempted)
    for edge,a,b,weight,move in edges:
        if move!="FORWARD" or a not in costs:
            continue
        source,target=states[a],states[b]
        key=(source,target)
        if key in attempted:
            continue
        eligible_edges.append((costs[a]+weight,edge,a,b,key))
        count=max(1,math.ceil(math.dist(source[:3],target[:3])/sample_step_m))
        for index in range(1,count):
            fraction=index/count
            position=tuple(x+(y-x)*fraction for x,y in zip(source[:3],target[:3]))
            sample=len(samples)
            samples[sample]=(*position,source[3],source[4])
            sample_edges[sample]=(costs[a]+weight,edge,a,b,key,samples[sample])
    visible=visible_views(samples) if samples else ()
    selected=min((sample_edges[i] for i in visible),default=None)
    if selected is None and interior_view is not None:
        for candidate in sorted(eligible_edges):
            pose=interior_view(*candidate[-1])
            if pose is not None:
                selected=(*candidate,pose)
                break
    if selected is None:
        return None
    _,edge,source,target,key,pose=selected
    return {"edge_id":edge,"source_id":source,"target_id":target,"pose_key":key,
            "observation_pose":pose}


def retreat_target(states,directed_edges,anchor,reference,attempted=()):
    """Nominate an existing reachable WALK state near a confirmed prior position.

    Recovery targets are chosen by spatial closeness to the caller's confirmed
    retreat reference and then actual weighted graph cost. The native planner
    chooses every movement and Local Planner authorizes each directed ticket.
    """
    if anchor not in states:
        return None
    costs=_directed_walk_costs(states,directed_edges,anchor)
    current=states[anchor][:3]
    previous_distance=math.dist(current,reference)
    attempted=set(attempted)
    candidates=((math.dist(states[node][:3],reference),cost,node) for node,cost in costs.items()
                if states[node] not in attempted and states[node][:3]!=current
                and math.dist(states[node][:3],reference)<previous_distance-1e-9)
    selected=min(candidates,default=None)
    return selected[2] if selected is not None else None


def local_observation_approach(states,directed_edges,anchor,views,supports_approach,
                               attempted=(),max_distance_m=1.2):
    """Select a reachable graph approach and a Mapping-supplied local viewpoint.

    No pose is inserted into the graph. The native planner must issue an actual
    directed edge from the chosen source before Local Planner may propose the
    requested modified movement. Route ranking uses existing V5 graph weights.
    """
    from collections import defaultdict
    from scipy.spatial import cKDTree
    if anchor not in states or not views:
        return None
    edges=list(directed_edges)
    costs=_directed_walk_costs(states,edges,anchor)
    outgoing=defaultdict(list)
    for edge,a,b,weight,move in edges:
        if move in ("FORWARD","ROTATE") and a in costs:
            outgoing[a].append((move,weight,edge,b))
    if not outgoing:
        return None
    nodes=sorted(outgoing,key=lambda node:(costs[node],node))
    attempted=set(attempted)
    # Group equivalent observation gain. Prefer existing V5 route cost and a
    # small heading correction among locally feasible approaches.
    by_gain=defaultdict(list)
    for view,gain in views:
        by_gain[gain].append(view)
    for gain in sorted(by_gain,reverse=True):
        positions=by_gain[gain]
        tree=cKDTree(positions)
        for node in nodes:
            source=states[node]
            candidates=[]
            for index in tree.query_ball_point(source[:3],max_distance_m):
                view=positions[index]
                if (source,view) in attempted:
                    continue
                length=math.dist(source[:3],view)
                if length<=1e-6:
                    continue
                yaw=math.atan2(view[1]-source[1],view[0]-source[0])
                turn=abs(math.remainder(yaw-source[3],math.tau))
                candidates.append((turn,length,view))
            for _,_,view in sorted(candidates):
                support=supports_approach(source,view)
                if not support:
                    continue
                _,_,edge,target=min(outgoing[node],key=lambda item:(item[0]!="FORWARD",math.dist(states[item[3]][:3],view),item[1],item[2]))
                result={"source_id":node,"target_id":target,"edge_id":edge,"source_pose":source,"waypoint":view}
                if isinstance(support,tuple):
                    result["departure_yaw_rad"]=support[1]
                    if len(support)>2:
                        result["departure_xyz"]=support[2]
                    if len(support)>3:
                        result["departure_pose_yaw_rad"]=support[3]
                return result
    return None
