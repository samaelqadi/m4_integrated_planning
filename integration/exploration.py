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


def edge_observation_target(states, directed_edges, anchor, visible_views, sample_step_m, attempted=()):
    """Select an existing walk edge with an observable interior viewpoint.

    directed_edges contains (edge ID, source ID, target ID, V5 weight, movement).
    Sampled points are observation queries only. The returned source and target
    are actual graph IDs; the native planner retains weighted route selection.
    """
    import heapq
    from collections import defaultdict

    if anchor not in states or not math.isfinite(sample_step_m) or sample_step_m<=0:
        return None
    adjacency=defaultdict(list)
    edges=list(directed_edges)
    for edge,a,b,weight,move in edges:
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
    samples={}
    sample_edges={}
    attempted=set(attempted)
    for edge,a,b,weight,move in edges:
        if move!="FORWARD" or a not in costs:
            continue
        source,target=states[a],states[b]
        key=(source,target)
        if key in attempted:
            continue
        count=max(1,math.ceil(math.dist(source[:3],target[:3])/sample_step_m))
        for index in range(1,count):
            fraction=index/count
            position=tuple(x+(y-x)*fraction for x,y in zip(source[:3],target[:3]))
            sample=len(samples)
            samples[sample]=(*position,source[3],source[4])
            sample_edges[sample]=(costs[a]+weight,edge,a,b,key)
    if not samples:
        return None
    visible=visible_views(samples)
    selected=min((sample_edges[i] for i in visible),default=None)
    if selected is None:
        return None
    _,edge,source,target,key=selected
    return {"edge_id":edge,"source_id":source,"target_id":target,"pose_key":key}
