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
