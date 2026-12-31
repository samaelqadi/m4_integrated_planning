"""Observed-map visibility queries for continuous straight edge interiors."""
import math

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt, label
from scipy.spatial import cKDTree


class EdgeVisibility:
    """Find an interior viewpoint under the fixture's panoramic ray model.

    Each ray sample moves linearly along the edge. Its raster cell can change
    only at a grid-line crossing, so testing the open intervals between such
    crossings detects narrow views missed by uniform trajectory samples.
    This provider receives observed occupancy only.
    """

    def __init__(self, grid, pitch, radius, *, excluded=None, offset=0., frontier_only=False):
        from scripts.rescue_relevance import relevant_unknown
        self.grid = np.asarray(grid)
        self.pitch = pitch
        self.radius = radius
        unknown = relevant_unknown(self.grid, excluded)
        steps = math.ceil(2 * radius / pitch)
        if frontier_only and not offset and steps >= 2:
            # On a known-free directed edge, any visible unknown endpoint
            # must touch a known-free cell. Consecutive ray samples are at most
            # half a cell apart, including the sensor origin and the endpoint.
            unknown &= binary_dilation(self.grid == 0,structure=np.ones((3,3),dtype=bool))
        self.cells = np.argwhere(unknown)[:, ::-1]
        self.points = (self.cells + .5) * pitch
        self.tree = cKDTree(self.points) if len(self.points) else None
        self.fractions = np.arange(1, steps) / steps
        self.boundaries = tuple(np.arange(count + 1) * pitch for count in self.grid.shape[::-1])
        self.free_integral = np.pad((self.grid == 0).astype(np.int32), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        self.offsets = [(0., 0.)]
        if offset:
            self.offsets.extend(((offset, 0.), (-offset, 0.), (0., offset), (0., -offset)))
        self.cache = {}

    def _fraction(self, start, delta, target, target_cell):
        length_sq = float(delta @ delta)
        relative = target - start
        middle = float(relative @ delta) / length_sq
        cross = relative - middle * delta
        remaining = self.radius**2 - float(cross @ cross)
        if remaining <= 0.:
            return None
        half = math.sqrt(remaining / length_sq)
        left, right = max(0., middle - half), min(1., middle + half)
        if right - left <= 1e-12:
            return None
        # Break the interval at every ray/voxel boundary. Using midpoints
        # avoids relying on an ambiguous zero-width or tangential observation.
        starts = (1. - self.fractions[:, None]) * start + self.fractions[:, None] * target
        directions = (1. - self.fractions[:, None]) * delta
        # Any sample whose entire possible bounding rectangle is opaque
        # proves that no position on the edge can see this particular target.
        first, last = starts + left * directions, starts + right * directions
        low = np.floor((np.minimum(first,last)-1e-10)/self.pitch).astype(int)
        high = np.floor((np.maximum(first,last)+1e-10)/self.pitch).astype(int)
        low = np.clip(low,(0,0),np.asarray(self.grid.shape[::-1])-1)
        high = np.clip(high,(0,0),np.asarray(self.grid.shape[::-1])-1)
        x0,y0 = low.T
        x1,y1 = (high+1).T
        integral = self.free_integral
        free = integral[y1,x1]-integral[y0,x1]-integral[y1,x0]+integral[y0,x0]
        contains_target = np.all((low<=target_cell)&(target_cell<=high),axis=1)
        if np.any((free==0)&~contains_target):
            return None
        cuts = [left, right]
        for axis, boundaries in enumerate(self.boundaries):
            if delta[axis] == 0.:
                continue
            crossing = (boundaries[None, :] - starts[:, axis, None]) / directions[:, axis, None]
            cuts.extend(crossing[(crossing > left) & (crossing < right)])
        cuts = np.unique(cuts)
        candidates = (cuts[:-1] + cuts[1:]) / 2.
        candidates = candidates[np.diff(cuts) > 1e-12]
        for base, direction in zip(starts, directions):
            if not len(candidates):
                return None
            cells = np.floor((base + candidates[:, None] * direction) / self.pitch).astype(int)
            inside = np.all((cells >= 0) & (cells < self.grid.shape[::-1]), axis=1)
            valid = np.zeros(len(candidates), dtype=bool)
            selected = cells[inside]
            valid[inside] = (self.grid[tuple(selected.T[::-1])] == 0) | np.all(selected == target_cell, axis=1)
            candidates = candidates[valid]
        return float(candidates[len(candidates)//2]) if len(candidates) else None

    def __call__(self, source, target):
        key = (source[:2], target[:2])
        if key in self.cache:
            fraction = self.cache[key]
        else:
            fraction = None
            if self.tree is not None:
                base = np.asarray(source[:2])
                delta = np.asarray(target[:2]) - base
                length = np.linalg.norm(delta)
                if length > 0.:
                    for offset in self.offsets:
                        start = base + offset
                        indices = self.tree.query_ball_point(start + delta/2., self.radius + length/2.)
                        for i in sorted(indices):
                            fraction = self._fraction(start, delta, self.points[i], self.cells[i])
                            if fraction is not None:
                                break
                        if fraction is not None:
                            break
            self.cache[key] = fraction
        if fraction is None:
            return None
        return (*tuple(a + (b-a)*fraction for a,b in zip(source[:3],target[:3])), source[3], source[4])


def local_viewpoints(grid,pitch,radius,support_state,*,subdivisions=16,excluded=None,
                     reachable_start=None,footprint_radius=None,optimistic=False,include_signatures=False):
    """Supply exact visible, support-checked local viewpoints from observed data.

    The Mapping provider identifies unknown boundary cells. Candidate positions
    are sampled only in observed free cells; an external support provider must
    accept each candidate. These positions are requests, never graph nodes.
    """
    from scripts.rescue_relevance import relevant_unknown
    grid=np.asarray(grid)
    unknown=relevant_unknown(grid,excluded)
    if not optimistic:
        unknown &= binary_dilation(grid==0,structure=np.ones((3,3),dtype=bool))
    cells=np.argwhere(unknown)[:,::-1]
    if not len(cells):
        return ()
    step=pitch/subdivisions
    ys,xs=np.indices((grid.shape[0]*subdivisions,grid.shape[1]*subdivisions))
    points=np.column_stack(((xs.ravel()+.5)*step,(ys.ravel()+.5)*step))
    possible=grid[ys//subdivisions,xs//subdivisions]==0
    if reachable_start is not None and footprint_radius is not None:
        # Outer approximation of the known-support component. A fine square
        # is provably blocked when an occupied pixel centre lies within the
        # footprint of every point in the square. Eight-neighbour connectivity
        # preserves possible continuous passages, including corner crossings.
        distance=distance_transform_edt(np.pad(possible,1,constant_values=False),sampling=step)[1:-1,1:-1]
        possible &= distance >= max(0.,footprint_radius-step/math.sqrt(2.)-1e-10)
        components,_=label(possible,structure=np.ones((3,3),dtype=bool))
        x,y=(int(v/step) for v in reachable_start[:2])
        component=components[y,x]
        if not component:
            return ()
        possible=components==component
    points=points[possible.ravel()]
    gains=np.zeros(len(points),dtype=np.int32)
    signatures={}
    steps=math.ceil(2*radius/pitch)
    fractions=np.arange(1,steps)/steps
    for target_cell in cells:
        target=(target_cell+.5)*pitch
        delta=target-points
        indices=np.flatnonzero(np.einsum('ij,ij->i',delta,delta)<=radius**2)
        for f in fractions:
            if not len(indices):
                break
            ray=np.floor((points[indices]+f*delta[indices])/pitch).astype(int)
            ray_values=grid[tuple(ray.T[::-1])]
            # Unknown is never traversable support. An optimistic observation
            # request may, however, test whether an unknown ray is transparent.
            # Known occupied cells still block every such prediction.
            clear=ray_values<=0 if optimistic else ray_values==0
            valid=clear|np.all(ray==target_cell,axis=1)
            indices=indices[valid]
        gains[indices]+=1
        if include_signatures and len(indices):
            rays=np.floor((points[indices,None,:]+fractions[None,:,None]*(target-points[indices])[:,None,:])/pitch).astype(int)
            ids=rays[:,:,1]*grid.shape[1]+rays[:,:,0]
            target_id=int(target_cell[1]*grid.shape[1]+target_cell[0])
            for index,ray in zip(indices,ids):
                signatures.setdefault(index,[]).append((target_id,tuple(map(int,ray))))
    results=[]
    for i in np.flatnonzero(gains):
        z=support_state(*points[i])
        if z is not None:
            result=((*map(float,points[i]),float(z)),int(gains[i]))
            results.append((*result,tuple(signatures[i])) if include_signatures else result)
    if include_signatures and not optimistic:
        # Some narrow openings admit an observation only within a small
        # fraction of a raster sample. Refine only frontier targets with no
        # supported viewpoint on the normal lattice, using conservative
        # ray-square bounds before testing exact centre rays.
        from collections import Counter
        found=Counter(ray[0] for _,_,rays in results for ray in rays)
        for cell in cells:
            target_id=int(cell[1]*grid.shape[1]+cell[0])
            if found[target_id]>=16:
                continue
            results.extend(_refine_target(grid,pitch,radius,points,step/2,cell,support_state))
    return tuple(results)


def _refine_target(grid,pitch,radius,points,half,target_cell,support_state,max_depth=7):
    target=(target_cell+.5)*pitch
    steps=math.ceil(2*radius/pitch)
    fractions=np.arange(1,steps)/steps
    # For every ray sample, entire closed position squares which cannot
    # intersect known-free or target raster cells are impossible viewpoints.
    allowed=(grid==0).copy();allowed[target_cell[1],target_cell[0]]=True
    integral=np.pad(allowed.astype(np.int32),((1,0),(1,0))).cumsum(0).cumsum(1)
    limit=np.asarray(grid.shape[::-1])-1
    target_id=int(target_cell[1]*grid.shape[1]+target_cell[0])
    candidates=points
    for depth in range(max_depth+1):
        delta=np.maximum(np.abs(candidates-target)-half,0.)
        candidates=candidates[np.einsum('ij,ij->i',delta,delta)<=(radius+1e-10)**2]
        for fraction in fractions:
            if not len(candidates):
                return []
            middle=(1.-fraction)*candidates+fraction*target
            span=(1.-fraction)*half
            low=np.clip(np.floor((middle-span-1e-10)/pitch).astype(int),(0,0),limit)
            high=np.clip(np.floor((middle+span+1e-10)/pitch).astype(int),(0,0),limit)
            x0,y0=low.T;x1,y1=(high+1).T
            candidates=candidates[integral[y1,x1]-integral[y0,x1]-integral[y1,x0]+integral[y0,x0]>0]
        if not len(candidates):
            return []
        delta=target-candidates
        exact=np.flatnonzero(np.einsum('ij,ij->i',delta,delta)<=radius**2)
        for f in fractions:
            if not len(exact):
                break
            ray=np.floor((candidates[exact]+f*delta[exact])/pitch).astype(int)
            exact=exact[allowed[tuple(ray.T[::-1])]]
        results=[]
        for index in exact:
            point=candidates[index]
            z=support_state(*point)
            if z is None:
                continue
            ray=np.floor((point+fractions[:,None]*(target-point))/pitch).astype(int)
            signature=(target_id,tuple(map(int,ray[:,1]*grid.shape[1]+ray[:,0])))
            results.append(((*map(float,point),float(z)),1,(signature,)))
        if len(results)>=16 or depth==max_depth:
            return results
        if depth<max_depth:
            half/=2.
            candidates=(candidates[:,None,:]+np.asarray(((-half,-half),(-half,half),(half,-half),(half,half)))).reshape(-1,2)
    return []


def optimistic_ray_signatures(grid,pitch,radius,position,excluded=None):
    """Exact static-sensor rays attempted at an actually executed viewpoint."""
    from scripts.rescue_relevance import relevant_unknown
    grid=np.asarray(grid)
    cells=np.argwhere(relevant_unknown(grid,excluded))[:,::-1]
    points=(cells+.5)*pitch
    origin=np.asarray(position[:2])
    delta=points-origin
    ids=np.flatnonzero(np.einsum('ij,ij->i',delta,delta)<=radius**2)
    steps=math.ceil(2*radius/pitch)
    fractions=np.arange(1,steps)/steps
    result=set()
    for i in ids:
        ray=np.floor((origin+fractions[:,None]*delta[i])/pitch).astype(int)
        if np.all((grid[tuple(ray.T[::-1])]<=0)|np.all(ray==cells[i],axis=1)):
            target_id=int(cells[i,1]*grid.shape[1]+cells[i,0])
            result.add((target_id,tuple(map(int,ray[:,1]*grid.shape[1]+ray[:,0]))))
    return result
