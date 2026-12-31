"""Independent outer bound on continuous reachable panoramic observation.

The oracle treats every configuration cell not proven impossible as traversable,
allows diagonal connectivity and arbitrary heading, and retains a viewpoint
whenever any position in its closed square could satisfy each individual
sensor ray sample. These relaxations overestimate the reachable observations.
No result from this oracle is published to the motion or exploration planners.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import label


def possible_centres(grid, pitch, radius, start, subdivisions):
    rows, cols = grid.shape
    step = pitch / subdivisions
    y, x = np.indices((rows * subdivisions, cols * subdivisions))
    x = (x + .5) * step
    y = (y + .5) * step
    half = step / 2
    # A closed square is excluded only if every centre in it intersects the
    # supplied circular footprint with a true non-free raster cell or boundary.
    possible = ((x + half >= radius) & (x - half <= cols * pitch - radius) &
                (y + half >= radius) & (y - half <= rows * pitch - radius))
    tolerance = 1e-10
    for iy, ix in np.argwhere(grid != 0):
        lo_x, lo_y = ix * pitch, iy * pitch
        hi_x, hi_y = lo_x + pitch, lo_y + pitch
        # Maximum distance to the rectangle over the centre square is bounded
        # by the coordinate-wise maximum at its corners.
        dx = np.maximum.reduce((lo_x - (x - half), (x + half) - hi_x, np.zeros_like(x)))
        dy = np.maximum.reduce((lo_y - (y - half), (y + half) - hi_y, np.zeros_like(y)))
        possible &= dx*dx + dy*dy >= (radius - tolerance)**2
    components, _ = label(possible, structure=np.ones((3, 3), dtype=bool))
    iy, ix = (math.floor(start[1] / step), math.floor(start[0] / step))
    root = components[iy, ix]
    if not root:
        raise ValueError('start is outside conservative reachable configuration space')
    connected = components == root
    return np.column_stack((x[connected], y[connected])), half, int(connected.sum())


def remove_proven_blocked(centres, half, grid, pitch, footprint):
    """Discard fully blocked sub-squares without removing possible centres."""
    if not len(centres):
        return centres
    limit = np.asarray(grid.shape[::-1]) * pitch
    centres = centres[np.all((centres + half >= footprint) &
                              (centres - half <= limit - footprint), axis=1)]
    for iy, ix in np.argwhere(grid != 0):
        if not len(centres):
            break
        low=np.asarray((ix,iy))*pitch
        high=low+pitch
        gap=np.maximum(np.maximum(low-(centres-half),(centres+half)-high),0.)
        centres=centres[np.einsum('ij,ij->i',gap,gap) >= (footprint-1e-10)**2]
    return centres


def visible_outer_bound(grid, pitch, radius, centres, half, target, max_depth, footprint):
    """Retain all squares where a panorama could possibly see target's centre."""
    target = np.asarray(target)
    height, width = grid.shape
    # Integral image gives existence of at least one free raster cell in the
    # rectangle of possible ray samples without using any unknown as occupied
    # except the independent true non-free cells, which block the actual sensor.
    integral = np.pad((grid == 0).astype(np.int32), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
    fractions = np.arange(1, math.ceil(2 * radius / pitch)) / math.ceil(2 * radius / pitch)
    eps = 1e-10
    examined = 0
    for depth in range(max_depth + 1):
        if not len(centres):
            return False, examined, None
        # Minimum distance from a point to a closed square.
        distance = np.maximum(np.abs(centres - target) - half, 0.)
        centres = centres[np.einsum('ij,ij->i', distance, distance) <= (radius + eps)**2]
        examined += len(centres)
        for f in fractions:
            if not len(centres):
                return False, examined, None
            middle = (1. - f) * centres + f * target
            span = (1. - f) * half
            lo = np.floor((middle - span - eps) / pitch).astype(int)
            hi = np.floor((middle + span + eps) / pitch).astype(int)
            lo = np.clip(lo, (0, 0), (width-1, height-1))
            hi = np.clip(hi, (0, 0), (width-1, height-1))
            x0, y0 = lo.T
            x1, y1 = (hi+1).T
            centres = centres[(integral[y1,x1] - integral[y0,x1] - integral[y1,x0] + integral[y0,x0]) > 0]
        if not len(centres):
            return False, examined, None
        if depth:
            centres = remove_proven_blocked(centres,half,grid,pitch,footprint)
            if not len(centres):
                return False, examined, None
        if depth == max_depth:
            return True, examined, centres[0].tolist()
        half /= 2.
        centres = (centres[:,None,:]+np.asarray(((-half,-half),(-half,half),(half,-half),(half,half)))).reshape(-1,2)
    raise AssertionError('unreachable')


def audit(row, env, start, smoke, subdivisions=8, depth=3):
    from local_planner.contracts import Pose, Mode
    truth = env.observed_world()
    floor = smoke.Sensor(truth.occupancy, truth.geometry.resolution_m)
    smoke._panoramic_scan(floor, (*start, 0., 0., smoke.NodeMode.WALK))
    for dispatch in row.get('combined_dispatches',row['dispatches']):
        poses = tuple(Pose(*p[:4], Mode(p[4])) for p in dispatch['executed_poses'])
        for p in smoke._traversed_observation_poses(poses, floor.pitch/2):
            smoke._panoramic_scan(floor, p)
        selected = dispatch.get('selected_observation_pose')
        if selected is not None:
            # A selected view is legal only within an independently audited
            # executed segment, never simply because Mapping requested it.
            assert smoke._confirmed_edge_observation(poses, selected) is not None
            smoke._panoramic_scan(floor, (*selected[:4], smoke.NodeMode(selected[4])))
        if poses:
            p=poses[-1]
            smoke._panoramic_scan(floor, (*p.xyz(),p.yaw_rad,smoke.NodeMode.WALK))
    assert int(floor.mask.sum()) == row['observation_publications'][-1]['observed_ground_cells']
    # Match the actual graph's supplied conservative disk model. This is an
    # independent reachability definition for this provider, not a hardware claim.
    footprint = env.config.walk.footprint_radius_m
    assert math.isclose(footprint,row['graph_ground_footprint_radius_m'])
    disk_centres, half, connected_count = possible_centres(floor.grid,floor.pitch,footprint,start,subdivisions)
    missing = (floor.grid == 0) & ~floor.mask
    unresolved=[]
    query_count=0
    for target in floor.points[missing.ravel()]:
        possible, examined, witness = visible_outer_bound(floor.grid,floor.pitch,smoke.SPEC['range_m'],
                                                           disk_centres,half,target,depth,footprint)
        query_count+=examined
        if possible:
            unresolved.append({'cell':target.tolist(),'optimistic_viewpoint':witness})
    return {'raw_missing_free_cells':int(missing.sum()),'certified_unobservable':int(missing.sum())-len(unresolved),
            'remaining_potentially_observable':len(unresolved),'potential_witnesses':unresolved,
            'graph_footprint_radius_m':footprint,'configuration_square_m':2*half,'visibility_refinement_depth':depth,
            'connected_outer_squares':connected_count,'visibility_square_queries':query_count,
            'reachable_observation_exhausted':not unresolved}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixture',type=Path);parser.add_argument('row',type=Path);parser.add_argument('output',type=Path)
    parser.add_argument('--subdivisions',type=int,default=8);parser.add_argument('--depth',type=int,default=3)
    opts=parser.parse_args()
    sys.path.append(str(opts.fixture.resolve()))
    import local_planner
    local_planner.__path__.append(str(opts.fixture.resolve()/'local_planner'))
    from run_complex import describe,smoke
    row=json.loads(opts.row.read_text())
    env,start,*_=describe(row['family'],row['scenario_index'])
    result=audit(row,env,start,smoke,opts.subdivisions,opts.depth)
    opts.output.write_text(json.dumps(result,indent=2)+'\n')
    print(result,flush=True)
