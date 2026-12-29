"""Conservative vertical extrusion of the circular WALK envelope."""

from dataclasses import replace
import math

import numpy as np

from .airspace import VoxelOccupancy
from .analytic_geometry import Box, segment_box_distance
from .walk_graph import DeterministicWalkBuilder


def _indices(a, b, origin, size, count, expansion=0):
    start = math.floor((min(a,b)-expansion-origin)/size)-1
    stop = math.floor((max(a,b)+expansion-origin)/size)+2
    return range(max(0,start), min(count,stop))


def _gap(a, b, x, y, size):
    """segment_box_distance in plan view, with the closed form it reduces to for a point."""
    if a[0] == b[0] and a[1] == b[1]:
        return math.hypot(max(x-a[0], 0.0, a[0]-(x+size)), max(y-a[1], 0.0, a[1]-(y+size)))
    return segment_box_distance(a[:2],b[:2],Box((x,y),(x+size,y+size)))


def overhead_reason(world, a, b, radius, robot_height, policy):
    if policy == "off":
        return None
    air = world.airspace
    if air is None:
        return "overhead_data_missing" if policy == "known_free" else None

    ground = world.geometry
    spacing = ground.resolution_m
    z_min, z_max = sorted((a[2],b[2]))
    # Include intermediate terrain highs/lows. The vertical extrusion of the
    # entire sweep is conservative when the floor changes along a segment.
    gxs = _indices(a[0],b[0],ground.origin_x_m,spacing,ground.cols)
    gys = _indices(a[1],b[1],ground.origin_y_m,spacing,ground.rows)
    heights = world.elevation_m[gys.start:gys.stop,gxs.start:gxs.stop]
    heights = heights[np.isfinite(heights)]
    # Cells already inside [z_min, z_max] cannot widen it, so level floor needs no geometry.
    if heights.size and (heights.min() < z_min or heights.max() > z_max):
        for j in gys:
            for i in gxs:
                x = ground.origin_x_m+i*spacing
                y = ground.origin_y_m+j*spacing
                if _gap(a,b,x,y,spacing) <= 1e-9:
                    z = world.elevation_m[j,i]
                    if math.isfinite(z):
                        z_min,z_max = min(z_min,z),max(z_max,z)
    z_max += robot_height
    g = air.geometry
    lo, hi = g.origin_xyz_m, g.upper_xyz_m
    step = g.resolution_m
    if policy == "known_free" and (
            z_min < lo[2] or z_max > hi[2] or any(
                min(a[i],b[i])-radius < lo[i] or max(a[i],b[i])+radius > hi[i] for i in (0,1))):
        return "overhead_outside_observation"

    nz,ny,nx = g.shape_zyx
    xs = _indices(a[0],b[0],lo[0],step,nx,radius)
    ys = _indices(a[1],b[1],lo[1],step,ny,radius)
    zs = _indices(z_min,z_max,lo[2],step,nz)
    window = air.occupancy[zs.start:zs.stop,ys.start:ys.stop,xs.start:xs.stop]
    blocked = window == VoxelOccupancy.OCCUPIED if policy == "occupied" else window != VoxelOccupancy.FREE
    if not blocked.any():
        return None
    near = {}
    for k,j,i in zip(*(axis.tolist() for axis in np.nonzero(blocked))):   # same k, j, i order as a full scan
        k,j,i = k+zs.start, j+ys.start, i+xs.start
        bottom = lo[2]+k*step
        # Contact with the supporting floor is permitted.
        if bottom+step <= z_min or bottom > z_max+1e-9:
            continue
        if (j,i) not in near:
            near[j,i] = _gap(a,b,lo[0]+i*step,lo[1]+j*step,step) <= radius+1e-9
        if near[j,i]:
            return "overhead_occupied" if air.occupancy[k,j,i] == VoxelOccupancy.OCCUPIED else "overhead_unknown"
    return None


class OverheadWalk(DeterministicWalkBuilder):
    """Keep the existing planar/terrain checks and add optional observed air checks."""

    def __init__(self, config, height, policy):
        super().__init__(config)
        self.height = height
        self.policy = policy

    def check_state(self, world, x_m, y_m):
        check = super().check_state(world, x_m, y_m)
        if check.valid and self.policy != "off":
            point = x_m,y_m,check.ground_z_m
            reason = overhead_reason(world,point,point,self.config.footprint_radius_m,self.height,self.policy)
            if reason:
                return replace(check,valid=False,reason=reason)
        return check

    def _sample_state(self, world, x_m, y_m):
        # check_motion tests the whole swept volume first, which contains every sample's volume.
        return DeterministicWalkBuilder.check_state(self,world,x_m,y_m)

    def check_motion(self, world, source, target):
        if self.policy != "off":
            a = source.x_m,source.y_m,source.z_m
            b = target.x_m,target.y_m,target.z_m
            if overhead_reason(world,a,b,self.config.footprint_radius_m,self.height,self.policy) is not None:
                return False
        return super().check_motion(world,source,target)
