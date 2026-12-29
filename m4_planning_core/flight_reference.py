"""Independent flight audit using analytic truth and segment-to-voxel distance."""

from collections import defaultdict
from dataclasses import replace
import math

import numpy as np
from scipy.spatial import cKDTree

from .airspace import VoxelOccupancy
from .analytic_geometry import Box, segment_box_distance
from .flight_graph import FlightMethod
from .graph import MovementType, NodeMode, validate_graph
from .mission1_oracle import motion_verdict
from .multimodal import _xyz


class FlightReference:
    def __init__(self, environment, world, clearance_m, half_height_m=None):
        self.environment = replace(environment, config=replace(environment.config, fly_clearance_m=clearance_m))
        self.world = world
        self.clearance = clearance_m
        self.half_height = half_height_m
        self._cache = {}

    def check(self, a, b):
        key = tuple(sorted((a,b)))
        if key not in self._cache:
            self._cache[key] = self._check(*key)
        return self._cache[key]

    def _check(self, a, b):
        air = self.world.airspace
        if air is None:
            return "no observed airspace"
        g = air.geometry
        radius = self.clearance + max(1e-9, 8*math.ulp(max(self.clearance, g.resolution_m,
                     *(abs(v) for v in (*a,*b,*g.origin_xyz_m,*g.upper_xyz_m)))))
        half_height = radius if self.half_height is None else self.half_height + radius - self.clearance
        extents = (radius, radius, half_height)
        if any(min(v-lo,hi-v) <= extent for p in (a,b)
               for v,lo,hi,extent in zip(p,g.origin_xyz_m,g.upper_xyz_m,extents)):
            return "observed bounds"
        windows = []
        for x,y,origin,count,pad in zip(a,b,g.origin_xyz_m,reversed(g.shape_zyx),extents):
            start = max(0,math.floor((min(x,y)-pad-origin)/g.resolution_m)-1)
            stop = min(count,math.floor((max(x,y)+pad-origin)/g.resolution_m)+2)
            windows.append(slice(start,stop))
        zyx = tuple(reversed(windows))
        for offset in np.argwhere(air.occupancy[zyx] != VoxelOccupancy.FREE):
            index = tuple(int(i)+s.start for i,s in zip(offset,zyx))
            if self._intersects(a, b, Box(*g.voxel_bounds(index)), radius, half_height):
                return "unknown voxel" if air.occupancy[index] == VoxelOccupancy.UNKNOWN else "occupied voxel"
        if self.half_height is not None:
            space = self.environment.air_truth
            if space is None:
                return "no physical airspace"
            if any(min(v-lo,hi-v) <= extent for p in (a,b)
                   for v,lo,hi,extent in zip(p,space.bounds.lower,space.bounds.upper,extents)):
                return "physical bounds"
            for regs, reason in ((space.obstacles, "physical obstacle"),
                                 (self.environment.air_hidden, "hidden region")):
                if any(self._intersects(a,b,reg.box,radius,half_height) for reg in regs):
                    return reason
            return None
        result = motion_verdict(self.environment, MovementType.FLY, a, b)
        return "/".join(result) if result else None


    def _intersects(self, a, b, box, radius, half_height):
        if self.half_height is None:
            return segment_box_distance(a,b,box) <= radius
        bottom, top = box.lower[2] - half_height, box.upper[2] + half_height
        z1, z2 = a[2], b[2]
        if max(z1,z2) < bottom or min(z1,z2) > top:
            return False
        low, high = a[:2], b[:2]
        if z1 != z2:
            t0,t1 = sorted(((bottom-z1)/(z2-z1), (top-z1)/(z2-z1)))
            low = tuple(x + max(0.,t0)*(y-x) for x,y in zip(a[:2],b[:2]))
            high = tuple(x + min(1.,t1)*(y-x) for x,y in zip(a[:2],b[:2]))
        return segment_box_distance(low, high, Box(box.lower[:2], box.upper[:2])) <= radius


def audit_flight(build, reference):
    graph = build.graph
    validate_graph(graph)
    findings = []
    xyz = {i:_xyz(n) for i,n in graph.nodes.items()}
    if len(set(xyz.values())) != len(xyz):
        findings.append("duplicate flight geometry")
    for i,node in graph.nodes.items():
        if node.mode is not NodeMode.FLY or (reason := reference.check(xyz[i],xyz[i])):
            findings.append(f"unsafe flight node {i}")
    actual = set()
    for edge in graph.edges.values():
        pair = (edge.source_id, edge.target_id)
        a,b = (xyz[i] for i in pair)
        horizontal = math.dist(a[:2],b[:2])
        dz = b[2]-a[2]
        features = (math.dist(a,b),horizontal,dz,math.atan2(dz,horizontal))
        if (pair in actual or edge.movement_type is not MovementType.FLY
                or (edge.length_m,edge.horizontal_length_m,edge.delta_z_m,edge.slope_rad) != features
                or reference.check(a,b)):
            findings.append(f"invalid flight edge {pair}")
        actual.add(pair)
    for sample in build.samples:
        if sample.check.valid != (reference.check(sample.xyz_m, sample.xyz_m) is None):
            findings.append(f"sample validity disagreement at {sample.xyz_m}")
    published = {s.xyz_m for s in build.samples if s.check.valid}
    if published != set(xyz.values()):
        findings.append("accepted positions differ from sample trace")

    recorded = defaultdict(list)
    for motion in build.motions:
        recorded[motion.source_id].append((motion.target_id,motion.check.valid))
    expected = defaultdict(list)
    if build.method is FlightMethod.DIRECT:
        if len(xyz) == 2:
            inverse = {p:i for i,p in xyz.items()}
            a,b = (inverse[p] for p in build.endpoints)
            expected[a].append((b,reference.check(xyz[a],xyz[b]) is None))
    elif xyz:
        ids = list(xyz)
        points = [xyz[i] for i in ids]
        radius = build.config.radius_m
        tree = cKDTree(points)
        backfill = build.method.value.endswith("_backfill")
        k = build.config.k if backfill or build.method.value.endswith("_knn") else None
        budget = build.config.check_budget
        if k is not None and build.config.k_growth is not None:
            k = max(1, min(len(ids)-1, math.ceil(build.config.k_growth * math.log(max(1, len(ids))))))
            budget = math.ceil(budget / build.config.k * k)
        for a,indices in zip(ids,tree.query_ball_point(points,radius+1e-12)):
            choices = []
            for j in indices:
                b=ids[j]
                d=math.dist(xyz[a],xyz[b])
                if a==b or d>radius:
                    continue
                if build.method is FlightMethod.LATTICE and max(
                    abs(u-v) for u,v in zip(xyz[a],xyz[b])) > build.config.spacing_m+1e-9:
                    continue
                choices.append((d,b))
            if k is not None:
                choices.sort()
            if backfill:
                choices = choices[:budget]
            elif k is not None:
                choices = choices[:k]
            valid_count=0
            for _,b in choices:
                valid=reference.check(xyz[a],xyz[b]) is None
                expected[a].append((b,valid))
                valid_count += valid
                if backfill and valid_count == k:
                    break
    for i in expected.keys() | recorded.keys():
        a,b=expected[i],recorded[i]
        if build.method.value.endswith(("_knn","_backfill")):
            consistent = a == b
        else:
            consistent = sorted(a) == sorted(b)
        if not consistent:
            findings.append(f"candidate policy or validity disagreement at {i}")
    if actual != {(a,b) for a,choices in recorded.items() for b,valid in choices if valid}:
        findings.append("edge set differs from accepted flight motions")
    return findings
