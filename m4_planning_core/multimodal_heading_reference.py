"""Independent check of the composed multimodal graph and its candidate trace."""

from collections import defaultdict
from itertools import product
import math

from .airspace import VoxelOccupancy
from .analytic_geometry import Box, check_point, segment_box_distance
from .flight_reference import FlightReference
from .graph import MovementType
from .heading_reference import _raster_reason
from .mission1_oracle import ground_height, motion_verdict
from .multimodal_heading import fly_pose, ground_pose, motion, motion_key
from .world import Occupancy


def audit_vertical(env, world, a, b, walk, limits, reference):
    """Independent represented-map footprint, contact column and airborne checks."""
    if a[:2]!=b[:2] or not math.isclose(a[2],ground_height(env,a[:2]),abs_tol=1e-9) or b[2]-a[2]<limits.min_staging_height_m:
        return False
    if motion_verdict(env,MovementType.WALK,a,a):
        return False
    g=world.geometry
    u,v=a[:2]
    r=limits.support_radius_m
    scale=max(g.resolution_m,abs(u),abs(v),abs(g.origin_x_m),abs(g.origin_y_m),
              abs(g.origin_x_m+g.cols*g.resolution_m),abs(g.origin_y_m+g.rows*g.resolution_m))
    support=r+max(1e-9,8*math.ulp(scale))
    origin=(g.origin_x_m,g.origin_y_m)
    if any(min(x-lo,lo+n*g.resolution_m-x)<r for x,lo,n in zip((u,v),origin,(g.cols,g.rows))):
        return False
    if not check_point(env.ground_truth,a[:2],r).valid:
        return False
    for hidden in env.ground_hidden:
        if segment_box_distance(a[:2],a[:2],hidden.box)<=support:
            return False
    heights={}
    def intervals(coords,padding,lo,res,counts):
        return [range(max(0,math.floor((min(vals)-o-padding)/res)-1),
                      min(n,math.floor((max(vals)-o+padding)/res)+2))
                for vals,o,n in zip(zip(*coords),lo,counts)]
    xs,ys=intervals((a[:2],),support,origin,g.resolution_m,(g.cols,g.rows))
    for row,col in product(ys,xs):
        lo=(origin[0]+col*g.resolution_m,origin[1]+row*g.resolution_m)
        box=Box(lo,(origin[0]+(col+1)*g.resolution_m,origin[1]+(row+1)*g.resolution_m))
        if segment_box_distance(a[:2],a[:2],box)>support:
            continue
        z=world.elevation_m[row,col]
        if not math.isfinite(z) or world.occupancy[row,col]!=Occupancy.FREE:
            return False
        heights[row,col]=z
    if not heights or max(heights.values())-min(heights.values())>limits.max_support_variation_m:
        return False
    for (i,j),z in heights.items():
        dx=max(abs(heights.get((i,j+k),z)-z) for k in (-1,1))
        dy=max(abs(heights.get((i+k,j),z)-z) for k in (-1,1))
        if max(dx,dy)>limits.max_step_height_m or math.atan2(math.hypot(dx,dy),g.resolution_m)>limits.max_slope_rad:
            return False
    if _raster_reason(world,walk,a,a):
        return False
    air=world.airspace
    if air is None:
        return False
    ag=air.geometry
    lo,hi=ag.origin_xyz_m,ag.upper_xyz_m
    tol=max(1e-9,8*math.ulp(max(map(abs,(*a,*lo,*hi)))))
    radius=limits.contact_radius_m+tol
    top=a[2]+(limits.lift_gap_m+limits.contact_body_height_m)+tol
    if a[2]<lo[2] or top>=hi[2] or any(min(x-l,h-x)<=radius for x,l,h in zip(a,lo[:2],hi[:2])):
        return False
    def intersects(box):
        return box.upper[2]>a[2] and box.lower[2]<=top and segment_box_distance(
            a[:2],a[:2],Box(box.lower[:2],box.upper[:2]))<=radius
    truth=env.air_truth
    if truth is None or any(intersects(reg.box) for reg in (*truth.obstacles,*env.air_hidden)):
        return False
    xs,ys,zs=intervals((a,(*a[:2],top)),radius,lo,ag.resolution_m,ag.shape_zyx[::-1])
    for k,i,j in product(zs,ys,xs):
        idx=(k,i,j)
        if air.occupancy[idx]!=VoxelOccupancy.FREE and intersects(Box(*ag.voxel_bounds(idx))):
            return False
    join=(*a[:2],a[2]+(limits.airborne_half_height_m+limits.lift_gap_m))
    return reference.check(b,b) is None and reference.check(join,b) is None


def audit_composition(env, world, graph, ground, flight, policy, takeoff, land, reference=None):
    """Independently enumerate tiles, caps and accepted cross-mode arcs."""
    reference=reference or FlightReference(env,world,flight.config.clearance_m,flight.config.half_height_m)
    errors=[]
    groups=defaultdict(list)
    for state in ground.states.values():
        p=ground_pose(state)
        groups[p[:3]].append(p)
    fly_by_id={i:fly_pose((n.x_m,n.y_m,n.z_m)) for i,n in flight.graph.nodes.items()}
    expected=set(groups_pose for group in groups.values() for groups_pose in group)|set(fly_by_id.values())
    native_g={i:ground_pose(p) for i,p in ground.states.items()}
    arcs={motion(native_g[i],native_g[e.target_id],e.motion,e.turn_rad)
          for i,group in ground.outgoing.items() for e in group}
    arcs.update(motion(fly_by_id[e.source_id],fly_by_id[e.target_id],MovementType.FLY) for e in flight.graph.edges.values())
    grid=world.geometry
    origin=(grid.origin_x_m,grid.origin_y_m)
    tile=policy.tile_m
    by_tile=defaultdict(list)
    if world.airspace and world.airspace.has_known_free:
        for a in groups:
            cell=tuple(math.floor((a[j]-origin[j])/tile) for j in (0,1))
            by_tile[cell].append(a)
    picked=sorted(min(points,key=lambda a:(math.dist(a[:2],tuple(origin[j]+(key[j]+.5)*tile
                          for j in (0,1))),a)) for key,points in by_tile.items())
    if len(graph.pads)!=len(picked):
        errors.append("wrong pad count")
    for a,pad in zip(picked,graph.pads):
        b=(*a[:2],a[2]+policy.height_m)
        stage=fly_pose(b)
        up,down=(audit_vertical(env,world,a,b,ground.config,lim,reference) for lim in (takeoff,land))
        if set(pad.ground)!=set(groups[a]) or pad.fly!=stage or (pad.takeoff.valid,pad.land.valid)!=(up,down):
            errors.append(f"transition verdict or pose differs at {a}")
        if not (up or down):
            if pad.attachments:
                errors.append("invalid pad was attached")
            continue
        expected.add(stage)
        for p in groups[a]:
            if up:
                arcs.add(motion(p,stage,MovementType.TAKEOFF))
            if down:
                arcs.add(motion(stage,p,MovementType.LAND))
        choices=sorted((math.dist(b,p[:3]),i,p) for i,p in fly_by_id.items()
                       if p!=stage and math.dist(b,p[:3])<=policy.attachment_m)[:policy.checks]
        if [p for _,_,p in choices]!=[p for p,_,_ in pad.attachments]:
            errors.append("staging attachment candidate coverage differs")
        for p,out,inc in pad.attachments:
            safe=reference.check(b,p[:3]) is None
            if (out.valid,inc.valid)!=(safe,safe):
                errors.append("staging attachment sweep disagrees")
            if safe:
                arcs.update((motion(stage,p,MovementType.FLY),motion(p,stage,MovementType.FLY)))
    if set(graph.poses)!=expected or len(set(graph.poses))!=len(graph.poses):
        errors.append("published pose coverage differs")
    if (set(graph.motions)!=arcs or len(graph.motions)!=len({motion_key(e) for e in graph.motions})):
        errors.append("composed directed edges or features differ")
    return errors
