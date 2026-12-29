"""Independent conservative visibility bound for forward-only static WALK traces."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from local_planner.scenarios import M4_DRAWING_GEOMETRY
from scripts import integrated_mission_smoke as smoke


def _forward_limit(env, stop, support_radius):
    body = M4_DRAWING_GEOMETRY.rolling
    limit = env.ground_truth.bounds.upper[0]-max(body.high_m[0],support_radius)
    for obstacle in env.ground_truth.obstacles:
        low, high = obstacle.box.lower, obstacle.box.upper
        if (high[0]>stop[0]+body.low_m[0] and
                low[1]<stop[1]+body.high_m[1] and high[1]>stop[1]+body.low_m[1]):
            limit=min(limit,low[0]-body.high_m[0])
        lateral=max(low[1]-stop[1],0.,stop[1]-high[1])
        if high[0]>stop[0]-support_radius and lateral<support_radius:
            limit=min(limit,low[0]-math.sqrt(support_radius**2-lateral**2))
    return max(limit,stop[0])


def _blocked_for_entire_interval(grid,pitch,target,mount_y,mount_x,lo,hi):
    """Treat occupied sample cell interiors as blocking and their boundaries as open."""
    x,y=target
    blocks=[]
    count=math.ceil(2*smoke.SPEC["range_m"]/pitch)
    for fraction in np.arange(1,count)/count:
        row=int((mount_y+fraction*(y-mount_y))/pitch)
        for col in np.flatnonzero(grid[row]!=0):
            start=(col*pitch-fraction*x)/(1-fraction)-mount_x
            end=((col+1)*pitch-fraction*x)/(1-fraction)-mount_x
            if end>lo and start<hi:
                blocks.append((start,end))
    # A tolerance favors an open possibility over declaring a borderline ray blocked.
    covered=lo
    for start,end in sorted(blocks):
        if start>=covered-1e-10:
            return False
        covered=max(covered,end)
        if covered>hi+1e-10:
            return True
    return False


def audit(record):
    if (record["rotation_enabled"] or record["flight_authorized"] or record["global_replans"] or
            record.get("scan_traversed_path_fixture") or any(
                step["local_kind"]!="EXECUTE" or step["movement"]!="FORWARD" or
                step["executed_oracle_segments"]!=1 for step in record["steps"])):
        raise ValueError("audit needs a static forward-only trace without interruptions")
    env=next(e for e in smoke.environments(splits=("development",))
             if e.name==record["family"]+"_development")
    pitch=record.get("ground_resolution_m",smoke.GROUND_RESOLUTION)
    truth=smoke._truth_world(env,pitch)
    floor=smoke.Sensor(truth.occupancy,pitch)
    start=(*record["launch_xy_m"],0.,0.,smoke.NodeMode.WALK)
    poses=[start]+[(*s["ticket_target"][:4],smoke.NodeMode.WALK) for s in record["steps"]]
    offset=record.get("sensor_offset_m",0.)
    for pose in poses:
        if pose[1:4]!=start[1:4]:
            raise ValueError("movement leaves the forward axis")
        for mount in smoke._sensor_mounts(pose,offset):
            smoke._panoramic_scan(floor,mount)
    expected=record["mission_completion_missing_free_cells"]
    remaining=np.flatnonzero((~floor.mask & (floor.grid==0)).ravel())
    if len(remaining)!=expected:
        raise ValueError("reconstructed scan history disagrees with recorded coverage")
    stop=poses[-1]
    support_radius=record["graph_ground_footprint_radius_m"]
    upper=_forward_limit(env,stop,support_radius)
    possible=set()
    radius=smoke.SPEC["range_m"]
    for mount in smoke._sensor_mounts(stop,offset):
        mx,my=mount[0]-stop[0],mount[1]
        for cell in remaining:
            x,y=floor.points[cell]
            width_sq=radius**2-(y-my)**2
            if width_sq<0:
                continue
            half=math.sqrt(width_sq)
            lo,hi=max(stop[0],x-half-mx),min(upper,x+half-mx)
            if lo<=hi and not _blocked_for_entire_interval(floor.grid,pitch,(x,y),my,mx,lo,hi):
                possible.add(int(cell))
    return {"family":record["family"],"forward_only":True,"confirmed_x":stop[0],
            "optimistic_forward_limit_x":upper,"fixture_support_radius_m":support_radius,
            "remaining_free_cells":len(remaining),
            "potentially_visible_remaining_upper_bound":len(possible),
            "certified_no_more_visible_from_forward_poses":not possible}


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs",nargs="+",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    evidence=[]
    for path in args.inputs:
        with path.open(encoding="utf-8") as stream:
            record=next(row for row in map(json.loads,stream) if not row["rotation_enabled"])
        evidence.append(audit(record))
    with args.output.open("x",encoding="utf-8") as stream:
        json.dump(evidence,stream,indent=2)
    print(json.dumps(evidence),flush=True)
