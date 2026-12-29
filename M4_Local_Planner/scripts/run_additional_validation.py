"""Supplemental independent floorplan and tiny directed-graph validation."""
from __future__ import annotations

from collections import deque
from dataclasses import replace
import json
import math
from pathlib import Path
import random

from local_planner.contracts import Box, DynamicTrack, Mode, Pose
from local_planner.campaign import run_mission
from local_planner.scenarios import MASTER_SEED, _make_case, rng_for
from run_campaign import source_hash
from local_planner.algorithms import LocalPlanner

ROOT = Path(__file__).resolve().parents[1]
METHODS = LocalPlanner.METHODS


def box_contains(box, point, pad=0.0):
    return all(lo-pad <= value <= hi+pad
               for value, lo, hi in zip(point, box.low, box.high))


def free_from(obstacles, point, pad=.24):
    return not any(box_contains(box, point, pad) for box in obstacles)


def add_clutter(rng, obstacles, required, workspace, mode, count):
    zlo = workspace.low[2] if mode is Mode.FLY else -.25
    zhi = workspace.high[2] if mode is Mode.FLY else 1.3
    for index in range(count):
        for _ in range(80):
            cx, cy = rng.uniform(1.5, 6.5), rng.uniform(.7, 5.3)
            hx, hy = rng.uniform(.12, .32), rng.uniform(.15, .48)
            box = Box((cx-hx, cy-hy, zlo), (cx+hx, cy+hy, zhi),
                      f"supplemental_clutter_{index}")
            if all(not box_contains(box, point, .28) for point in required):
                obstacles.append(box)
                break


def floorplan_case(index):
    topology = ("rooms", "loop", "branch", "dead_end", "clutter", "multilevel_flight")[index % 6]
    family = "extra_floorplan_" + topology
    fly = topology == "multilevel_flight"
    base_family = "single_level_flight" if fly else "open_room"
    base = _make_case("independent_floorplans", base_family, index)
    rng = rng_for("independent_floorplans", index, family, "floorplan_geometry")
    mode = Mode.FLY if fly else Mode.WALK
    workspace = base.workspace
    levels = (1.2, 2.6, 3.8) if fly else (0.0,)
    start = Pose(.75, 3.0, levels[0], 0.0, mode)
    targets = tuple(Pose(x, y, z, 0.0, mode) for x, y, z in (
        (2.35, rng.uniform(2.2, 3.8), levels[0]),
        (4.65, rng.uniform(2.2, 3.8), levels[1] if fly and index % 2 else levels[0]),
        (7.25, rng.uniform(2.2, 3.8), levels[-1] if fly and index % 3 == 0 else levels[0])))
    required = [start.xyz(), *(target.xyz() for target in targets)]
    floor_z = workspace.low[2] if fly else -.25
    ceiling_z = workspace.high[2] if fly else 1.35
    obstacles = []

    if topology == "rooms":
        for wall_index, x in enumerate((3.0, 5.5)):
            gap_center = rng.uniform(1.2, 4.8)
            half_gap = rng.uniform(.48, .78)
            thickness = .10
            for side, lo, hi in (("low", 0.0, gap_center-half_gap),
                                 ("high", gap_center+half_gap, 6.0)):
                if hi-lo > .05:
                    obstacles.append(Box((x-thickness, lo, floor_z),
                        (x+thickness, hi, ceiling_z), f"room_partition_{wall_index}_{side}"))
    elif topology == "loop":
        x0, x1, y0, y1 = 2.6, 5.8, 1.3, 4.7
        t = .12
        obstacles.extend((Box((x0,y0,floor_z),(x1,y0+t,ceiling_z),"loop_south"),
                          Box((x0,y1-t,floor_z),(x1,y1,ceiling_z),"loop_north"),
                          Box((x0,y0,floor_z),(x0+t,y1,ceiling_z),"loop_west"),
                          Box((x1-t,y0,floor_z),(x1,y1-.9,ceiling_z),"loop_east_lower"),
                          Box((x1-t,y1-.35,floor_z),(x1,y1,ceiling_z),"loop_east_upper")))
    elif topology == "branch":
        branch_x = rng.uniform(3.0, 4.5)
        t = .11
        obstacles.extend((Box((branch_x,0,floor_z),(branch_x+t,2.0,ceiling_z),"branch_lower"),
                          Box((branch_x,4.1,floor_z),(branch_x+t,6.0,ceiling_z),"branch_upper"),
                          Box((5.3,1.0,floor_z),(5.45,2.1,ceiling_z),"branch_dead_end")))
    elif topology == "dead_end":
        x = rng.uniform(3.6, 4.5)
        obstacles.extend((Box((x,0,floor_z),(x+.14,2.0,ceiling_z),"dead_end_lower"),
                          Box((x,4.0,floor_z),(x+.14,6.0,ceiling_z),"dead_end_upper"),
                          Box((x+1.3,2.0,floor_z),(x+1.45,4.0,ceiling_z),"dead_end_cap")))
    elif topology == "multilevel_flight":
        for level_index, x in enumerate((2.9, 5.1)):
            z_gap = rng.choice(levels)
            half_gap = rng.uniform(.45, .8)
            if z_gap-floor_z > .2:
                obstacles.append(Box((x-.1,.3,floor_z),(x+.1,5.7,z_gap-half_gap),
                                     f"flight_partition_low_{level_index}"))
            if ceiling_z-(z_gap+half_gap) > .2:
                obstacles.append(Box((x-.1,.3,z_gap+half_gap),(x+.1,5.7,ceiling_z),
                                     f"flight_partition_high_{level_index}"))

    add_clutter(rng, obstacles, required, workspace, mode,
                rng.randint(2, 6) if topology in ("clutter", "rooms", "branch") else rng.randint(0, 2))
    dynamic = []
    if rng.random() < .6:
        for mover in range(1 + int(rng.random() < .25)):
            x, y = rng.uniform(2.5, 6.0), rng.choice((1.3, 4.7))
            if fly:
                z = rng.uniform(1.2, 3.8)
            else:
                z = .15
            dynamic.append(DynamicTrack(f"floorplan_mover_{mover}",(x,y,z),
                (rng.uniform(-.12,.12),rng.choice((-1,1))*rng.uniform(.12,.42),0.0),
                rng.uniform(.12,.24),.06,0,60,.12,.08))
    slope = 0.0
    return replace(base,case_id=f"independent-floorplan-{index:03d}",
        split="independent_floorplans",family=family,index=index,mode=mode,
        obstacles_truth=tuple(obstacles),dynamic_truth=tuple(dynamic),start=start,
        targets=targets,terrain_slope_rad=slope,transition_case=False)


def shortest_directed_path(node_count, edges):
    adjacency = [[] for _ in range(node_count)]
    for source, target in edges:
        adjacency[source].append(target)
    queue = deque([0])
    previous = {0: None}
    while queue:
        node = queue.popleft()
        if node == node_count-1:
            break
        for target in adjacency[node]:
            if target not in previous:
                previous[target] = node
                queue.append(target)
    if node_count-1 not in previous:
        raise AssertionError("generator failed to retain its directed route")
    path=[]; node=node_count-1
    while node is not None:
        path.append(node); node=previous[node]
    return tuple(reversed(path))


def graph_case(index):
    rng = rng_for("tiny_directed_graphs", index, "tiny_graph", "directed_topology")
    transition = index % 3 == 0
    base = _make_case("tiny_directed_graphs",
        "authorized_transition" if transition else
        ("single_level_flight" if index % 4 == 1 else "open_room"), index)
    if transition:
        poses=(Pose(.75,3.0,0.0,0.0,Mode.WALK),
               Pose(1.55,3.0,0.0,0.0,Mode.WALK),
               Pose(3.45,3.0,1.4,0.0,Mode.FLY),
               Pose(5.45,3.0,1.4,0.0,Mode.FLY),
               Pose(7.25,3.0,0.0,0.0,Mode.WALK))
        edges={(0,1),(1,2),(2,3),(3,4)}
        for source,target in ((0,2),(0,3),(1,3),(2,4)):
            if rng.random()<.45:
                continue
            # Same-mode shortcuts only: the two directed transitions remain explicit.
            if poses[source].mode is poses[target].mode:
                edges.add((source,target))
        path=(0,1,2,3,4)
        transition_case=True
    else:
        node_count=rng.randint(3,8)
        mode=base.mode
        z=1.4 if mode is Mode.FLY else 0.0
        poses=tuple(Pose(.75+i*6.5/(node_count-1),rng.uniform(1.2,4.8),z,0.0,mode)
                    for i in range(node_count))
        edges={(i,i+1) for i in range(node_count-1)}
        for source in range(1,node_count):
            for target in range(source):
                if rng.random()<.14:
                    edges.add((source,target))
        path=shortest_directed_path(node_count,edges)
        transition_case=False
    obstacles=[] if transition else list(base.obstacles_truth)
    for item in range(0 if transition else rng.randint(0,3)):
        x=rng.uniform(2.0,6.2); y=rng.uniform(1.0,5.0)
        if not transition and base.mode is Mode.FLY:
            zlo,zhi=rng.choice(((0.0,1.1),(1.8,3.0)))
        else:
            zlo,zhi=-.2,1.2
        box=Box((x-.18,y-.28,zlo),(x+.18,y+.28,zhi),f"tiny_graph_obstacle_{item}")
        if all(not box_contains(box,p.xyz(),.25) for p in poses):
            obstacles.append(box)
    targets=tuple(poses[node] for node in path[1:])
    graph_edges=tuple(sorted(edges))
    selected_edges=tuple(zip(path,path[1:]))
    directed_oracle_ok=(all(edge in edges for edge in selected_edges) and
                        len(targets)==len(selected_edges) and
                        all(poses[source].mode is poses[target].mode or transition_case
                            for source,target in selected_edges))
    if not directed_oracle_ok:
        raise AssertionError("generated selected route failed independent directed-graph oracle")
    sensor=(replace(base.sensor,range_m=max(6.0,base.sensor.range_m),
                    fov_rad=math.tau,detection_probability=1.0)
            if transition else base.sensor)
    return replace(base,case_id=f"tiny-directed-graph-{index:03d}",
        split="tiny_directed_graphs",family="tiny_directed_graph_transition" if transition
            else f"tiny_directed_graph_{base.mode.value.lower()}",index=index,
        mode=poses[0].mode,obstacles_truth=tuple(obstacles),start=poses[path[0]],
        sensor=sensor,
        targets=targets,transition_case=transition_case), {
            "node_count":len(poses),"directed_edge_count":len(graph_edges),
            "directed_edges":graph_edges,"selected_path":path,
            "selected_directed_edges":selected_edges,
            "local_ticket_edge_ids":tuple((10+i if transition else i+1)
                                           for i in range(len(selected_edges))),
            "directed_graph_oracle_ok":directed_oracle_ok,
            "directed_graph_oracle_operations":{
                "route_edge_membership_checks":len(selected_edges),
                "reverse_direction_checks":len(selected_edges),
                "selected_route_node_checks":len(path)},
            "absent_reverse_edges_on_selected_route":sum(
                (target,source) not in edges for source,target in selected_edges),
            "authorized_transition":base.authorized_transition if transition else None}


def run_group(cases, dataset_kind, output):
    output.parent.mkdir(parents=True,exist_ok=True)
    rows=0
    with output.open("w",encoding="utf-8") as stream:
        for case,metadata in cases:
            paired=[(method,rotation) for method in METHODS for rotation in (False,True)]
            rng_for(case.split,case.index,case.family,"campaign_run_order").shuffle(paired)
            for method,rotation in paired:
                record=run_mission(case,method,rotation,rotation_cost_per_rad=.5)
                record.update({"dataset_kind":dataset_kind,**metadata})
                stream.write(json.dumps(record,sort_keys=True,separators=(",",":"))+"\n")
                stream.flush(); rows+=1
                if rows%50==0:
                    print(json.dumps({"dataset_kind":dataset_kind,"completed_arms":rows,
                                      "actual_run_count":len(cases)*len(METHODS)*2}),flush=True)
    return rows


def main():
    floorplans=[]
    for i in range(40):
        case=floorplan_case(i)
        floorplans.append((case,{"floorplan_topology":case.family,
            "obstacle_count":len(case.obstacles_truth),
            "moving_obstacle_count":len(case.dynamic_truth)}))
    graphs=[graph_case(i) for i in range(120)]
    fpath=ROOT/"results"/"independent_floorplans_source_redacted.jsonl"
    gpath=ROOT/"results"/"tiny_directed_graphs_source_redacted.jsonl"
    floor_count=run_group(floorplans,"independent_floorplan",fpath)
    graph_count=run_group(graphs,"tiny_directed_graph",gpath)
    manifest={"master_seed":MASTER_SEED,"methods":list(METHODS),
        "rotation_conditions":["disabled","enabled"],"providers":1,"repetitions":1,
        "independent_floorplans":{"environments":40,"actual_run_count":floor_count,
                                   "raw_file":str(fpath)},
        "tiny_directed_graphs":{"graphs":120,"actual_run_count":graph_count,
                                 "raw_file":str(gpath),
                                 "oracle":"check generated directed route and separately audit every swept trajectory against hidden geometry"},
        "source_sha256":source_hash(),"timers_used":False,
        "cpu_cycles":"N/A (no valid Jetson PMU counters available)",
        "locked_sets_read":False}
    path=ROOT/"results"/"additional_validation_source_redacted.manifest.json"
    path.write_text(json.dumps(manifest,sort_keys=True,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(manifest,sort_keys=True))


if __name__=="__main__":
    main()
