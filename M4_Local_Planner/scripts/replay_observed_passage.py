"""Audit graph connectivity from an existing static WALK trace and censored scans."""
from __future__ import annotations

import argparse
from collections import defaultdict, deque
from dataclasses import replace
import json
import math
from pathlib import Path

from local_planner.scenarios import M4_DRAWING_GEOMETRY
from m4_planning_core.generation import GraphGenerator
from scripts import integrated_mission_smoke as smoke


PASSAGES = {
    "maze_bottleneck_dead_end": ((1., .4375, 0.), (1.75, .4375, 0.), (1.75, 1.625, 0.)),
    "multiroom": ((1.5, .4375, 0.), (2.5, .4375, 0.), (2.5, 1.625, 0.)),
}


def _connectivity(revision, anchor_pose, observed, floor, visited, offset):
    anchor = next((i for i, pose in revision.states.items() if pose == anchor_pose), None)
    if anchor is None:
        return {"nodes":len(revision.states),"anchor_present":False}
    adjacency = defaultdict(list)
    for a, b, _ in revision.edges.values():
        adjacency[a].append(b)
    reachable = {anchor}
    pending = deque([anchor])
    while pending:
        for target in adjacency[pending.popleft()]:
            if target not in reachable:
                reachable.add(target)
                pending.append(target)
    targets = smoke._observed_mapping_viewpoints(
        revision.states, observed.occupancy, floor.pitch, visited, offset)
    return {"nodes":len(revision.states),"edges":len(revision.edges),"anchor_present":True,
            "reachable_nodes":len(reachable),"nominated_viewpoints":len(targets),
            "reachable_nominated_viewpoints":len(targets & reachable),
            "max_reachable_x":max(revision.states[i][0] for i in reachable)}


def replay(record):
    family = record["family"]
    if not record["rotation_enabled"] or record["global_replans"] or not all(
            step["local_kind"]=="EXECUTE" and step["executed_oracle_segments"]==1 for step in record["steps"]):
        raise ValueError("passage replay needs a fault-free direct-movement WALK trace with rotation")
    env = next(layout for layout in smoke.environments(splits=("development",))
               if layout.name==f"{family}_development")
    radius = M4_DRAWING_GEOMETRY.rolling.horizontal_radius_m + math.sqrt(2)*record["localization_limit_m"]+.025
    walk = replace(env.config.walk, footprint_radius_m=radius)
    def align(limits):
        return replace(limits, contact_radius_m=max(radius,limits.contact_radius_m),
                       support_radius_m=max(radius,limits.support_radius_m))
    env = replace(env,config=replace(env.config,walk=walk,
                  takeoff=align(env.config.takeoff),land=align(env.config.land)))
    truth = smoke._truth_world(env,record["ground_resolution_m"])
    floor = smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
    offset = record["sensor_offset_m"]
    poses = [(*record["launch_xy_m"],0.,0.,smoke.NodeMode.WALK)]
    poses += [(*step["ticket_target"][:4],smoke.NodeMode.WALK) for step in record["steps"]]
    generator = GraphGenerator("passage-replay",env.config,profile=record["graph_profile"],
                               seed=smoke.SPEC["seed"],rotation_enabled=True)
    visited = set()
    for index, pose in enumerate(poses,1):
        visited.add(pose[:2])
        for mount in smoke._sensor_mounts(pose,offset):
            smoke._panoramic_scan(floor,mount)
        observed = smoke._observed_world_snapshot(truth,floor,None)
        revision = generator.update_heading(observed,map_revision=index,anchor=pose).revision
        expected = record["observation_publications"][index-1]
        actual = (revision.number,len(revision.states),len(revision.edges),int(floor.mask.sum()))
        if actual!=(expected["graph_revision"],expected["graph_nodes"],
                    expected["graph_edges"],expected["observed_ground_cells"]):
            raise ValueError(f"publication {index} disagrees with mission trace")
    dense = GraphGenerator("passage-dense-probe",env.config,profile="A",
                           seed=smoke.SPEC["seed"],rotation_enabled=True)
    dense_revision = dense.update_heading(observed,map_revision=1,anchor=poses[-1]).revision
    segments = tuple(zip(PASSAGES[family],PASSAGES[family][1:]))
    return {"family":family,"reproduced_publications":len(poses),
            "observed_ground_support":[{"segment":segment,
                "reason":smoke._hidden._raster_reason(observed,walk,*segment)} for segment in segments],
            "replay_profile":record["graph_profile"],
            "replayed_terminal":_connectivity(revision,poses[-1],observed,floor,visited,offset),
            "dense_probe_on_same_terminal_map":_connectivity(
                dense_revision,poses[-1],observed,floor,visited,offset)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input",type=Path)
    parser.add_argument("--output",type=Path,required=True)
    args = parser.parse_args()
    with args.input.open(encoding="utf-8") as stream:
        record = next(row for row in map(json.loads,stream) if row["rotation_enabled"])
    result = replay(record)
    with args.output.open("x",encoding="utf-8") as stream:
        json.dump(result,stream,indent=2)
    print(json.dumps(result),flush=True)
