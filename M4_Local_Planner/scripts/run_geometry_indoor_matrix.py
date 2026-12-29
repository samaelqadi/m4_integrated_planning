"""Actual-v2, drawing-dimension WALK indoor mission diagnostics."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from local_planner.algorithms import LocalPlanner
from local_planner.scenarios import M4_DRAWING_GEOMETRY, rng_for
from scripts.compare_controlled_packages import PROFILES
from scripts.integrated_mission_smoke import GROUND_RESOLUTION, run_full_mission
from scripts.run_campaign import source_hash


DEFAULT_FAMILIES = ("clutter", "multiroom", "maze_bottleneck_dead_end", "corridor_above")
FAMILIES = ("open_room", *DEFAULT_FAMILIES)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--families", nargs="+", choices=FAMILIES, default=DEFAULT_FAMILIES)
    parser.add_argument("--methods", nargs="+", choices=LocalPlanner.METHODS,
                        default=["deterministic_trajectory_sampling"])
    parser.add_argument("--max-decisions", type=int, default=96)
    parser.add_argument("--original-graph-config", action="store_true")
    parser.add_argument("--reuse-segments", action="store_true")
    parser.add_argument("--launch-xy", nargs=2, type=float,
                        help="explicit simulated launch, in metres")
    parser.add_argument("--probe-remaining-observation",action="store_true")
    parser.add_argument("--compare-traversed-observation", action="store_true",
                        help="pair endpoint and audited traversed-path sensing fixtures")
    parser.add_argument("--profile", choices=PROFILES, default="baseline")
    parser.add_argument("--rotation",nargs="+",choices=("enabled","disabled"),
                        default=("enabled","disabled"))
    parser.add_argument("--localization-limit-m", type=float, default=.12)
    parser.add_argument("--mapping-viewpoints",action="store_true")
    parser.add_argument("--sensor-offset-m",type=float,default=0.)
    parser.add_argument("--graph-profile",choices=("I","F","A"),default="I")
    parser.add_argument("--ground-resolution-m", type=float, default=GROUND_RESOLUTION)
    parser.add_argument("--resume-from",type=Path,
                        help="reuse one verified compatible static exploration trace before switching graph profile")
    parser.add_argument("--skip-python-allocation-tracing",action="store_true")
    args=parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.exists():
        parser.error("choose a new file to preserve historical results")
    scan_options = (False, True) if args.compare_traversed_observation else (False,)
    rotations = tuple(dict.fromkeys(value=="enabled" for value in args.rotation))
    resume_record = None
    if args.resume_from is not None:
        if len(args.families)!=1 or rotations!=(True,):
            parser.error("resume requires one family and rotation enabled")
        with args.resume_from.open(encoding="utf-8") as stream:
            resume_record=next(row for row in map(json.loads,stream) if row["rotation_enabled"])
    planner_params = dict(PROFILES[args.profile])
    if args.reuse_segments:
        planner_params["reuse_segment_checks"] = True
    manifest={"source_sha256":source_hash(),
              "runner_sha256":hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "simulation_sha256":hashlib.sha256(Path(run_full_mission.__code__.co_filename).read_bytes()).hexdigest(),
              "geometry":M4_DRAWING_GEOMETRY.reference_id, "timers_used":False,
              "actual_v2_stack":True,"panoramic_simulated_sensor":True,
              "aligned_ground_graph":not args.original_graph_config,
              "families":args.families,"methods":args.methods,
              "rotation_settings":rotations,
              "max_decisions":args.max_decisions,"planner_profile":args.profile,
              "planner_params":planner_params,"scan_traversed_path_options":scan_options,
              "launch_xy_m":args.launch_xy,
              "localization_limit_m":args.localization_limit_m,
              "mapping_viewpoints":args.mapping_viewpoints,"graph_profile":args.graph_profile,
              "sensor_offset_m":args.sensor_offset_m,
              "ground_resolution_m":args.ground_resolution_m,
              "verified_prefix":str(args.resume_from) if resume_record is not None else None,
              "python_allocation_tracing":not args.skip_python_allocation_tracing,
              "probe_remaining_observation":args.probe_remaining_observation,
              "planned_run_count":len(args.families)*len(args.methods)*len(rotations)*len(scan_options),
              "actual_run_count":0}
    manifest_path=args.output.with_suffix(args.output.suffix+".manifest.json")
    def checkpoint():
        manifest_path.write_text(json.dumps(manifest,indent=2,sort_keys=True)+"\n",encoding="utf-8")
    checkpoint()
    with args.output.open("x",encoding="utf-8") as stream:
        for index,family in enumerate(args.families):
            arms=[(method,rotation,scan_path) for method in args.methods
                  for rotation in rotations for scan_path in scan_options]
            rng_for("integrated_geometry_matrix_v1",index,family,"arm_order").shuffle(arms)
            for method,rotation,scan_path in arms:
                record=run_full_mission(family,method,rotation_enabled=rotation,
                    can_stop=True,max_decisions=args.max_decisions,
                    robot_geometry=M4_DRAWING_GEOMETRY,panoramic_observation=True,
                    aligned_ground_graph=not args.original_graph_config,
                    planner_params=planner_params, launch_xy=args.launch_xy,
                    probe_remaining_observation=args.probe_remaining_observation,
                    scan_traversed_path=scan_path, localization_limit_m=args.localization_limit_m,
                    mapping_viewpoints=args.mapping_viewpoints, graph_profile=args.graph_profile,
                    sensor_offset_m=args.sensor_offset_m, ground_resolution_m=args.ground_resolution_m,
                    resume_record=resume_record, measure_python_peak=not args.skip_python_allocation_tracing)
                record.update({"family":family,"method":method,"rotation_enabled":rotation,
                               "source_sha256":manifest["source_sha256"]})
                stream.write(json.dumps(record,sort_keys=True,separators=(",",":"))+"\n")
                stream.flush()
                manifest["actual_run_count"]+=1
                checkpoint()
                print(family,method,rotation,scan_path,record["outcome"],record.get("moves"),
                      manifest["actual_run_count"],"/",manifest["planned_run_count"],flush=True)


if __name__=="__main__":
    main()
