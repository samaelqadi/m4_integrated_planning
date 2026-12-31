"""Matched, randomized indoor development missions with the actual tuned Profile I."""

from dataclasses import asdict, replace
import hashlib
import json
from multiprocessing import get_context
from pathlib import Path
import resource
import sys
from unittest.mock import patch

import numpy as np

from examples.build_graph import robot_config
from local_planner.contracts import DynamicTrack, Outcome
from local_planner.providers import FaultPlan
from local_planner.scenarios import M4_SIMULATION_GEOMETRY, rng_for
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region
from m4_planning_core.mission1_environments import Relief
from m4_planning_core.robot_geometry import build_robot_config, load_robot_geometry
from scripts import integrated_mission_smoke as smoke
from scripts.qualify_autonomous_integrated import AutonomousObservation, _position
from run_comparison import ARMS, ARM_PARAMETERS, SETTINGS, GRAPH_SOURCE, GRAPH_TIP, INTEGRATED_REVISION

SPLIT = "complex_profile_i_development_v1"
FAMILIES = ("room_loop", "bottleneck_maze", "mixed_clutter", "uneven_terrain", "obstructed_flight_crossing")
BUDGET = 96
BASE_TRUTH_WORLD = smoke._truth_world


def region(name, lo, hi):
    return Region(name, Box(lo, hi))


class OccludedCrossing(AutonomousObservation):
    """Use the same bounded, occluded scanner for both 2D and 3D layers."""
    def scan(self, floor, sky, pose):
        origin = _position(pose)
        self.visited.add(origin)
        smoke._panoramic_scan(floor, pose)
        smoke._panoramic_scan(sky, (*origin, pose[3], pose[4]))


def describe(family, index):
    geometry = rng_for(SPLIT, index, family, "indoor_geometry")
    evidence = rng_for(SPLIT, index, family, "localization")
    motion = rng_for(SPLIT, index, family, "dynamic_obstacles")
    faults_rng = rng_for(SPLIT, index, family, "execution_faults")
    larger = bool(index)
    w = (6.75 if larger else 5.25) + geometry.choice((-.125, 0., .125))
    h = (5.25 if larger else 4.) + geometry.choice((-.125, 0., .125))
    start = (.6875, .6875)
    flight = family == "obstructed_flight_crossing"
    baseline = next(smoke.environments(splits=("development",)))
    blocks = []
    shelves = []
    relief = Relief()
    tracks = ()
    faults = FaultPlan()
    center = lambda fraction: round(w * fraction * 8) / 8
    opening = geometry.choice((1.25, 1.5, 1.75))

    def wall(x, y0, y1, name):
        if y1 > y0:
            blocks.append(region(name,(x,y0),(x+.25,y1)))

    if family == "room_loop":
        for k,f in enumerate((.32,.65)):
            x = center(f)
            wall(x,opening,h-opening,f"partition_{k}")
        half = round(h*.5*8)/8
        blocks.extend((region("central_island", (center(.43),half-.375),(center(.57),half+.375)),
                       region("recess_divider", (center(.79),half),(w,half+.25))))
    elif family == "bottleneck_maze":
        for step,f in enumerate((.27,.49,.72)):
            x = center(f)
            if step % 2 == 0:
                wall(x,opening,h,f"upper_wall_{step}")
            else:
                wall(x,0.,h-opening,f"lower_wall_{step}")
        blocks.append(region("dead_end_spur",(center(.83),1.625),(w,1.875)))
    elif family == "mixed_clutter":
        num = 5 if larger else 3
        for i in range(num):
            x = geometry.choice((1.5,2.125,2.75,3.375,4.0))
            y = geometry.choice((.875,1.625,2.375,3.125))
            size = geometry.choice((.25,.375,.5))
            blocks.append(region(f"debris_{i}",(x,y),(x+size,y+size)))
        tracks = (
            DynamicTrack("crossing_mover",(1.25,motion.uniform(.65,.85),.15),
                         (0.,motion.uniform(.06,.095),0.),.10,.01,0,18),
            DynamicTrack("returning_mover",(2.2,motion.uniform(2.25,2.7),.20),
                         (0.,-motion.uniform(.025,.05),0.),.13,.02,8,28),
        )
        faults = FaultPlan(execute_outcomes=((faults_rng.choice((2,3)),Outcome.PARTIAL),),
                          duplicate_feedback_calls=frozenset({faults_rng.choice((4,5))}),
                          stale_feedback_calls=frozenset({faults_rng.choice((6,7))}))
    elif family == "uneven_terrain":
        front = center(.40)
        rise = geometry.choice((.025,.0375))
        patch = Box((front,.875),(front+.625,h-1.))
        relief = Relief(slope_x=rise,patches=((patch,.075 if larger else .04),))
        wall(center(.60),1.25,h-opening,"offset_partition")
        blocks.append(region("slope_debris",(center(.28),1.375),(center(.28)+.375,1.875)))
    elif flight:
        w = (5.25 if larger else 4.5) + geometry.choice((0.,.125,.25))
        h = (2.125 if larger else 1.75)
        start = (.5625,.6875)
        left = center(.39)
        right = left + geometry.choice((.25,.375))
        blocks.append(region("unsupported_span",(left,0.),(right,h)))
        shelves.extend((
            region("hanging_shelf",(left-.625,h-.5,.58),(right+.25,h,1.20)),
            region("low_far_bank_barrier",(right+.75,0.,0.),(right+1.,.375,.35)),
            region("upper_beam",(right+.45,.85,1.19),(right+.8,h,1.48)),
        ))
        obstacles_3d = AnalyticSpace(Box((0.,0.,0.),(w,h,1.75)),tuple(shelves))
    else:
        raise ValueError(family)

    name = f"{SPLIT}-{family}-{index}"
    # Ground-only scenarios have no modeled overhead obstacles or flight permission.
    # The airborne fixture includes 3D evidence and uses the tuned cylinder settings.
    config = robot_config() if flight else build_robot_config(
        load_robot_geometry(SETTINGS.parents[1]/"robots"/"m4_cylinder.yaml"),
        max_support_variation_m=.03, max_step_height_m=.08,
        flight_enabled=False, overhead_policy="off")
    environment = replace(baseline,name=name,family=family,split=SPLIT,seed=index,
                          ground_truth=AnalyticSpace(Box((0.,0.),(w,h)),tuple(blocks)),
                          queries=(),relief=relief,air_truth=obstacles_3d if flight else None,
                          config=config)
    return (environment,start,tracks,faults,flight,
            evidence.choice((.008,.012)),opening)


def truth_raster_with_relief(env, ground_pitch=smoke.GROUND_RESOLUTION):
    """Sample independent physical relief at the same cell centres as the map."""
    world = BASE_TRUTH_WORLD(env, ground_pitch)
    if not env.relief.slope_x and not env.relief.patches:
        return world
    grid = world.geometry
    elevation = np.asarray([[env.relief.height(*grid.cell_to_xy(row,col))
                            for col in range(grid.cols)] for row in range(grid.rows)])
    return replace(world, elevation_m=elevation)


def execute(family,index,rotation,method):
    env,start,tracks,faults,flight,localization,opening = describe(family,index)
    observer = OccludedCrossing(env,rotation) if flight else None

    def dynamic_observer(_pose,tick):
        return tuple(replace(t,position=tuple(p+(tick-t.observed_at_tick)*v for p,v in
                            zip(t.position,t.velocity_mps)),observed_at_tick=tick)
                     for t in tracks if t.observed_at_tick <= tick < t.valid_through_tick)

    with patch.object(smoke,"_truth_world",truth_raster_with_relief):
        r=smoke.run_full_mission(family,method,rotation_enabled=rotation,
            can_stop=True,can_hover=flight,flight_authorized=flight,robot_geometry=M4_SIMULATION_GEOMETRY,
            panoramic_observation=True,mapping_viewpoints=(not flight and not tracks),
            scan_traversed_path=False,environment=env,mixed_observer=observer,
            localization_limit_m=localization,launch_xy=start,max_decisions=BUDGET,planner_params=ARM_PARAMETERS,
            faults=faults,dynamic_truth=tracks,dynamic_observer=dynamic_observer if tracks else None,
            dynamic_observation_ticks=tuple(range(1,30)) if tracks else (),
            graph_profile="I",graph_profile_file=SETTINGS,measure_python_peak=False)
    r.update(scenario=env.name,family=family,method=method,
             completed=r["outcome"]=="COMPLETE",scenario_index=index,
             crossing_permission_events=observer.events if observer else [],
             observed_prefix_confirmed=bool(r["observation_publications"][0]["unknown_ground_cells"]),
             isolated_worker_peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    if not r["observed_prefix_confirmed"] or r["graph_profile"]!="I":
        raise AssertionError("expected incremental graph observation and Profile I")
    if r["completed"] and not r["mission_completion_verified"]:
        raise AssertionError("false completion")
    return r


def fixture_record(family,index):
    env,start,tracks,faults,flight,localization,opening=describe(family,index)
    return {"family":family,"index":index,"launch":start,"ground_truth":asdict(env.ground_truth),
            "air_truth":asdict(env.air_truth) if env.air_truth else None,"relief":asdict(env.relief),
            "dynamic_truth":[asdict(t) for t in tracks],"faults":{"execute":faults.execute_outcomes,
            "duplicate":sorted(faults.duplicate_feedback_calls),"stale":sorted(faults.stale_feedback_calls)},
            "flight_policy":"requires an observed crawl-infeasible crossing" if flight else "denied",
            "localization_limit_m":localization,"partition_opening_m":opening}


def execute_job(job):
    try:
        return execute(*job)
    except Exception as exc:
        raise RuntimeError(f"Failed arm {job}") from exc


def main():
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--workers",type=int,default=7)
    parser.add_argument("--families",choices=FAMILIES,nargs="+",default=FAMILIES)
    parser.add_argument("--indices",nargs="+",type=int,choices=(0,1),default=(0,1))
    parser.add_argument("--pilot",action="store_true",help="run the existing primary method only")
    opts=parser.parse_args()
    jobs=[]
    for family in opts.families:
        for index in opts.indices:
            arms=[(rotation,m) for rotation in (False,True) for m in
                  (("motion_primitive_search",) if opts.pilot else ARMS)]
            rng_for(SPLIT,index,family,"balanced_run_order").shuffle(arms)
            jobs.extend((family,index,rotation,m) for rotation,m in arms)
    manifest={"planned_arms":len(jobs),"jobs":jobs,"fixture_records":
        [fixture_record(f,i) for f in opts.families for i in opts.indices],
        "graph_profile":"I","graph_last_code_commit":GRAPH_SOURCE,"graph_branch_tip":GRAPH_TIP,
        "integrated_revision":INTEGRATED_REVISION,"decision_budget":BUDGET,"locked_used":False,
        "timers_used":False,"python_allocation_tracing":False,"master_seed":433455,
        "memory_metric":"kernel peak RSS in KiB for one process per mission on Linux",
        "runner_sha256":hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "methods": (["motion_primitive_search"] if opts.pilot else ARMS)}
    opts.output.with_suffix(".manifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
    if not sys.platform.startswith("linux"):
        raise RuntimeError("Run under Linux or WSL so peak RSS is measured in KiB")
    with (opts.output.open("x",encoding="utf-8") as data,
          get_context("spawn").Pool(processes=opts.workers,maxtasksperchild=1) as pool):
        for index,record in enumerate(pool.imap_unordered(execute_job,jobs,chunksize=1),1):
            data.write(json.dumps(record,separators=(",",":"))+"\n")
            data.flush()
            print(index,"/",len(jobs),record["scenario"],record["method"],record["rotation_enabled"],
                  record["outcome"],record["moves"],flush=True)


if __name__=="__main__":
    main()
