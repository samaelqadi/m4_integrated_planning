"""Closed-loop development fixtures for the selected M4 software package."""
from __future__ import annotations

import argparse
from collections import defaultdict
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial import cKDTree

from local_planner.algorithms import trajectory_from_path
from local_planner.contracts import DynamicTrack, GlobalEdgeTicket, Movement, Outcome
from local_planner.providers import FaultPlan
from local_planner.scenarios import M4_SIMULATION_GEOMETRY, rng_for
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region
from scripts import integrated_mission_smoke as smoke
from scripts.qualify_incremental_cheaper_flight import _verified_candidate
from scripts.run_campaign import source_hash


LOC = .010
MARGIN = .025
MOUNT_M = .25
GEOMETRY = M4_SIMULATION_GEOMETRY
AIR_MOVES = frozenset(("TAKEOFF", "FLY", "LAND"))
START = (.5625, .6875)


def _environment(*, gap, ceiling=1.5, length=3.75, width=1.5, gap_span=(1.5,1.75)):
    """The gap has no floor support. The air volume above it is unobstructed."""
    base = next(smoke.environments(splits=("development",)))
    footprint = GEOMETRY.rolling.horizontal_radius_m + math.sqrt(2)*LOC + MARGIN
    clearance = .38
    pad = max(footprint,clearance)
    transition = replace(base.config.takeoff,support_radius_m=pad,contact_radius_m=pad,
                         clearance_m=clearance,contact_body_height_m=2*clearance,
                         min_staging_height_m=.55)
    config = replace(base.config,walk=replace(base.config.walk,footprint_radius_m=footprint),
                     takeoff=transition,land=transition,fly_clearance_m=clearance)
    support = (Region("floor_gap",Box((gap_span[0],0.),(gap_span[1],width))),) if gap else ()
    return replace(base,name="autonomous_gap" if gap else "autonomous_corridor",
                   ground_truth=AnalyticSpace(Box((0.,0.),(length,width)),support),
                   air_truth=AnalyticSpace(Box((0.,0.,0.),(length,width,ceiling)),()),
                   config=config)


def _position(pose):
    return (*pose[:2], MOUNT_M if pose[4]==smoke.NodeMode.WALK else pose[2])


def _unknown_points(occupancy, pitch, z_floor=False, *, excluded=None):
    from scripts.rescue_relevance import relevant_unknown
    cells = (np.argwhere(relevant_unknown(occupancy, excluded))[:,::-1]+.5)*pitch
    return np.column_stack((cells,np.zeros(len(cells)))) if z_floor else cells


class AutonomousObservation:
    """A simulated range mapper and upstream crossing-permission provider."""

    def __init__(self, env, rotation, origin_padding_cells=0):
        self.env = env
        self.rotation = rotation
        self.origin_padding_cells = origin_padding_cells
        self.alignment_retried = False
        self.visited = set()
        self.air_edges = {}
        self.landing = None
        self.events = []
        self.rescue_exclusions = None
        self.map_adapter = smoke.MapEvidenceAdapter(obstacle_detection_probability=1.,
                                                    false_positive_probability=0.)

    def scan(self, floor, sky, pose):
        origin = _position(pose)
        self.visited.add(origin)
        # The fixture's unobstructed air permits a bounded depth observation
        # of the ground plane. A missing floor return is marked unsupported.
        # The truth surfaces and rays stay inside this mapping simulator.
        ground = np.column_stack((floor.points,np.zeros(len(floor.points))))
        distance_sq = ((ground-origin)**2).sum(axis=1)
        floor.mask.ravel()[:] |= distance_sq <= smoke.SPEC["range_m"]**2
        smoke._panoramic_scan(sky,(*origin,pose[3],pose[4]))

    def publish(self, observed):
        pad = self.origin_padding_cells
        if not pad:
            return observed
        grid = observed.geometry
        geometry = replace(grid,cols=grid.cols+pad,origin_x_m=grid.origin_x_m-pad*grid.resolution_m)
        return replace(observed,geometry=geometry,
            occupancy=np.pad(observed.occupancy,((0,0),(pad,0)),constant_values=-1),
            elevation_m=np.pad(observed.elevation_m,((0,0),(pad,0)),constant_values=np.nan))

    def retry_alignment(self,observed,current):
        """One alternate grid origin after a sealed observed gap lacks a route."""
        if self.alignment_retried or self.air_edges:
            return False
        sealed=np.flatnonzero(np.all(observed.occupancy>0,axis=0))
        if not sealed.size:
            return False
        boundary=observed.geometry.origin_x_m+(sealed[-1]+1)*observed.geometry.resolution_m
        if current[0]>=boundary:
            return False
        self.origin_padding_cells=1-self.origin_padding_cells
        self.alignment_retried=True
        return True

    def targets(self, observed, revision, current):
        grid = observed.geometry
        pad = self.origin_padding_cells
        excluded_ground,excluded_air=(self.rescue_exclusions if self.rescue_exclusions is not None else (None,None))
        ground = _unknown_points(observed.occupancy[:,pad:],grid.resolution_m,True,excluded=excluded_ground)
        ground += (grid.origin_x_m+pad*grid.resolution_m,grid.origin_y_m,0.)
        air = _unknown_points(observed.airspace.occupancy,
                              observed.airspace.geometry.resolution_m,excluded=excluded_air)
        points = np.concatenate((ground,air))
        if len(points):
            tree = cKDTree(points)
            candidates = {i for i,pose in revision.states.items()
                          if pose[4]==smoke.NodeMode.WALK and _position(pose) not in self.visited
                          and tree.query(_position(pose),k=1)[0]<=smoke.SPEC["range_m"]}
        else:
            candidates = set()
        if self.landing is not None and current[4]==smoke.NodeMode.FLY:
            candidates.update(i for i,pose in revision.states.items() if pose==self.landing)
        return candidates

    def air_permissions(self, observed, revision, weights, current):
        airborne = current[4]==smoke.NodeMode.FLY
        if airborne and not self.air_edges:
            return frozenset()
        previous_landing = self.landing
        self.air_edges.clear()
        self.landing = None
        # A full-width band of observed unsupported floor proves a crossing
        # cannot crawl. An unknown cell or a missing graph edge proves nothing.
        sealed = np.flatnonzero(np.all(observed.occupancy>0,axis=0))
        if not sealed.size:
            return frozenset()
        pitch = observed.geometry.resolution_m
        boundary = observed.geometry.origin_x_m+(sealed[-1]+1)*pitch
        if not airborne and current[0]>=boundary:
            return frozenset()
        start = next((i for i,p in revision.states.items() if p==current), None)
        if start is None:
            return frozenset()
        targets = self.targets(observed,revision,current)
        if airborne:
            # Finishing a previously authorized crossing includes landing even
            # when a fresh scan has already seen every remaining frontier.
            targets.update(b for _,b,m in revision.edges.values()
                           if m.movement.value=="LAND" and m.target[0]>boundary)
        goals = sorted(((i,p) for i,p in revision.states.items()
                        if i in targets and p[0]>boundary and
                        (self.rotation or abs(p[3])<1e-9)),
                       key=lambda item:((item[1]!=previous_landing,math.dist(item[1][:3],current[:3]),item[0])
                                        if airborne else (-item[1][0],abs(item[1][1]-START[1]),item[0])))
        caps = smoke._stack_capabilities(revision,rotation_enabled=self.rotation,flight_authorized=True,
            can_stop=True,can_hover=True,provider_revision=1,robot_geometry=GEOMETRY)
        adjacency = defaultdict(list)
        for i,(a,b,motion) in revision.edges.items():
            kind = motion.movement.value
            if ((kind=="ROTATE" and not self.rotation) or (airborne and kind=="TAKEOFF") or
                    (kind=="LAND" and (motion.target[0]<boundary or
                     (not self.rotation and abs(motion.target[3])>=1e-9)))):
                continue
            adjacency[a].append({"edge_id":i,"target_node_id":b,"motion":{"movement":kind},
                                 "v5_weight":{"weight":weights[i][0]}})
        evidence = {}
        def edge_safe(edge_id):
            a,b,motion = revision.edges[edge_id]
            movement = Movement(motion.movement.value)
            poses = tuple(smoke.Pose(*p[:4],smoke._mode(p[4])) for p in (motion.source,motion.target))
            ticket = GlobalEdgeTicket("autonomous-permission",observed.frame_id,revision.number,
                                      revision.map_revision,1,edge_id,revision.number,a,b,movement,*poses)
            key = (poses[0].mode,poses[1].mode)
            if key not in evidence:
                evidence[key] = smoke._map_evidence(self.map_adapter,observed,ticket,self.env,
                                                     revision.map_revision,localization_limit_m=LOC)
            trajectory = trajectory_from_path(tuple(p.xyz() for p in poses),ticket,caps,{})
            return smoke.trajectory_evidence_safe(trajectory,evidence[key],caps,{})

        excluded = set()
        for goal, pose in goals:
            route = _verified_candidate(adjacency,start,goal,flight=True,
                                        check=edge_safe,excluded=excluded,initial_stage=2 if airborne else 0)
            if route is None:
                continue
            self.air_edges = {i:revision.edges[i] for i in route["edge_ids"]
                              if revision.edges[i][2].movement.value in AIR_MOVES}
            self.landing = pose
            self.events.append({"map_revision":revision.map_revision,"graph_revision":revision.number,
                                "policy":"authorized crossing continuation" if airborne else
                                         "observed full-width unsupported floor",
                                "unsupported_columns":sealed.tolist(),"route_v5":route["cost_v5"],
                                "air_edges":list(self.air_edges)})
            break
        return frozenset(self.air_edges)


CASES = {
    "straight_off": (False,False,True,3.75,1.5),
    "gap_off": (True,False,True,3.75,1.5),
    "gap_mixed_off": (True,False,True,3.75,1.5),
    "gap_on": (True,True,True,3.75,1.5),
    "gap_denied_off": (True,False,False,3.75,1.5),
    "long_gap_off": (True,False,True,4.25,1.5),
    "gap_invalid_land_off": (True,False,True,3.75,1.5),
    "gap_partial_takeoff_off": (True,False,True,3.75,1.5),
    "straight_partial_off": (False,False,True,3.75,1.5),
    "straight_cancel_off": (False,False,True,3.75,1.5),
    "straight_rejection_off": (False,False,True,3.75,1.5),
    "straight_rejection_on": (False,True,True,3.75,1.5),
    "straight_feedback_off": (False,False,True,3.75,1.5),
    "straight_outage_off": (False,False,True,3.75,1.5),
}

AIR_COMPLETION = {"gap_off","gap_on","long_gap_off","gap_mixed_off"}
EXPECTED_BLOCKS = {"gap_denied_off":"NO_REACHABLE_TARGET",
                   "gap_invalid_land_off":"NO_REACHABLE_TARGET",
                   "straight_rejection_off":"NO_REACHABLE_TARGET",
                   "straight_outage_off":"UNRESOLVED",
                   "gap_partial_takeoff_off":"UNRESOLVED"}


def acceptance(name, row):
    dispatches = row["dispatches"]
    publications = row["observation_publications"]
    actual = [move for d in dispatches for move in d.get("executed_movements",())]
    allowed = {p["map_revision"]:p["allowed_air_edges"] for p in publications}
    settlement = EXPECTED_BLOCKS.get(name,"COMPLETE")
    tests = {
        "status":row["outcome"]==settlement,
        "no_false_completion":row["mission_completion_verified"]==(settlement=="COMPLETE"),
        "safe":not any(row[key] for key in ("unsafe_approvals","execution_collisions",
                                         "execution_unverified","unauthorized_dispatches","duplicate_dispatches")),
        "dispatch_audit":all(not d.get("swept_oracle_failures") and
                             len(d.get("durations_s",()))==len(d.get("executed_movements",()))
                             for d in dispatches),
        "first_publication_partial":publications[0]["unknown_ground_cells"]>0 and
                                    publications[0]["unknown_air_cells"]>0,
        "revealed_in_pieces":settlement!="COMPLETE" or len({p["graph_revision"] for p in publications})>1,
        "rotation_contract":row["rotation_enabled"] or ("ROTATE" not in actual and all(
            abs(math.remainder(b[3]-a[3],math.tau))<1e-9 for d in dispatches
            for a,b in zip(d.get("executed_poses",()),d.get("executed_poses",())[1:]))),
        "air_authorization":all(d["movement"] not in AIR_MOVES or
                                allowed[d["map_revision"]][d["movement"]]>0
                                for d in dispatches),
        "execution_pricing":row["execution_pricing_failures"]==0,
    }
    if name in AIR_COMPLETION:
        air = [move for move in actual if move in AIR_MOVES]
        tests["cross_and_land"]=(len(air)>=3 and air[0]=="TAKEOFF" and air[-1]=="LAND" and
                                 set(air[1:-1])=={"FLY"} and row["final_confirmed_pose"] is not None and
                                 row["final_confirmed_pose"][0]>row["fixture"]["gap_span"][1] and
                                 row["final_confirmed_pose"][4]=="WALK")
        tests["fresh_scan_before_takeoff"]=any(d["movement"]=="TAKEOFF" and d["map_revision"]>1
                                                for d in dispatches)
        tests["independent_feasible_crossing"]=not row["witness_failures"]
    elif name=="gap_partial_takeoff_off":
        tests["classified_interruption"]=actual.count("TAKEOFF")==1 and "LAND" not in actual and (
            "partial pose was absent" in row["reason"])
    else:
        tests["no_unnecessary_flight"]=not any(move in AIR_MOVES for move in actual)
    if name=="gap_invalid_land_off":
        tests["asymmetric_transition"]=any(p["available_air_edges"]["TAKEOFF"] for p in publications) and not any(
            p["available_air_edges"]["LAND"] for p in publications)
    if name=="straight_outage_off":
        tests["unconfirmed_pose_stops"]=len(dispatches)==1 and row["final_confirmed_pose"] is None
    fault_counter = {"straight_partial_off":"partials","straight_cancel_off":"cancellations",
                     "straight_rejection_off":"provider_rejections","straight_rejection_on":"provider_rejections",
                     "straight_feedback_off":"stale_feedback","gap_partial_takeoff_off":"partials"}.get(name)
    if fault_counter:
        tests["fault_exercised"]=row["provider_operations"].get(fault_counter,0)>0
    if name=="straight_feedback_off":
        tests["duplicate_feedback_exercised"]=row["provider_operations"].get("duplicate_feedback",0)>0
    if name=="gap_mixed_off":
        tests["dynamic_obstacle_exercised"]=row["body_oracle_operations"].get("dynamic_volume_checks",0)>0
    return {"expected_status":settlement,"checks":tests,"passed":all(tests.values())}


def _crossing_witness(env,gap_span,rotation):
    """Independent continuous witness retained outside both planners."""
    a = gap_span[0]-.4375
    b = gap_span[1]+.4375
    y = START[1]
    walk, fly = smoke.Mode.WALK, smoke.Mode.FLY
    height = max(.625, env.config.staging_height_m)
    poses = tuple(smoke.Pose(x,y,z,0.,mode) for x,z,mode in (
        (START[0],0.,walk),(a,0.,walk),(a,height,fly),(b,height,fly),(b,0.,walk),(b+.375,0.,walk)))
    movements=(Movement.FORWARD,Movement.TAKEOFF,Movement.FLY,Movement.LAND,Movement.FORWARD)
    view=SimpleNamespace(poses=poses,movements=movements,durations_s=(4.,)*5)
    world=smoke._truth_world(env)
    caps=smoke._stack_capabilities(SimpleNamespace(edges={}),rotation_enabled=rotation,flight_authorized=True,
        can_stop=True,can_hover=True,provider_revision=1,robot_geometry=GEOMETRY)
    reference = smoke.FlightReference(env,world,env.config.fly_clearance_m,env.config.takeoff.flight_half_height_m)
    return smoke._audit_local_trajectory(env,world,reference,view) + (
        smoke._audit_body_truth(env,caps,(),view,0,{}))


def run(name,random_index=None,cohort="development",origin_padding_cells=0,*,profile_file=None,profile=None,max_decisions=None):
    gap,rotation,permission,length,ceiling = CASES[name]
    width,gap_span=1.5,(1.5,1.75)
    if random_index is not None:
        split=f"autonomous_gap_{cohort}_v1"
        def draw(stream,values):
            return rng_for(split,random_index,"indoor_gap",stream).choice(values)
        length=draw("length",(3.625,3.75,3.875,4.,4.125))
        width=draw("width",(1.375,1.5,1.625))
        ceiling=draw("ceiling",(1.375,1.5,1.625))
        left=draw("gap_position",(1.5,1.625))
        gap_span=(left,left+draw("gap_width",(.125,.25)))
    env = _environment(gap=gap,length=length,ceiling=ceiling,width=width,gap_span=gap_span)
    if profile_file is not None:
        from m4_planning_core.robot_geometry import build_robot_config, load_robot_geometry
        from m4_planning_core.tuned_profiles import load_profiles

        root = Path(smoke.__file__).resolve().parents[2]
        spec = load_profiles(profile_file)
        profile = spec["main"] if profile is None else profile
        robot = load_robot_geometry(root / spec["robot"])
        env = replace(env, config=build_robot_config(
            robot, max_support_variation_m=.03, max_step_height_m=.08,
            staging_height_m=.875, overhead_policy="known_free"))
    if name=="gap_invalid_land_off":
        env=replace(env,config=replace(env.config,land=replace(env.config.land,min_staging_height_m=.75)))
    faults = {
        "straight_partial_off":FaultPlan(execute_outcomes=((1,Outcome.PARTIAL),)),
        "straight_cancel_off":FaultPlan(execute_outcomes=((1,Outcome.CANCELLED),)),
        "straight_rejection_off":FaultPlan(execute_outcomes=((1,Outcome.REJECTED),)),
        "straight_rejection_on":FaultPlan(execute_outcomes=((1,Outcome.REJECTED),)),
        "straight_feedback_off":FaultPlan(stale_feedback_calls=frozenset({1}),
                                          duplicate_feedback_calls=frozenset({2})),
        "straight_outage_off":FaultPlan(execute_outcomes=((1,Outcome.PROVIDER_OUTAGE),),
                                        unavailable_reconcile_calls=frozenset({1}))}
    observer = AutonomousObservation(env,rotation,origin_padding_cells)
    track = DynamicTrack("near_launch_crossing",(.96,START[1],.15),(0.,.07,0.),.05,0.,0,12)
    def observe_track(pose,tick):
        center=tuple(x+velocity*tick for x,velocity in zip(track.position,track.velocity_mps))
        return (replace(track,position=center,observed_at_tick=tick,valid_through_tick=tick+12),) if tick<12 else ()
    moving = name=="gap_mixed_off"
    result = smoke.run_full_mission(name,"motion_primitive_search",environment=env,
        mixed_observer=observer,rotation_enabled=rotation,flight_authorized=permission,
        can_stop=True,can_hover=permission,robot_geometry=GEOMETRY,panoramic_observation=True,
        faults=faults.get(name),
        dynamic_truth=(track,) if moving else (),dynamic_observer=observe_track if moving else None,
        dynamic_observation_ticks=tuple(range(1,20)) if moving else (),
        transition_interruption=Outcome.PARTIAL if name=="gap_partial_takeoff_off" else None,
        localization_limit_m=LOC,graph_profile="A" if profile_file is None else profile,
        graph_profile_file=profile_file,launch_xy=START,max_decisions=max_decisions,
        planner_params=smoke.LocalPlanner.M4_PARAMETERS)
    result.update({"case":name,"permission_events":observer.events,
                   "fixture":{"length_m":length,"width_m":width,"ceiling_m":ceiling,"gap_span":gap_span,
                              "random_index":random_index,"cohort":cohort if random_index is not None else None,
                              "origin_padding_cells":origin_padding_cells},
                   "witness_failures":_crossing_witness(env,gap_span,rotation) if name in AIR_COMPLETION else [],
                   "source_sha256":source_hash(),
                   "runner_sha256":hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                   "smoke_sha256":hashlib.sha256(Path(smoke.__file__).read_bytes()).hexdigest(),
                   "timers_used":False})
    result["acceptance"]=acceptance(name,result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case",choices=CASES,required=True)
    parser.add_argument("--random-index",type=int)
    parser.add_argument("--cohort",choices=("development","validation"),default="development")
    parser.add_argument("--origin-padding-cells",type=int,choices=(0,1),default=0)
    parser.add_argument("--profile-file",type=Path)
    parser.add_argument("--profile",choices=("I","A","F"))
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--max-decisions",type=int,default=None,
                        help="optional diagnostic limit for development experiments")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("choose a new output to preserve evidence")
    if args.random_index is not None and (args.case not in ("gap_on","gap_off") or args.random_index<0):
        parser.error("random case indices apply to paired gap_on and gap_off runs")
    if args.profile is not None and args.profile_file is None:
        parser.error("--profile requires --profile-file")
    result = run(args.case,args.random_index,args.cohort,args.origin_padding_cells,
                 profile_file=args.profile_file,profile=args.profile,max_decisions=args.max_decisions)
    with args.output.open("x",encoding="utf-8") as stream:
        json.dump(result,stream,indent=2)
    print(result["outcome"],result["moves"],result.get("mission_completion_missing_free_cells"),
          result["acceptance"],flush=True)
    raise SystemExit(0 if result["acceptance"]["passed"] else 1)
