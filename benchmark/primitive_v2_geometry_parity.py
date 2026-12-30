"""Independent comparison against the preceding exact sweep implementation."""
from dataclasses import replace
import importlib.util
import json
import math
from pathlib import Path
import random
import sys

from local_planner.contracts import Box, DynamicTrack, Mode, ObservationEvidence, Pose
from local_planner.geometry import SweepEvidenceCache, envelope_evidence_safe
from local_planner.scenarios import M4_SIMULATION_GEOMETRY

baseline=Path(sys.argv[1]).resolve()
spec=importlib.util.spec_from_file_location("local_planner.previous_geometry",baseline/"M4_Local_Planner/local_planner/geometry.py")
previous=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=previous
spec.loader.exec_module(previous)
rng=random.Random(433455)
results={"seed":433455,"comparisons":0,"accepted":0,"rejected":0,"mismatches":0,"by_evidence":{}}
for mode,body in ((Mode.WALK,M4_SIMULATION_GEOMETRY.rolling),(Mode.FLY,M4_SIMULATION_GEOMETRY.flying)):
    z=0. if mode is Mode.WALK else 1.
    for family in ("clear","partitioned","static","tracked_dynamic","untracked_dynamic","occluded"):
        count={"comparisons":0,"accepted":0,"rejected":0}
        results["by_evidence"][mode.value+"_"+family]=count
        for scene in range(5):
            free=(Box((0.,0.,-1.),(6.,4.,3.)),)
            if family=="partitioned":
                free=(Box((0.,0.,-1.),(3.,4.,3.)),Box((3.,0.,-1.),(6.,4.,3.)))
            obstacle=(Box((2.,1.,-.2),(2.4,2.,2.)),) if family in ("static","occluded") else ()
            track=(DynamicTrack("mover",(2.,.2,z+.15),(0.,.4,0.),.14,.02,0,18,.01,.002),) if family=="tracked_dynamic" else ()
            unknown=(Box((3.5,2.5,-.2),(4.,3.,2.),"untracked_dynamic"),) if family=="untracked_dynamic" else ()
            evidence=ObservationEvidence("graph","map",scene+1,scene+1,scene+1,0,free,obstacle,unknown,track,
                 (.01,.02,.01),.02,untracked_motion_speed_bound_mps=.35 if unknown else 0.)
            if family=="occluded":
                evidence=replace(evidence,sensor_origin=(1.2,1.2,.2),sensor_range_m=4.,
                                 sensor_fov_rad=math.pi,sensor_near_range_m=.8)
            cache=SweepEvidenceCache(evidence,body)
            for _ in range(10):
                x,y=rng.uniform(.4,4.8),rng.uniform(.4,3.5)
                yaw=rng.choice((0.,math.pi/4,math.pi/2,math.pi))
                a=Pose(x,y,z,yaw,mode)
                b=Pose(x+rng.choice((0.,.25,.5)),y+rng.choice((-.25,0.,.25)),z,
                       yaw+rng.choice((0.,math.pi/4,-math.pi/4)),mode)
                for start in (0.,2.,6.,17.):
                    duration=rng.choice((.5,1.,2.))
                    expected=previous.envelope_evidence_safe(a,b,body,duration,evidence,{},start_s=start)
                    current=envelope_evidence_safe(a,b,body,duration,evidence,{},start_s=start,sweep_reuse=cache)
                    uncached=envelope_evidence_safe(a,b,body,duration,evidence,{},start_s=start)
                    assert expected==current==uncached,(mode,family,a,b,start,duration)
                    key="accepted" if expected else "rejected"
                    for record in (results,count):
                        record["comparisons"]+=1
                        record[key]+=1
Path(sys.argv[2]).write_text(json.dumps(results,indent=2)+"\n",encoding="utf-8")
print(results["comparisons"],results["accepted"],results["rejected"],"identical verdicts")
