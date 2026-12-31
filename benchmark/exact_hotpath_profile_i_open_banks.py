"""Positive-control attempt for a crawl-infeasible gap using tuned Profile I."""
import argparse
from dataclasses import replace
import json
from pathlib import Path

from examples.build_graph import SETTINGS,robot_config
from local_planner.scenarios import M4_SIMULATION_GEOMETRY
from scripts import integrated_mission_smoke as smoke
from scripts.qualify_autonomous_integrated import AutonomousObservation

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("output",type=Path)
args=parser.parse_args()

# The original harder gap cases retain their geometry and sensor settings.
# This development control exposes a wider, unobstructed far bank.
from scripts.qualify_autonomous_integrated import _environment
layout=_environment(gap=True,length=3.625,width=2.0,ceiling=1.625,gap_span=(1.375,1.5))
world=replace(layout,name="profile_i_open_banks_development",seed=433455,config=robot_config())
observer=AutonomousObservation(world,True)
row=smoke.run_full_mission("open_banks_gap","motion_primitive_search",environment=world,
    launch_xy=(.8125,.9375),rotation_enabled=True,flight_authorized=True,can_stop=True,can_hover=True,
    panoramic_observation=True,robot_geometry=M4_SIMULATION_GEOMETRY,mixed_observer=observer,
    graph_profile="I",graph_profile_file=SETTINGS,localization_limit_m=.01,max_decisions=64,
    planner_params=smoke.LocalPlanner.M4_PARAMETERS,measure_python_peak=False)
row["permission_events"]=observer.events
row["development_fixture"]={"length_m":3.625,"width_m":2.,"ceiling_m":1.625,"gap_m":[1.375,1.5]}
assert row["observation_publications"][0]["unknown_ground_cells"]>0
assert row["graph_profile"]=="I"
with args.output.open("x",encoding="utf-8",newline="\n") as stream:
    json.dump(row,stream,indent=2)
executed=[move for d in row["dispatches"] for move in d.get("executed_movements",())]
print(row["outcome"],row["moves"],{m:executed.count(m) for m in ("TAKEOFF","FLY","LAND")},flush=True)
