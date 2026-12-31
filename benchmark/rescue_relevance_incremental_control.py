"""Incremental simulation control for a certified too-small enclosed pocket."""
from dataclasses import replace
import json
from pathlib import Path
import sys

import numpy as np
from m4_planning_core.analytic_geometry import AnalyticSpace,Box,Region
from scripts import integrated_mission_smoke as smoke
from scripts.rescue_relevance import RescueTargetModel,certified_non_target_cells
from local_planner.scenarios import M4_SIMULATION_GEOMETRY
from m4_planning_core.robot_geometry import build_robot_config,load_robot_geometry

root=smoke._integrated_root
base=next(smoke.environments(splits=("development",)))
pitch=smoke.GROUND_RESOLUTION
# All solid walls are aligned to whole occupancy cells in this control.
# A single 0.125 m by 0.125 m cavity is surrounded by certified solid cells.
# Even expanding both axes by 0.04 m leaves a width below 0.20 m.
x,y=1.875,1.375
w,h=4.,3.
regions=(Region("pocket_west",Box((x-pitch,y-pitch),(x,y+2*pitch))),
         Region("pocket_east",Box((x+pitch,y-pitch),(x+2*pitch,y+2*pitch))),
         Region("pocket_south",Box((x,y-pitch),(x+pitch,y))),
         Region("pocket_north",Box((x,y+pitch),(x+pitch,y+2*pitch))))
config=build_robot_config(load_robot_geometry(root/"config/robots/m4_cylinder.yaml"),
        max_support_variation_m=.03,max_step_height_m=.08,flight_enabled=False)
env=replace(base,name="certified_small_pocket_development",seed=433455,
          ground_truth=AnalyticSpace(Box((0.,0.),(w,h)),regions),queries=(),config=config)
truth=env.observed_world()
model=RescueTargetModel(subdivisions=16)
# This is the separate reference from the analytic control's geometry. The
# mapping callback below receives only observed, whole-cell solid evidence.
oracle_mask=certified_non_target_cells(truth.occupancy>0,pitch,model)
row,col=truth.geometry.xy_to_cell(x+pitch/2,y+pitch/2)
assert not truth.occupancy[row,col] and oracle_mask[row,col], (truth.occupancy[row,col],oracle_mask[row,col])
assert pitch+2*model.geometry_uncertainty_m<model.minimum_diameter_m


def mapping_exclusions(observed):
    return (certified_non_target_cells(observed.occupancy>0,pitch,model),)


result=smoke.run_full_mission("certified_small_pocket","motion_primitive_search",environment=env,
    rotation_enabled=True,flight_authorized=False,can_stop=True,robot_geometry=M4_SIMULATION_GEOMETRY,
    panoramic_observation=True,mapping_viewpoints=True,launch_xy=(.6875,.6875),
    localization_limit_m=.01,graph_profile="I",graph_profile_file=root/"config/profiles/real_scale.yaml",
    max_decisions=None,planner_params=smoke.LocalPlanner.M4_PARAMETERS,measure_python_peak=False,
    rescue_exclusion_provider=mapping_exclusions,rescue_oracle_exclusions=(oracle_mask,))
result["target_model"]={"minimum_diameter_m":model.minimum_diameter_m,
                        "geometry_uncertainty_m":model.geometry_uncertainty_m,
                        "pocket_size_m":[pitch,pitch],"whole_cell_solid_fixture":True}
with Path(sys.argv[1]).open("x",encoding="utf-8",newline="\n") as stream:
    json.dump(result,stream,indent=2)
print(result["outcome"],result["moves"],result["mission_completion_seen_free_cells"],
      result["mission_completion_required_free_cells"],result["mission_completion_excluded_free_cells"],flush=True)
