"""Laptop process-cycle measurement of affected static rotation decisions."""
import argparse
import ctypes
import json
from pathlib import Path
import sys
from dataclasses import replace

p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('output',type=Path);args=p.parse_args()
sys.path[:0]=[str(args.root/'M4_Local_Planner'),str(args.root)]
from local_planner.algorithms import LocalPlanner
from local_planner.contracts import Box,Capabilities,GlobalEdgeTicket,Mode,Movement,ObservationEvidence,Pose
from local_planner.providers import IntegratedV5QuoteAdapter,SimMotionControl
from local_planner.scenarios import M4_DRAWING_GEOMETRY
kernel=ctypes.WinDLL('kernel32',use_last_error=True)
kernel.GetCurrentProcess.restype=ctypes.c_void_p
kernel.QueryProcessCycleTime.argtypes=(ctypes.c_void_p,ctypes.POINTER(ctypes.c_ulonglong))
process=kernel.GetCurrentProcess()
def cycles():
    count=ctypes.c_ulonglong()
    if not kernel.QueryProcessCycleTime(process,ctypes.byref(count)):raise ctypes.WinError(ctypes.get_last_error())
    return count.value
caps=Capabilities(provider_revision=1,modes=frozenset({Mode.WALK}),movement_types=frozenset({Movement.FORWARD,Movement.ROTATE}),
    max_speed_mps=((Mode.WALK,1.5),),max_acceleration_mps2=((Mode.WALK,1.5),),max_yaw_rate_radps=((Mode.WALK,1.2),),
    max_slope_rad=((Mode.WALK,.6),),footprint_radius_m=((Mode.WALK,.15),),can_stop=True,can_rotate=True,can_hover=False,
    can_reverse=False,modified_trajectory_authorized=True,robot_geometry=M4_DRAWING_GEOMETRY)
a=Pose(1.,1.,0.,0.,Mode.WALK);b=replace(a,yaw_rad=1.2)
x=Pose(5.374757657555467,1.3060831013486263,0.,0.5179300143447966,Mode.WALK);y=replace(x,yaw_rad=-2.863602750177457)
walls=(Box((5.5,1.625,-1.),(6.625,1.875,.45)),Box((4.75,1.5,-1.),(5.,5.375,.45)))
rows=[]
for name,start,end,obstacles,sigma in [('clear_direct',a,b,(),(.005,)*3),('corner_recovery',x,y,walls,(.005,)*3),('blocked_corner',x,y,walls,(.012,)*3)]:
    e=ObservationEvidence('g','map',1,1,1,0,(Box((0.,0.,-1.),(7.,6.,1.)),),obstacles,localization_sigma_m=sigma,obstacle_uncertainty_m=.025)
    ticket=GlobalEdgeTicket('g','map',1,1,1,1,1,1,2,Movement.ROTATE,start,end)
    # Warm-up and isolate the decision measured from provider construction.
    for rep in range(17):
        planner=LocalPlanner.for_m4(SimMotionControl(caps),IntegratedV5QuoteAdapter(rotation_cost_per_rad=.5))
        t=cycles();decision=planner.plan(ticket,e,start);cost=cycles()-t
        if rep:rows.append({'case':name,'rep':rep,'cycles':cost,'outcome':decision['kind'],'source':decision.get('source'),'counters':planner.counters,'quote':decision.get('quote_v5')})
args.output.write_text(json.dumps(rows,indent=2)+'\n')
print(args.output,len(rows))
