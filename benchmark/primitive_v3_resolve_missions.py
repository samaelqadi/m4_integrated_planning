"""Unresolved development mission investigation, preserving graph and safety providers."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import defaultdict, deque
import json
from pathlib import Path
import sys
from unittest.mock import patch

study=Path(sys.argv[1]).resolve()
sys.path.append(str(study))
import local_planner
local_planner.__path__.append(str(study/"local_planner"))
import numpy as np
import run_complex
from integration.stack import Stack
from scripts import integrated_mission_smoke as smoke
from scripts.qualify_autonomous_integrated import _position


class SupportRayCrossing(run_complex.OccludedCrossing):
    """Synthetic downward range rays: an unsupported floor is not an opaque wall.

    Ground endpoints are marked only when within the original range and the ray
    through the true 3D air voxels is unobstructed. Occupied voxels still occlude.
    The planner receives only the resulting observations, never the truth.
    """
    def scan(self, floor, sky, pose):
        origin=np.asarray(_position(pose))
        self.visited.add(tuple(origin))
        points=np.column_stack((floor.points,np.zeros(len(floor.points))))
        delta=points-origin
        radius=smoke.SPEC["range_m"]
        candidates=np.flatnonzero(~floor.mask.ravel() & (floor.grid.ravel()!=-1) &
                                 (np.einsum("ij,ij->i",delta,delta)<=radius**2))
        steps=int(np.ceil(2*radius/sky.pitch))
        shape=np.asarray(sky.grid.shape[::-1])
        for f in np.arange(1,steps)/steps:
            cells=np.floor((origin+f*delta[candidates])/sky.pitch).astype(int)
            inside=np.all((cells>=0)&(cells<shape),axis=1)
            allowed=np.zeros(len(candidates),dtype=bool)
            if inside.any():
                selected=cells[inside]
                allowed[inside]=sky.grid[tuple(selected.T[::-1])]==0
            candidates=candidates[allowed]
            if not len(candidates):
                break
        floor.mask.ravel()[candidates]=True
        smoke._panoramic_scan(sky,(*origin,pose[3],pose[4]))


def run_case(job):
    family,index,rotation,budget,ray_fix,view_fix=job
    run_complex.BUDGET=budget
    orig=smoke.run_full_mission
    original_update=Stack.update_targets
    original_next=Stack.next
    terminal=[]
    target_sets={}

    def update(stack,*args,**kwargs):
        ok=original_update(stack,*args,**kwargs)
        if ok:
            target_sets[stack.id]=set(args[-1])
        return ok

    def next_decision(stack,*args,**kwargs):
        result=original_next(stack,*args,**kwargs)
        if result.get("status") in ("NO_REACHABLE_TARGET","UNRESOLVED","COMPLETE"):
            adjacency=defaultdict(list)
            for edge in stack._allowed:
                a,b,_=stack.revision.edges[edge]
                adjacency[a].append(b)
            start=stack.confirmed_node_id
            seen={start}
            pending=deque([start])
            while pending:
                for successor in adjacency[pending.popleft()]:
                    if successor not in seen:
                        seen.add(successor)
                        pending.append(successor)
            targets=target_sets.get(stack.id,set())
            positions=[stack.revision.states[node] for node in seen if node in stack.revision.states]
            terminal.append({"status":result["status"],"reachable_nodes":len(positions),
                "reachable_xy_positions":len({p[:2] for p in positions}),
                "reachable_yaw_states":sorted({p[3] for p in positions}),
                "reachable_x_bounds":[min(p[0] for p in positions),max(p[0] for p in positions)] if positions else None,
                "reachable_y_bounds":[min(p[1] for p in positions),max(p[1] for p in positions)] if positions else None,
                "outstanding_viewpoint_nodes":len(targets),"reachable_viewpoint_nodes":len(seen & targets),
                "has_local_exclusions":stack.has_local_exclusions()})
        return result

    def configured(*args,**kwargs):
        if view_fix:
            kwargs["mapping_viewpoints"]=True
        return orig(*args,**kwargs)
    with patch.object(smoke,"run_full_mission",configured), patch.object(Stack,"update_targets",update), patch.object(Stack,"next",next_decision):
        with patch.object(run_complex,"OccludedCrossing",SupportRayCrossing if ray_fix else run_complex.OccludedCrossing):
            row=run_complex.execute(family,index,rotation,"motion_primitive_search")
    row.update(decision_budget=budget,support_ray_fixture=ray_fix,dynamic_viewpoint_fixture=view_fix,terminal_reachability=terminal)
    return row


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("study")
    parser.add_argument("output",type=Path)
    parser.add_argument("--budget",type=int,default=768)
    parser.add_argument("--workers",type=int,default=4)
    parser.add_argument("--mixed-off-only",action="store_true")
    opts=parser.parse_args()
    jobs=[("room_loop",4,True,opts.budget,False,False),
          ("mixed_clutter",4,False,opts.budget,False,True),
          ("obstructed_flight_crossing",4,True,opts.budget,True,False),
          ("mixed_clutter",4,True,opts.budget,False,True)]
    if opts.mixed_off_only:
        jobs=[jobs[1]]
    with ProcessPoolExecutor(opts.workers) as pool, opts.output.open("x",encoding="utf-8") as stream:
        futures={pool.submit(run_case,job):job for job in jobs}
        from concurrent.futures import as_completed
        for future in as_completed(futures):
            row=future.result()
            stream.write(json.dumps(row,separators=(",",":"))+"\n")
            stream.flush()
            print(row["scenario"],row["rotation_enabled"],row["outcome"],row["moves"],
                  row["mission_completion_seen_free_cells"],row["mission_completion_required_free_cells"],flush=True)
