"""Independent continuous visibility partition for narrow/range-boundary cells."""
import json,sys,math
from pathlib import Path
import numpy as np
from continuous_ground_reachability import possible_centres,remove_proven_blocked


def candidate_squares(grid,pitch,footprint,centres,half,target,radius,depth=4):
    fractions=np.arange(1,math.ceil(2*radius/pitch))/math.ceil(2*radius/pitch)
    integral=np.pad((grid==0).astype(np.int32),((1,0),(1,0))).cumsum(0).cumsum(1)
    limit=np.asarray(grid.shape[::-1])-1
    for level in range(depth+1):
        d=np.maximum(np.abs(centres-target)-half,0.)
        centres=centres[np.einsum('ij,ij->i',d,d)<=(radius+1e-10)**2]
        for f in fractions:
            if not len(centres):return centres,half,fractions
            middle=(1-f)*centres+f*target;span=(1-f)*half
            low=np.clip(np.floor((middle-span-1e-10)/pitch).astype(int),(0,0),limit)
            high=np.clip(np.floor((middle+span+1e-10)/pitch).astype(int),(0,0),limit)
            x0,y0=low.T;x1,y1=(high+1).T
            centres=centres[integral[y1,x1]-integral[y0,x1]-integral[y1,x0]+integral[y0,x0]>0]
        centres=remove_proven_blocked(centres,half,grid,pitch,footprint)
        if level<depth:
            half/=2;centres=(centres[:,None,:]+np.array(((-half,-half),(-half,half),(half,-half),(half,half)))).reshape(-1,2)
    return centres,half,fractions


def partition_axis(lo,hi,target,pitch,fractions,count):
    boundaries=np.arange(count+1)*pitch
    cuts=(boundaries[None,:]-fractions[:,None]*target)/(1-fractions[:,None])
    cuts=np.unique(np.r_[lo,hi,cuts[(cuts>lo)&(cuts<hi)]])
    return [(float(x),float(x)) for x in cuts]+list(zip(cuts[:-1],cuts[1:]))


def partition_visibility(grid,pitch,radius,centres,half,target,fractions,support,footprint):
    possible=0;actual=[];tested=0;unresolved=[]
    blocks=np.argwhere(grid!=0)[:,::-1]*pitch
    eps=2e-12
    for c in centres:
        axes=[partition_axis(c[i]-half,c[i]+half,target[i],pitch,fractions,grid.shape[::-1][i]) for i in range(2)]
        for x0,x1 in axes[0]:
            for y0,y1 in axes[1]:
                lo=np.array((x0,y0));hi=np.array((x1,y1));closest=np.clip(target,lo,hi)
                if np.linalg.norm(closest-target)>radius+eps:continue
                middle=(lo+hi)/2;tested+=1
                rays=(middle+fractions[:,None]*(target-middle))/pitch
                # Degenerate boundaries may be subject to floating arithmetic;
                # include both adjacent raster cells for a conservative proof.
                feasible=True
                for rx,ry in rays:
                    ix={int(math.floor(rx-eps)),int(math.floor(rx+eps))}
                    iy={int(math.floor(ry-eps)),int(math.floor(ry+eps))}
                    if not any(0<=x<grid.shape[1] and 0<=y<grid.shape[0] and grid[y,x]==0 for x in ix for y in iy):
                        feasible=False;break
                if not feasible:continue
                gaps=np.maximum(np.maximum(blocks-lo,hi-(blocks+pitch)),0.)
                if np.any(np.einsum('ij,ij->i',gaps,gaps)<(footprint-eps)**2):continue
                possible+=1
                for fraction in (.0001,.01,.1,.5,1.):
                    point=closest+(middle-closest)*fraction
                    if np.linalg.norm(point-target)>radius or not support(*point):continue
                    cells=np.floor((point+fractions[:,None]*(target-point))/pitch).astype(int)
                    if np.all(grid[tuple(cells.T[::-1])]==0):actual.append(point.tolist());break
                else:unresolved.append([lo.tolist(),hi.tolist()])
    return {'possible_rectangles':possible,'actual_clear_views':actual[:20],'tested_rectangles':tested,
            'unresolved_rectangles':unresolved[:20]}


def clearance_refinement(rectangles,grid,pitch,target,radius,footprint,depth=20):
    """Resolve small residual boxes using conservative range and disk bounds."""
    boxes=np.asarray(rectangles,dtype=float).reshape(-1,2,2)
    blocks=np.argwhere(grid!=0)[:,::-1]*pitch
    eps=2e-12
    for level in range(depth+1):
        if not len(boxes):return 0,level
        lo,hi=boxes[:,0],boxes[:,1]
        nearest=np.clip(target,lo,hi)
        delta=nearest-target
        keep=np.einsum('ij,ij->i',delta,delta)<=(radius+eps)**2
        for block in blocks:
            gaps=np.maximum(np.maximum(block-lo,hi-(block+pitch)),0.)
            keep &= np.einsum('ij,ij->i',gaps,gaps)>=(footprint-eps)**2
        boxes=boxes[keep]
        if len(boxes)==0 or level==depth:return len(boxes),level
        lo,hi=boxes[:,0],boxes[:,1];mid=(lo+hi)/2
        boxes=np.concatenate([np.stack((np.where(mask,mid,lo),np.where(mask,hi,mid)),axis=1)
                              for mask in ((False,False),(False,True),(True,False),(True,True))])
        boxes=np.unique(boxes,axis=0)

if __name__=='__main__':
    sys.path.append(str(Path(sys.argv[1]).resolve()));import local_planner;local_planner.__path__.append(str(Path(sys.argv[1]).resolve()/'local_planner'))
    from run_complex import describe,smoke
    from local_planner.contracts import Pose,Mode
    from m4_planning_core.overhead import OverheadWalk
    r=json.loads(Path(sys.argv[2]).read_text());env,start,*_=describe(r['family'],r['scenario_index']);truth=env.observed_world();floor=smoke.Sensor(truth.occupancy,truth.geometry.resolution_m)
    smoke._panoramic_scan(floor,(*start,0.,0.,smoke.NodeMode.WALK))
    for dispatch in r.get('combined_dispatches',r['dispatches']):
        poses=tuple(Pose(*p[:4],Mode(p[4])) for p in dispatch['executed_poses'])
        for p in smoke._traversed_observation_poses(poses,floor.pitch/2):smoke._panoramic_scan(floor,p)
        selected=dispatch.get('selected_observation_pose')
        if selected is not None:smoke._panoramic_scan(floor,(*selected[:4],smoke.NodeMode(selected[4])))
        if poses:p=poses[-1];smoke._panoramic_scan(floor,(*p.xyz(),p.yaw_rad,smoke.NodeMode.WALK))
    assert floor.mask.sum()==r['observation_publications'][-1]['observed_ground_cells']
    observed=smoke._observed_world_snapshot(truth,floor,None)
    checker=OverheadWalk(env.config.walk,env.config.rolling_height_m,env.config.overhead_policy)
    centres,half,_=possible_centres(floor.grid,floor.pitch,env.config.walk.footprint_radius_m,start,8)
    results=[]
    for entry in json.loads(Path(sys.argv[3]).read_text())['potential_witnesses']:
        target=np.asarray(entry['cell']);squares,h,fractions=candidate_squares(floor.grid,floor.pitch,env.config.walk.footprint_radius_m,centres,half,target,smoke.SPEC['range_m'])
        result=partition_visibility(floor.grid,floor.pitch,smoke.SPEC['range_m'],squares,h,target,fractions,
            lambda x,y:checker.check_state(observed,x,y).valid,env.config.walk.footprint_radius_m)
        if not result['actual_clear_views'] and result['possible_rectangles']<=20:
            count,depth=clearance_refinement(result['unresolved_rectangles'],floor.grid,floor.pitch,target,
                smoke.SPEC['range_m'],env.config.walk.footprint_radius_m)
            result.update(refined_clearance_boxes=count,refinement_depth=depth)
        results.append({'target':entry['cell'],'outer_squares':len(squares),**result})
    Path(sys.argv[4]).write_text(json.dumps(results,indent=2)+'\n');print(results,flush=True)
