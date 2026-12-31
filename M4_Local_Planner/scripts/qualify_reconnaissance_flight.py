"""Development-only upstream authorization for bounded observation sorties.

A recon sortie can be considered only after a fully observed unsupported band
precludes crawling to the far bank and reachable ground viewpoints are exhausted.
It uses edges in the actual Graph Generation publication, V5 weights, and the
same swept-volume checks. A complete observed return landing is mandatory.
The Local Planner still receives ordinary directed tickets from the Stack.
"""
from collections import defaultdict, deque
import heapq
import hashlib
import math

import numpy as np

from local_planner.algorithms import trajectory_from_path
from local_planner.contracts import GlobalEdgeTicket, Movement
from scripts import integrated_mission_smoke as smoke
from scripts.qualify_autonomous_integrated import AutonomousObservation, AIR_MOVES, GEOMETRY, _position


def shortest_paths(adjacency, roots):
    costs={node:0. for node in roots}
    predecessor={}
    queue=[(0.,node) for node in roots]
    heapq.heapify(queue)
    while queue:
        cost,node=heapq.heappop(queue)
        if cost!=costs[node]:
            continue
        for target,edge,weight in adjacency.get(node,()):
            total=cost+weight
            if total<costs.get(target,math.inf):
                costs[target]=total
                predecessor[target]=(node,edge)
                heapq.heappush(queue,(total,target))
    return costs,predecessor


def edge_chain(predecessor,node):
    edges=[]
    while node in predecessor:
        node,edge=predecessor[node]
        edges.append(edge)
    return edges,node


class ReconnaissanceObservation(AutonomousObservation):
    def __init__(self,env,rotation,*,localization_limit_m=.012):
        super().__init__(env,rotation)
        self.location_limit=localization_limit_m
        self.scout=None
        self.scout_via=None
        self.scout_forced=False
        self.return_landing=None
        self.recon_active=False
        self.sortie_count=0
        self.last_recon_diagnostic={}
        self.terminal_reviews=set()
        self.attempted_scout_edges=set()

    def retry_alignment(self,observed,current):
        self._finish_sortie(current)
        if super().retry_alignment(observed,current):
            return True
        # An unchanged graph publication can retain the earlier flight
        # permission even after all ground viewpoints have been consumed.
        # Re-anchor a fresh authorization review once per actual observed
        # map and confirmed pose, without changing the grid origin or truth.
        if self.air_edges or current[4]!=smoke.NodeMode.WALK:
            return False
        sealed=np.flatnonzero(np.all(observed.occupancy>0,axis=0))
        if not sealed.size:
            return False
        digest=hashlib.sha256(observed.occupancy.tobytes())
        digest.update(observed.airspace.occupancy.tobytes())
        key=(digest.hexdigest(),current,len(self.visited))
        if key in self.terminal_reviews:
            return False
        self.terminal_reviews.add(key)
        self.events.append({"policy":"terminal observed-map authorization review","confirmed_pose":current})
        return True

    def _finish_sortie(self,current):
        if self.scout_via==current:
            self.scout_via=None
        if self.scout_forced and self.scout_via is None and current==self.scout:
            self.scout_forced=False
            self.scout=None
        if (self.recon_active and current[4]==smoke.NodeMode.WALK and self.return_landing==current
                and (self.scout is None or (not self.scout_forced and _position(self.scout) in self.visited))):
            self.recon_active=False
            self.scout=None
            self.scout_via=None
            self.scout_forced=False
            self.return_landing=None
            self.landing=None
            self.air_edges.clear()

    def targets(self,observed,revision,current):
        self._finish_sortie(current)
        if self.recon_active:
            desired=self.scout_via or (self.scout if self.scout is not None and
                (self.scout_forced or _position(self.scout) not in self.visited) else self.return_landing)
            matches={i for i,p in revision.states.items() if p==desired}
            if matches:
                return matches
            if self.return_landing is not None:
                return {i for i,p in revision.states.items() if p==self.return_landing}
        return super().targets(observed,revision,current)

    def _unknown_far_side(self,observed,boundary,*,all_sides=False):
        from scripts.rescue_relevance import relevant_unknown
        pad=self.origin_padding_cells
        excluded_ground,excluded_air=(self.rescue_exclusions if self.rescue_exclusions is not None else (None,None))
        ground=np.argwhere(relevant_unknown(observed.occupancy[:,pad:],excluded_ground))[:,::-1]
        ground=(ground+.5)*observed.geometry.resolution_m
        ground+=np.array((observed.geometry.origin_x_m+pad*observed.geometry.resolution_m,observed.geometry.origin_y_m))
        ground=np.column_stack((ground,np.zeros(len(ground))))
        air=np.argwhere(relevant_unknown(observed.airspace.occupancy,excluded_air))[:,::-1]
        air=(air+.5)*observed.airspace.geometry.resolution_m+observed.airspace.geometry.origin_xyz_m
        points=np.concatenate((ground,air))
        return points if all_sides else points[points[:,0]>boundary]

    def _visible_count(self,observed,point,targets):
        if not len(targets):
            return 0
        space=observed.airspace
        origin=np.asarray(space.geometry.origin_xyz_m)
        pitch=space.geometry.resolution_m
        start=np.asarray(point)
        radius=smoke.SPEC["range_m"]
        delta=targets-start
        candidates=np.flatnonzero(np.einsum("ij,ij->i",delta,delta)<=radius**2)
        steps=math.ceil(2*radius/pitch)
        shape=np.asarray(space.occupancy.shape[::-1])
        endpoint=np.floor((targets-origin)/pitch).astype(int)
        for f in np.arange(1,steps)/steps:
            if not len(candidates):
                return 0
            cells=np.floor((start+f*delta[candidates]-origin)/pitch).astype(int)
            inside=np.all((cells>=0)&(cells<shape),axis=1)
            valid=np.zeros(len(candidates),dtype=bool)
            c=cells[inside]
            if len(c):
                valid[inside]=(space.occupancy[tuple(c.T[::-1])]==0)|np.all(c==endpoint[candidates[inside]],axis=1)
            candidates=candidates[valid]
        return len(candidates)

    def air_permissions(self,observed,revision,weights,current):
        diagnostic={"map_revision":revision.map_revision,"graph_revision":revision.number}
        self.last_recon_diagnostic=diagnostic
        airborne=current[4]==smoke.NodeMode.FLY
        self._finish_sortie(current)
        previously_active=self.recon_active
        # Prefer a fully authorized normal far-bank crossing whenever one is
        # now observable. During a sortie, this can replace the return leg only
        # if the new complete landing route passes the same checks.
        sealed=np.flatnonzero(np.all(observed.occupancy>0,axis=0))
        if not sealed.size:
            return frozenset()
        boundary=observed.geometry.origin_x_m+(sealed[-1]+1)*observed.geometry.resolution_m
        far_bank=(self.return_landing[0]>=boundary if airborne and previously_active and self.return_landing is not None
                  else current[0]>=boundary)
        if not (airborne and previously_active and far_bank):
            self.recon_active=False
            crossing=super().air_permissions(observed,revision,weights,current)
            if crossing:
                self.scout=None
                self.scout_via=None
                self.scout_forced=False
                self.return_landing=None
                return crossing
            self.recon_active=previously_active
        start=next((i for i,p in revision.states.items() if p==current),None)
        if start is None:
            return frozenset()
        ground=defaultdict(list)
        outbound=defaultdict(list)
        returning=defaultdict(list)
        landing_ids=set()
        for i,(a,b,motion) in revision.edges.items():
            kind=motion.movement.value
            if kind=="ROTATE" and not self.rotation:
                continue
            weight=weights[i][0]
            if kind in ("FORWARD","ROTATE"):
                ground[a].append(b)
            if kind!="LAND" and (not airborne or kind=="FLY"):
                outbound[a].append((b,i,weight))
            if kind=="FLY" or (kind=="LAND" and (motion.target[0]>=boundary)==far_bank):
                returning[b].append((a,i,weight))
                if kind=="LAND":
                    landing_ids.add(b)
        diagnostic["near_bank_landing_nodes"]=len(landing_ids)
        if not landing_ids:
            diagnostic["stop"]="no near-bank landing nodes"
            return frozenset()
        if not airborne and not previously_active:
            reachable={start};queue=deque([start])
            while queue:
                for nxt in ground[queue.popleft()]:
                    if nxt not in reachable:
                        reachable.add(nxt);queue.append(nxt)
            reachable_targets=reachable & super().targets(observed,revision,current)
            diagnostic["reachable_ground_targets"]=len(reachable_targets)
            if reachable_targets:
                diagnostic["stop"]="reachable ground targets remain"
                return frozenset()
        target_points=self._unknown_far_side(observed,boundary,all_sides=far_bank)
        diagnostic["far_unknown_points"]=len(target_points)
        excluded=set()
        evidence={};checked={}
        caps=smoke._stack_capabilities(revision,rotation_enabled=self.rotation,flight_authorized=True,
            can_stop=True,can_hover=True,provider_revision=1,robot_geometry=GEOMETRY)

        def safe(edge):
            if edge in checked:
                return checked[edge]
            a,b,motion=revision.edges[edge]
            poses=tuple(smoke.Pose(*p[:4],smoke._mode(p[4])) for p in (motion.source,motion.target))
            ticket=GlobalEdgeTicket("recon-permission",observed.frame_id,revision.number,revision.map_revision,
                1,edge,revision.number,a,b,Movement(motion.movement.value),*poses)
            key=(poses[0].mode,poses[1].mode)
            if key not in evidence:
                evidence[key]=smoke._map_evidence(self.map_adapter,observed,ticket,self.env,
                    revision.map_revision,localization_limit_m=self.location_limit)
            try:
                trajectory=trajectory_from_path(tuple(p.xyz() for p in poses),ticket,caps,{})
                result=smoke.trajectory_evidence_safe(trajectory,evidence[key],caps,{})
            except ValueError:
                result=False
            checked[edge]=result
            return result

        def pruned(adjacency):
            return {node:[arc for arc in arcs if arc[1] not in excluded] for node,arcs in adjacency.items()}

        # Each unsuccessful iteration removes at least one independently
        # rejected edge. A finite publication therefore guarantees termination.
        scores={}
        while True:
            forward_cost,forward_parent=shortest_paths(pruned(outbound),{start})
            return_cost,return_parent=shortest_paths(pruned(returning),landing_ids)
            eligible=[]
            diagnostic["roundtrip_air_nodes"]=sum(p[4]==smoke.NodeMode.FLY and node in forward_cost and node in return_cost for node,p in revision.states.items())
            active_goal=self.scout if self.scout is not None and (self.scout_forced or _position(self.scout) not in self.visited) else None
            for node,p in revision.states.items():
                if p[4]!=smoke.NodeMode.FLY or node not in forward_cost or node not in return_cost:
                    continue
                if previously_active:
                    if active_goal is not None and p==active_goal and self.scout_via is None:
                        eligible.append((0,forward_cost[node]+return_cost[node],node))
                    continue
                if _position(p) in self.visited:
                    continue
                if node not in scores:
                    scores[node]=self._visible_count(observed,p[:3],target_points)
                if scores[node]>0:
                    eligible.append((-scores[node],forward_cost[node]+return_cost[node],node))
            diagnostic["eligible_viewpoints"]=len(eligible)
            diagnostic["rejected_edges"]=len(excluded)
            via=None
            forced=False
            edge_candidates=[]
            if not eligible or (previously_active and self.scout_via is not None):
                for edge,(a,b,motion) in revision.edges.items():
                    if edge in excluded or motion.movement.value!="FLY" or a not in forward_cost or b not in return_cost:
                        continue
                    source,target=revision.states[a],revision.states[b]
                    if not previously_active and (source,target) in self.attempted_scout_edges:
                        continue
                    if previously_active:
                        if source!=self.scout_via or target!=active_goal:
                            continue
                        gain=1
                    else:
                        size=math.dist(source[:3],target[:3])
                        parts=math.ceil(size/(observed.geometry.resolution_m/2))
                        gain=0
                        for j in range(1,parts):
                            pt=tuple(x+(y-x)*j/parts for x,y in zip(source[:3],target[:3]))
                            gain=max(gain,self._visible_count(observed,pt,target_points))
                        if not gain:
                            continue
                    edge_candidates.append((-gain,forward_cost[a]+weights[edge][0]+return_cost[b],edge,a,b))
            if eligible:
                _,cost,scout_id=min(eligible)
                path,_=edge_chain(forward_parent,scout_id)
                path=path[::-1]
                back,landing_id=edge_chain(return_parent,scout_id)
                route=path+back
                desired=revision.states[scout_id]
                forced=previously_active and self.scout_forced
            elif edge_candidates:
                _,cost,edge,a,b=min(edge_candidates)
                path,_=edge_chain(forward_parent,a)
                back,landing_id=edge_chain(return_parent,b)
                route=path[::-1]+[edge]+back
                via=revision.states[a] if a!=start else None
                desired=revision.states[b]
                forced=True
            elif airborne and previously_active and start in return_cost:
                back,landing_id=edge_chain(return_parent,start)
                cost=return_cost[start];route=back;desired=None
            else:
                diagnostic["stop"]="no visible far-bank frontier with a return path"
                return frozenset()
            invalid={edge for edge in route if not safe(edge)}
            if invalid:
                excluded.update(invalid)
                continue
            if not route or not any(revision.edges[edge][2].movement.value=="LAND" for edge in route):
                return frozenset()
            diagnostic["stop"]="authorized"
            self.recon_active=True
            if not previously_active and forced and via is not None:
                self.attempted_scout_edges.add((via,desired))
            self.scout=desired
            self.scout_via=via
            self.scout_forced=forced
            self.return_landing=revision.states[landing_id]
            self.landing=self.return_landing
            self.air_edges={edge:revision.edges[edge] for edge in route if revision.edges[edge][2].movement.value in AIR_MOVES}
            if not previously_active:
                self.sortie_count+=1
            self.events.append({"map_revision":revision.map_revision,"graph_revision":revision.number,
                "policy":"crawl-infeasible observation sortie with certified return landing",
                "departure_bank":"far" if far_bank else "near",
                "unsupported_columns":sealed.tolist(),"route_v5":cost,"air_edges":list(self.air_edges),
                "scout":desired,"scout_via":via,"return_landing":self.return_landing,"rejected_edges":len(excluded)})
            return frozenset(self.air_edges)
