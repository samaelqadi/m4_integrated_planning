"""Interchangeable simulated Motion Control and integrated V5 quote providers."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math

from .contracts import (Authorization, Capabilities, ExecutionResult, GlobalEdgeTicket,
                        Mode, Movement, ObservationEvidence, Outcome, Pose, SafetyBinding,
                        Trajectory)
from .geometry import (dilated_unknown_region, distance, envelope_evidence_safe, pose_digest, segment_evidence_safe,
                       segment_box_distance_sq, segment_covered, trajectory_digest, fixed_heading_crawl_safe)


@dataclass(frozen=True, slots=True)
class FaultPlan:
    """Count-indexed simulator faults for execution, reconciliation and feedback."""
    execute_outcomes: tuple[tuple[int, Outcome], ...] = ()
    unavailable_reconcile_calls: frozenset[int] = frozenset()
    stale_feedback_calls: frozenset[int] = frozenset()
    duplicate_feedback_calls: frozenset[int] = frozenset()
    capability_change_attempts: frozenset[int] = frozenset()
    stale_evidence_decisions: frozenset[int] = frozenset()


class SimMotionControl:
    """A replaceable provider fixture. It models a contract, not a robot."""
    def __init__(self, capabilities: Capabilities, faults: FaultPlan = FaultPlan(), *, support_validator=None):
        self._capabilities = capabilities
        self.faults = faults
        self.support_validator = support_validator
        self.counters = {"capability_queries":0,"authorization_queries":0,
                         "execution_calls":0,"reconciliation_calls":0,
                         "provider_rejections":0,"partials":0,"unknown_outcomes":0,
                         "cancellations":0,"outages":0,"stale_feedback":0,
                         "duplicate_feedback":0,"accepted_feedback":0}
        self._sequence = 0
        self._actual: dict[int, Pose | None] = {}
        self._tokens: dict[str, tuple[SafetyBinding, int]] = {}
        self._feedback_ids: set[int] = set()
        self._feedback_calls=0

    def capabilities(self, ticket: GlobalEdgeTicket) -> Capabilities:
        self.counters["capability_queries"] += 1
        return self._capabilities

    def replace_capabilities(self, capabilities: Capabilities) -> None:
        if capabilities.provider_revision <= self._capabilities.provider_revision:
            raise ValueError("capability revision must increase")
        self._capabilities = capabilities

    def authorize_hold(self, ticket, evidence, confirmed_pose, duration_s):
        """Simulation permission for an observation interval at an unchanged pose."""
        self.counters["hold_authorization_queries"] = self.counters.get("hold_authorization_queries", 0) + 1
        caps = self._capabilities
        if (not caps.can_stop or (confirmed_pose.mode is Mode.FLY and not caps.can_hover)
                or confirmed_pose != ticket.source or evidence.stale
                or evidence.graph_id != ticket.graph_id or evidence.frame_id != ticket.frame_id
                or evidence.map_revision != ticket.map_revision or duration_s <= 0):
            return False
        return segment_evidence_safe(confirmed_pose, confirmed_pose, duration_s, evidence,
                                     caps, self.counters, start_s=evidence.sensor_tick)

    def _envelope_segment_safe(self, a, b, movement, duration, evidence, capabilities, tick):
        envelope = capabilities.robot_geometry.for_segment(a.mode, b.mode, movement)
        if envelope is None:
            return False, "directed movement lacks a compatible body envelope"
        modes = {a.mode, b.mode}
        speeds = [capabilities.speed(mode) for mode in modes]
        accelerations = [capabilities.acceleration(mode) for mode in modes]
        yaw_rates = [capabilities.yaw_rate(mode) for mode in modes]
        if any(limit is None or limit <= 0 for limit in (*speeds, *accelerations, *yaw_rates)):
            return False, "movement kinematics unavailable"
        length = distance(a.xyz(), b.xyz())
        if movement is Movement.ROTATE and (not capabilities.can_rotate or length > 1e-9):
            return False, "rotation capability unavailable or translated"
        if duration + 1e-9 < max(length / min(speeds), 2 * math.sqrt(length / min(accelerations))):
            return False, "translation speed exceeds provider bound"
        turn = abs(math.remainder(b.yaw_rad - a.yaw_rad, math.tau))
        if turn > 1e-8 and turn / duration > min(yaw_rates) + 1e-9:
            return False, "moving yaw rate exceeds provider bound"
        if a.mode is Mode.WALK and movement is Movement.FORWARD:
            slope = math.atan2(abs(b.z_m - a.z_m), math.hypot(b.x_m - a.x_m, b.y_m - a.y_m))
            limit = capabilities.slope_limit(Mode.WALK)
            if limit is None or slope > limit + 1e-9:
                return False, "terrain slope exceeds provider bound"
        if not envelope_evidence_safe(a, b, envelope, duration, evidence, self.counters, start_s=tick):
            return False, "swept body envelope lacks clear evidence"
        return True, "accepted"

    def _provider_swept_safe(self, trajectory, evidence, capabilities):
        """Provider-side kinematic authorization and swept evidence validation."""
        if (evidence.stale or evidence.graph_id != trajectory.parent_ticket.graph_id
                or evidence.frame_id != trajectory.parent_ticket.frame_id):
            return False, "stale or foreign evidence"
        if evidence.map_revision != trajectory.parent_ticket.map_revision:
            return False, "map revision mismatch"
        t = float(evidence.sensor_tick)
        for i, (a,b,duration,movement) in enumerate(zip(
                trajectory.poses,trajectory.poses[1:],trajectory.durations_s,trajectory.movements)):
            if movement not in capabilities.movement_types:
                return False, "movement not supplied by provider capabilities"
            if a.mode not in capabilities.modes or b.mode not in capabilities.modes:
                return False, "mode not supplied by provider capabilities"
            if (movement is Movement.FORWARD and a.mode is Mode.WALK and not capabilities.can_rotate
                    and not fixed_heading_crawl_safe(a,b)):
                return False, "rotation-disabled crawl requires a fixed forward heading"
            if movement in (Movement.TAKEOFF,Movement.LAND):
                ticket=trajectory.parent_ticket
                if (movement != ticket.movement or i != 0 or
                        ticket.edge_id not in capabilities.authorized_transition_edge_ids):
                    return False, "directed transition edge is not authorized"
            if capabilities.robot_geometry is not None:
                ok, reason = self._envelope_segment_safe(a, b, movement, duration, evidence, capabilities, t)
                if not ok:
                    return False, reason
                t += duration
                continue
            mode=a.mode if a.mode==b.mode else Mode.WALK
            radii=[capabilities.radius(mode)]
            if a.mode != b.mode:
                radii=[capabilities.radius(a.mode),capabilities.radius(b.mode)]
            if any(r is None for r in radii):
                return False, "mode clearance capability unavailable"
            footprint=max(radii)
            modes=(a.mode,) if a.mode==b.mode else (a.mode,b.mode)
            speeds=tuple(capabilities.speed(m) for m in modes)
            accelerations=tuple(capabilities.acceleration(m) for m in modes)
            yaw_rates=tuple(capabilities.yaw_rate(m) for m in modes)
            if any(v is None or v<=0 for v in (*speeds,*accelerations,*yaw_rates)):
                return False, "movement kinematics unavailable"
            speed=min(speeds); acceleration=min(accelerations); omega=min(yaw_rates)
            localization_margin=max(evidence.localization_sigma_m)
            sensor_margin=footprint+localization_margin
            observed_margin=sensor_margin+evidence.obstacle_uncertainty_m
            if evidence.sensor_origin is not None and evidence.sensor_range_m is not None:
                length=distance(a.xyz(),b.xyz())
                checks=max(1,math.ceil(length/max(.05,evidence.sensor_range_m/40)))
                for j in range(checks+1):
                    point=tuple(a.xyz()[k]+(b.xyz()[k]-a.xyz()[k])*j/checks for k in range(3))
                    dx,dy=point[0]-evidence.sensor_origin[0],point[1]-evidence.sensor_origin[1]
                    sensor_distance=distance(point,evidence.sensor_origin)
                    if sensor_distance<=sensor_margin:
                        continue
                    bearing=math.atan2(dy,dx)
                    angular_margin=(math.asin(min(1.0,sensor_margin/sensor_distance))
                                    if sensor_distance>sensor_margin else 0.0)
                    if (sensor_distance>evidence.sensor_range_m-sensor_margin or
                            abs(math.remainder(bearing-evidence.sensor_yaw_rad,math.tau))+angular_margin>
                            evidence.sensor_fov_rad/2):
                        return False,"trajectory leaves observed sensor geometry"
            if movement is Movement.ROTATE:
                if not capabilities.can_rotate or distance(a.xyz(),b.xyz()) > 1e-9:
                    return False, "rotation capability unavailable or translated"
                angular=abs(math.remainder(b.yaw_rad-a.yaw_rad,math.tau))
                if omega <= 0 or angular/duration > omega+1e-9:
                    return False, "rotation rate exceeds provider bound"
                inset=tuple(footprint+v for v in evidence.localization_sigma_m)
                coverage_inset=((0.0,0.0,0.0)
                    if evidence.sensor_origin is not None and evidence.sensor_range_m is not None
                    else inset)
                if not any(all(lo+m <= x <= hi-m for x,lo,hi,m in zip(a.xyz(),r.low,r.high,coverage_inset))
                           for r in evidence.known_free_regions):
                    return False, "rotation footprint outside known free evidence"
                for obstacle in evidence.observed_obstacles:
                    if segment_box_distance_sq(a.xyz(),b.xyz(),obstacle) <= observed_margin*observed_margin:
                        return False, "rotation footprint intersects blocked evidence"
                for obstacle in evidence.unknown_regions:
                    checked=dilated_unknown_region(obstacle,evidence,t+duration,self.counters)
                    if segment_box_distance_sq(a.xyz(),b.xyz(),checked) <= sensor_margin*sensor_margin:
                        return False, "rotation footprint intersects blocked evidence"
            else:
                length=distance(a.xyz(),b.xyz())
                minimum=max(length/speed,2.0*math.sqrt(length/acceleration)) if length else 0.0
                if duration+1e-9 < minimum:
                    return False, "translation speed exceeds provider bound"
                if a.mode is Mode.WALK and movement is Movement.FORWARD:
                    slope_limit=capabilities.slope_limit(Mode.WALK)
                    horizontal=math.hypot(b.x_m-a.x_m,b.y_m-a.y_m)
                    slope=math.atan2(abs(b.z_m-a.z_m),horizontal)
                    if slope_limit is None or slope > slope_limit+1e-9:
                        return False, "terrain slope exceeds provider bound"
                inset=tuple(footprint+v for v in evidence.localization_sigma_m)
                coverage_inset=((0.0,0.0,0.0)
                    if evidence.sensor_origin is not None and evidence.sensor_range_m is not None
                    else inset)
                if not segment_covered(a.xyz(),b.xyz(),evidence.known_free_regions,coverage_inset):
                    return False, "segment endpoint outside known free evidence"
                yaw_delta=abs(math.remainder(b.yaw_rad-a.yaw_rad,math.tau))
                if yaw_delta > 1e-8 and (omega <= 0 or yaw_delta/duration > omega+1e-9):
                    return False, "moving yaw rate exceeds provider bound"
                # Check all observed obstacle AABBs with the independent segment-box kernel.
                for obstacle in evidence.observed_obstacles:
                    if segment_box_distance_sq(a.xyz(),b.xyz(),obstacle) <= observed_margin*observed_margin:
                        return False, "swept volume intersects observed obstacle"
                for obstacle in evidence.unknown_regions:
                    checked=dilated_unknown_region(obstacle,evidence,t+duration,self.counters)
                    if segment_box_distance_sq(a.xyz(),b.xyz(),checked) <= sensor_margin*sensor_margin:
                        return False, "swept volume intersects observed obstacle"
                for track in evidence.dynamic_tracks:
                    if t < track.observed_at_tick or t+duration > track.valid_through_tick:
                        return False, "dynamic evidence expires during trajectory"
                    p0=tuple(track.position[j]+track.velocity_mps[j]*(t-track.observed_at_tick)
                             for j in range(3))
                    p1=tuple(track.position[j]+track.velocity_mps[j]*(t+duration-track.observed_at_tick)
                             for j in range(3))
                    elapsed=max(0.0,t+duration-track.observed_at_tick)
                    uncertainty=(track.uncertainty_m+track.velocity_uncertainty_mps*elapsed+
                                 .5*track.acceleration_uncertainty_mps2*elapsed*elapsed)
                    r=sensor_margin+track.radius_m+uncertainty
                    rel0=tuple(a.xyz()[j]-p0[j] for j in range(3))
                    reld=tuple((b.xyz()[j]-a.xyz()[j])-(p1[j]-p0[j]) for j in range(3))
                    den=sum(x*x for x in reld)
                    f=0.0 if den==0 else min(1.0,max(0.0,-sum(x*y for x,y in zip(rel0,reld))/den))
                    if sum((x+f*y)**2 for x,y in zip(rel0,reld)) <= r*r:
                        return False, "predicted dynamic collision"
            t += duration
        return True, "accepted"

    def authorize(self, ticket, trajectory, evidence, confirmed_pose):
        self.counters["authorization_queries"] += 1
        binding=SafetyBinding(trajectory_digest(trajectory),pose_digest(confirmed_pose),
                              ticket.graph_revision,ticket.map_revision,evidence.obstacle_revision,
                              evidence.localization_revision,self._capabilities.provider_revision)
        if (trajectory.parent_ticket != ticket or trajectory.poses[0] != confirmed_pose or
                trajectory.poses[-1].mode != ticket.target.mode):
            self.counters["provider_rejections"] += 1
            return Authorization(False,None,binding,"ticket or pose binding mismatch")
        is_direct = (trajectory.segment_count == 1 and trajectory.poses[0] == ticket.source and
                     trajectory.poses[-1] == ticket.target and
                     trajectory.movements == (ticket.movement,))
        if not is_direct and not self._capabilities.modified_trajectory_authorized:
            self.counters["provider_rejections"] += 1
            return Authorization(False,None,binding,"modified trajectory authorization absent")
        ok,reason=self._provider_swept_safe(trajectory,evidence,self._capabilities)
        if not ok:
            self.counters["provider_rejections"] += 1
            return Authorization(False,None,binding,reason)
        if self.support_validator is not None:
            self.counters["support_validation_calls"] = self.counters.get("support_validation_calls",0)+1
            if not self.support_validator(trajectory):
                self.counters["provider_rejections"] += 1
                return Authorization(False,None,binding,"movement support provider rejected trajectory")
        token=hashlib.sha256((binding.trajectory_digest+binding.pose_digest+
                              str(binding.capability_revision)).encode()).hexdigest()
        self._tokens[token]=(binding,ticket.execution_id)
        return Authorization(True,token,binding,reason)

    @staticmethod
    def _at_progress(trajectory: Trajectory, progress: float):
        if progress <= 0:
            return trajectory.poses[0],(trajectory.poses[0],)
        lengths=trajectory.durations_s
        total=sum(lengths); left=progress*total
        executed=[trajectory.poses[0]]
        for a,b,d in zip(trajectory.poses,trajectory.poses[1:],lengths):
            if left >= d:
                executed.append(b); left-=d
                continue
            f=left/d
            yaw=math.remainder(a.yaw_rad+math.remainder(b.yaw_rad-a.yaw_rad,math.tau)*f,math.tau)
            if yaw==math.pi:
                yaw=-math.pi
            pose=Pose(a.x_m+(b.x_m-a.x_m)*f,a.y_m+(b.y_m-a.y_m)*f,
                      a.z_m+(b.z_m-a.z_m)*f,
                      yaw,
                      a.mode if f < 1 else b.mode)
            if distance(executed[-1].xyz(),pose.xyz())>1e-9 or abs(pose.yaw_rad-executed[-1].yaw_rad)>1e-9:
                executed.append(pose)
            return pose,tuple(executed)
        return trajectory.poses[-1],tuple(trajectory.poses)

    @staticmethod
    def _progress_in_transition(trajectory: Trajectory, progress: float) -> bool:
        remaining=max(0.0,min(1.0,progress))*sum(trajectory.durations_s)
        for a,b,duration,movement in zip(trajectory.poses,trajectory.poses[1:],
                                         trajectory.durations_s,trajectory.movements):
            if remaining < duration-1e-12:
                return a.mode is not b.mode or movement in (Movement.TAKEOFF,Movement.LAND)
            remaining-=duration
        return False

    def _interrupted_result(self, attempt_id, trajectory, progress, outcome, call, message):
        pose,executed=self._at_progress(trajectory,progress)
        in_transition=self._progress_in_transition(trajectory,progress)
        can_confirm=(self._capabilities.can_stop and
                     (self._capabilities.can_hover if in_transition or pose.mode is Mode.FLY
                      else True))
        if in_transition and self._capabilities.can_hover:
            # The fixture confirms a stopped airborne state only when its
            # capability snapshot explicitly grants hover.
            pose=Pose(pose.x_m,pose.y_m,pose.z_m,pose.yaw_rad,Mode.FLY)
            executed=tuple((*executed[:-1],pose)) if len(executed)>1 else executed
        if not can_confirm:
            self._actual[attempt_id]=None
            self.counters["unknown_outcomes"]+=1
            return ExecutionResult(attempt_id,Outcome.UNKNOWN,None,executed,progress,call,
                                   message+"; no safe confirmed stop capability")
        self._actual[attempt_id]=pose
        return ExecutionResult(attempt_id,outcome,pose,executed,progress,call,message)

    def execute(self, attempt_id, authorization, trajectory):
        self.counters["execution_calls"] += 1
        call=self.counters["execution_calls"]
        token=authorization.token
        stored=self._tokens.get(token) if token else None
        if (not authorization.accepted or stored is None or stored[0] != authorization.binding or
                stored[0].trajectory_digest != trajectory_digest(trajectory) or
                stored[0].capability_revision != self._capabilities.provider_revision):
            self.counters["provider_rejections"] += 1
            return ExecutionResult(attempt_id,Outcome.REJECTED,None,(),0.0,call,"authorization expired or changed")
        self._sequence += 1
        self._tokens.pop(token,None)
        outcome=dict(self.faults.execute_outcomes).get(attempt_id,Outcome.SUCCEEDED)
        if outcome is Outcome.PROVIDER_OUTAGE:
            self.counters["outages"] += 1
            self._actual[attempt_id]=None
            return ExecutionResult(attempt_id,outcome,None,(),None,call,"simulated executor outage")
        if outcome is Outcome.REJECTED:
            self.counters["provider_rejections"] += 1
            self._actual[attempt_id]=trajectory.poses[0]
            return ExecutionResult(attempt_id,outcome,trajectory.poses[0],(trajectory.poses[0],),0.0,call,"scheduled rejection")
        if outcome is Outcome.UNKNOWN:
            self.counters["unknown_outcomes"] += 1
            pose,executed=self._at_progress(trajectory,.5)
            in_transition=self._progress_in_transition(trajectory,.5)
            can_confirm=(self._capabilities.can_stop and
                         (self._capabilities.can_hover if in_transition or pose.mode is Mode.FLY
                          else True))
            if in_transition and self._capabilities.can_hover:
                pose=Pose(pose.x_m,pose.y_m,pose.z_m,pose.yaw_rad,Mode.FLY)
                executed=tuple((*executed[:-1],pose)) if len(executed)>1 else executed
            self._actual[attempt_id]=pose if can_confirm else None
            return ExecutionResult(attempt_id,outcome,None,executed,.5,call,"scheduled ambiguous completion")
        if outcome is Outcome.PARTIAL:
            self.counters["partials"] += 1
            return self._interrupted_result(attempt_id,trajectory,.45,outcome,call,
                                            "scheduled partial execution")
        if outcome is Outcome.CANCELLED:
            self.counters["cancellations"] += 1
            return self._interrupted_result(attempt_id,trajectory,.20,outcome,call,
                                            "scheduled cancellation")
        self._actual[attempt_id]=trajectory.poses[-1]
        return ExecutionResult(attempt_id,Outcome.SUCCEEDED,trajectory.poses[-1],trajectory.poses,1.0,call)

    def reconcile(self, attempt_id):
        self.counters["reconciliation_calls"] += 1
        call=self.counters["reconciliation_calls"]
        if call in self.faults.unavailable_reconcile_calls:
            self.counters["outages"] += 1
            return None
        return self._actual.get(attempt_id)

    def accept_feedback(self, result: ExecutionResult) -> bool:
        self._feedback_calls+=1
        call=self._feedback_calls
        if call in self.faults.stale_feedback_calls:
            self.counters["stale_feedback"] += 1
            return False
        if call in self.faults.duplicate_feedback_calls:
            self.counters["duplicate_feedback"] += 1
            return False
        if result.feedback_sequence in self._feedback_ids:
            self.counters["duplicate_feedback"] += 1
            return False
        self._feedback_ids.add(result.feedback_sequence)
        self.counters["accepted_feedback"] += 1
        return True


class IntegratedV5QuoteAdapter:
    """Prices candidate trajectories through the upstream V5 CostFunction.

    Import is deliberately lazy so the Local Planner stays standalone. Add the
    unchanged integrated source root to PYTHONPATH when using this adapter.
    """
    def __init__(self, *, rotation_cost_per_rad: float, graph_prefix="m4-local-quote"):
        from integration.m4_costfunction import CostFunction, PythonKernel
        self._CostFunction=CostFunction
        self._PythonKernel=PythonKernel
        self.rotation_cost_per_rad=rotation_cost_per_rad
        self.graph_prefix=graph_prefix
        self.sequence=0
        self.counters={"quote_calls":0,"priced_segments":0,"cache_hits":0,
                       "unpriceable_segments":0,"v5_weight_summations":0}
        # Validate the configured rotation scale against V5 itself.
        if not math.isfinite(rotation_cost_per_rad) or rotation_cost_per_rad <= 0:
            raise ValueError("V5 rotation coefficient must be positive and finite")

    def quote(self, trajectory: Trajectory) -> float:
        return math.fsum(self.quote_segments(trajectory))

    def quote_segments(self, trajectory: Trajectory) -> tuple[float, ...]:
        """Return original V5 publication weights in the trajectory's edge order."""
        cf=self._CostFunction(kernel=self._PythonKernel(),
                              rotation_cost_per_rad=self.rotation_cost_per_rad)
        graph_id=f"{self.graph_prefix}-{self.sequence}"
        self.sequence += 1
        cf.select_graph(graph_id)
        nodes=[]; edges=[]
        for i,pose in enumerate(trajectory.poses):
            nodes.append({"node_id":i,"x_m":pose.x_m,"y_m":pose.y_m,"z_m":pose.z_m,
                          "yaw_rad":pose.yaw_rad,"mode":"CRAWL" if pose.mode is Mode.WALK else "FLY"})
        for i,(a,b,duration,movement) in enumerate(zip(
                trajectory.poses,trajectory.poses[1:],trajectory.durations_s,trajectory.movements)):
            dx,dy,dz=b.x_m-a.x_m,b.y_m-a.y_m,b.z_m-a.z_m
            horizontal=math.hypot(dx,dy); length=math.sqrt(horizontal*horizontal+dz*dz)
            change=max(dz,0.0); descent=max(-dz,0.0)
            kind={Movement.FORWARD:"CRAWL_FORWARD",Movement.FLY:"FLY",
                  Movement.TAKEOFF:"TAKEOFF",Movement.LAND:"LAND",Movement.ROTATE:"ROTATE"}[movement]
            features={"path_length_m":length,"horizontal_length_m":horizontal,
                      "ascent_m":change,"descent_m":descent}
            if movement is Movement.ROTATE:
                features["total_abs_yaw_change_rad"]=abs(math.remainder(b.yaw_rad-a.yaw_rad,math.tau))
            if movement in (Movement.FLY,Movement.TAKEOFF,Movement.LAND):
                features["geometry"]=[[a.x_m,a.y_m,a.z_m,a.yaw_rad],[b.x_m,b.y_m,b.z_m,b.yaw_rad]]
            edges.append({"edge_id":i,"source_id":i,"target_id":i+1,
                          "movement_type":kind,"features":features,"validated_at_ns":0})
        result=cf.process({"metadata":{"graph_id":graph_id,"schema_version":"1.0",
                            "graph_version":1,"coordinate_frame":trajectory.parent_ticket.frame_id,
                            "timestamp_ns":0},"nodes":nodes,"edges":edges})
        self.counters["quote_calls"] += 1
        self.counters["priced_segments"] += len(edges)
        self.counters["cache_hits"] += result.get("cache_hits",0)
        self.counters["unpriceable_segments"] += result.get("unpriceable",0)
        if result.get("status") != "APPLY" or result.get("unpriceable"):
            raise ValueError(f"V5 quote rejected candidate: {result.get('reason','unpriceable')}")
        weights={item["edge_id"]:item["weight"] for item in result["weights"]
                 if item["operation"] == "PUBLISH"}
        if set(weights) != set(range(trajectory.segment_count)):
            raise ValueError("V5 quote omitted a trajectory segment")
        self.counters["v5_weight_summations"] += len(weights)
        return tuple(weights[i] for i in range(trajectory.segment_count))

