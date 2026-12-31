"""Adapter for the unchanged Integrated Planning Stack movement boundary."""
from __future__ import annotations

from dataclasses import dataclass, replace

from .algorithms import LocalPlanner
from .contracts import ExecutionResult, GlobalEdgeTicket, Mode, Movement, ObservationEvidence, Outcome, Pose


def _enum_text(value):
    return str(getattr(value,"value",value))


def _pose(value):
    x,y,z,yaw,mode=value
    mode_text=_enum_text(mode).upper()
    if mode_text in ("WALK","CRAWL"):
        parsed=Mode.WALK
    elif mode_text=="FLY":
        parsed=Mode.FLY
    else:
        raise ValueError(f"unsupported upstream node mode: {mode_text}")
    return Pose(float(x),float(y),float(z),float(yaw),parsed)


@dataclass(frozen=True,slots=True)
class StackHandoff:
    global_decision: dict
    command: dict
    route_references: tuple[dict,...]
    edge_reference: dict
    ticket: GlobalEdgeTicket
    original_motion: object
    local_decision: dict


@dataclass(frozen=True, slots=True)
class SettledExecution:
    status: str
    confirmed_node_id: int | None
    requires_reanchor: bool


def classify_execution_feedback(ticket: GlobalEdgeTicket, result: ExecutionResult,
                                confirmed_pose: Pose | None) -> SettledExecution:
    """Translate controller outcome and confirmed localization to the v2 state."""
    if confirmed_pose is None:
        return SettledExecution("CANCELLED" if result.outcome is Outcome.CANCELLED else "FAILED",
                                None, False)
    node = (ticket.source_node_id if confirmed_pose == ticket.source else
            ticket.target_node_id if confirmed_pose == ticket.target else None)
    if result.outcome is Outcome.SUCCEEDED and confirmed_pose == ticket.target:
        return SettledExecution("SUCCEEDED", ticket.target_node_id, False)
    if result.outcome is Outcome.CANCELLED:
        return SettledExecution("CANCELLED", node, node is None)
    if result.outcome is Outcome.REJECTED or (result.outcome is Outcome.UNKNOWN and node == ticket.source_node_id):
        return SettledExecution("FAILED", node, node is None)
    return SettledExecution("STOPPED_EARLY", node, node is None)


class StackLocalPlannerAdapter:
    """Pass one actual Stack-selected directed edge to the Local Planner.

    The adapter preserves the Stack command and first edge ticket verbatim.
    It never edits the Global Planner graph, route, destination or V5 weights.
    Callers report completion through :meth:`feedback`; modified local
    refusals are reported as ``DEFERRED`` at the unchanged confirmed source so
    the Global Planner can try another route and reconsider the edge after new
    evidence. Modified local trajectories that end before the selected target
    are reported as ``STOPPED_EARLY`` with a confirmed pose, then passed to
    ``Stack.observe(..., confirmed_pose=...)`` after mapping republishes.
    """
    def __init__(self,planner: LocalPlanner):
        self.planner=planner
        self.feedback_sequence=0

    def next(self,stack,evidence: ObservationEvidence | object,confirmed_pose: Pose,*,
             budget_exhausted: bool=False, observation_waypoint=None) -> StackHandoff | dict:
        global_decision=stack.next(budget_exhausted=budget_exhausted)
        if global_decision.get("status")!="MOVE":
            return global_decision
        command=global_decision["command"]
        refs=tuple(command["movements"])
        if not refs:
            raise ValueError("upstream Stack MOVE command has no movement references")
        ref=refs[0]
        motion=stack.resolve(stack.id,command["execution_id"],**ref)
        revision=stack.revision
        if ref["edge_id"] not in revision.edges:
            raise ValueError("Stack selected an edge missing from its active revision")
        source_node,target_node,_=revision.edges[ref["edge_id"]]
        upstream_movement=_enum_text(motion.movement).upper()
        try:
            movement=Movement(upstream_movement)
        except ValueError as exc:
            raise ValueError(f"unsupported upstream movement: {upstream_movement}") from exc
        ticket=GlobalEdgeTicket(stack.id,stack.frame,revision.number,revision.map_revision,
            command["execution_id"],ref["edge_id"],ref["edge_revision"],source_node,target_node,
            movement,_pose(motion.source),_pose(motion.target))
        if ticket.source!=confirmed_pose:
            raise ValueError("confirmed pose does not match the selected Stack edge source")
        if callable(evidence):
            evidence=evidence(ticket)
        if callable(observation_waypoint):
            observation_waypoint=observation_waypoint(ticket)
        local=(self.planner.plan(ticket,evidence,confirmed_pose) if observation_waypoint is None else
               self.planner.plan(ticket,evidence,confirmed_pose,observation_waypoint=observation_waypoint))
        return StackHandoff(global_decision,command,refs,ref,ticket,motion,local)

    def retry_after_observation(self, stack, handoff: StackHandoff, build_evidence,
                                confirmed_pose: Pose) -> StackHandoff:
        """Recheck a still-authorized ticket after observing from the same pose."""
        ticket = handoff.ticket
        if (handoff.local_decision.get("kind") != "WAIT_FOR_EVIDENCE" or
                ticket.source != confirmed_pose or ticket.graph_revision != stack.revision.number or
                ticket.map_revision != stack.revision.map_revision):
            raise ValueError("observation retry needs the same active ticket and confirmed pose")
        stack.resolve(ticket.graph_id, ticket.execution_id, **handoff.edge_reference)
        decision = self.planner.plan(ticket, build_evidence(ticket), confirmed_pose)
        return replace(handoff, local_decision=decision)

    def feedback(self,stack,handoff: StackHandoff,*,status: str,
                 confirmed_node_id: int | None, timestamp_ns: int) -> bool:
        if status not in ("IN_PROGRESS","SUCCEEDED","FAILED","STOPPED_EARLY",
                          "CANCELLED","DEFERRED"):
            raise ValueError("unsupported Stack feedback status")
        ticket = handoff.ticket
        if ticket.graph_id != stack.id:
            return False
        self.feedback_sequence+=1
        return stack.feedback(ticket.graph_id,ticket.graph_revision,
            self.feedback_sequence,timestamp_ns,confirmed_node_id,
            ticket.execution_id,ticket.edge_id,ticket.edge_revision,status)

    def refresh_local_exclusions(self,stack) -> bool:
        """Clear deferred Global Planner edges after accepting a new map.

        Graph Generation may keep the same graph revision after sensor evidence
        changes. In that case Stack.observe does not install a new graph and
        cannot clear temporary local exclusions on its own.
        """
        has_exclusions=getattr(stack,"has_local_exclusions",None)
        refresh=getattr(stack,"refresh_local_exclusions",None)
        if not callable(has_exclusions) or not callable(refresh):
            raise TypeError("Integrated Stack must expose local exclusion refresh")
        had_exclusions=bool(has_exclusions())
        refresh()
        return had_exclusions
