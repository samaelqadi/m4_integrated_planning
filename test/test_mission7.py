"""Small deterministic checks of the Mission 7 benchmark method."""

import hashlib
import json

from m4_planning_core.graph import MovementType, NodeMode
from m4_planning_core.heading_lattice import HeadingMotion
from m4_planning_core.multimodal_heading import motion
from scripts.benchmark_mission7 import PLAN, ROOT, route_modes, timed


def test_separate_lexicographic_route_objectives_and_virtual_aliases():
    a = (0., 0., 0., 0., NodeMode.WALK)
    b = (0., 0., 0., 1., NodeMode.WALK)
    c = (1., 0., 0., 0., NodeMode.WALK)
    lift = (0., 0., 1., 0., NodeMode.FLY)
    air_end = (1., 0., 1., 0., NodeMode.FLY)
    states = (a,b,c,lift,air_end)
    edges = (motion(a,b,HeadingMotion.ROTATE,1.), motion(b,c,HeadingMotion.FORWARD),
             motion(a,lift,MovementType.TAKEOFF), motion(lift,air_end,MovementType.FLY),
             motion(air_end,c,MovementType.LAND))
    paths = route_modes(states,edges,[(a,())],[(c,())],("distance","rotation"))
    assert paths["distance"]["distance_m"] == 1.
    assert paths["distance"]["actions"] == 2
    assert paths["distance"]["rotation_rad"] == 1.
    assert paths["rotation"]["distance_m"] == 3.
    assert paths["rotation"]["transitions"] == 2
    assert paths["rotation"]["ascent_m"] == paths["rotation"]["descent_m"] == 1.


def test_frozen_plan_and_budget_ledger(tmp_path):
    plan=json.loads(PLAN.read_text())
    assert set(plan["combinations"])==set("ABCDEFGHIJ")
    assert plan["planned"]["preflight_actual"]==26
    assert plan["frozen_ground"]["heading_uniform_radius"]["degree"]==16
    assert plan["frozen_flight"]["uniform_radius"]["attempt_cap"]==640
    for name,expected in plan["frozen_input_sha256"].items():
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==expected
    value, timing=timed(tmp_path,"A","fixture-test",lambda:42)
    assert value==42 and timing["operation"]==1
    assert json.loads((tmp_path/"operations.jsonl").read_text())=={
        "operation":1,"phase":"A","job":"fixture-test"}
