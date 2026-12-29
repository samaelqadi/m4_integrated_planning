# M4 flight policy for Local Planner validation

M4 is primarily ground based. Flight is permitted only under these two cases:

1. **Crawling is infeasible.** The supplied environment evidence and capabilities establish that no feasible crawling route exists for the selected task because of an obstacle, gap, staircase, elevation change, or another ground constraint.
2. **Flight is cheaper.** Crawling is feasible, but an authorized flight route has lower total Cost Function V5 cost than the feasible crawling alternative. The flight total includes takeoff, every flight segment, and landing.

Flight is never permitted without upstream authorization, even if crawling is infeasible or flight is cheaper. Unknown space, missing capability data, missing directed transitions, or stale authorization do not establish permission.

## Component boundary

The Local Planner does not authorize flight, select exploration destinations, or choose between global crawl and flight routes. The Global Planner and upstream authorization path select and authorize the first movement reference. The Local Planner receives that directed ticket, current evidence, confirmed pose, capability snapshot, and authorization from Motion Control. It may maneuver around local obstacles while preserving the selected movement mode and ticket identity. It may not turn a WALK ticket into FLY or invent takeoff/landing permission.

The flight-cheaper condition uses the unchanged Cost Function V5 equations and weights. Route comparison includes the complete directed transition chain: `TAKEOFF` + `FLY` segments + `LAND`. Local Planner quotes price its own candidate trajectories through V5 but cannot replace the Global Planner route decision.

## Required test cases

Standalone and integrated studies must each include:

| Case | Crawl route | Flight route | Authorization | Expected decision |
|---|---|---|---|---|
| Crawl infeasible | Independently verified infeasible | Available, including directed transitions | Present | Upstream may select flight even when its V5 total is higher; Local Planner follows only the authorized first ticket |
| Flight cheaper | Independently verified feasible | Available and lower total V5 cost, including takeoff and landing | Present | Actual route selector chooses flight; Local Planner follows the authorized first ticket |
| Ground preferred negative control | Feasible and lower total V5 cost | Available | Present | Global route remains crawling |
| No authorization negative control | Any | Cheaper or needed | Absent/revoked | No flight execution or Local Planner authorization |
| Transition invalid negative control | Any | Missing or wrong-way takeoff/landing edge | Present for another transition | No inferred reverse transition and no flight handoff |

Standalone tests may use an independent route-policy fixture to compare exact V5 quotes, but must label the external route selector as a simulation fixture. Integrated tests must use actual Graph Generation, Cost Function V5, Weighted Graph, and Global Planner; a fabricated weighted graph is not a substitute. In both workstreams, hidden truth remains restricted to feasibility and swept-volume oracles.

Rotation stays optional. No sensor, terrain, clearance, or flight capability may be assumed unless the responsible simulated provider supplies it.
