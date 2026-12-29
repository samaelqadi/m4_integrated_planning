# M4 Local Planner project scope

M4 is an autonomous indoor rescue robot that crawls and flies while exploring
unknown spaces without a prior map or a predefined destination. Exploration
continues until the responsible Global Planner finds no reachable and
observable unexplored space.

## Local Planner responsibilities

- Maneuver around static and dynamic obstacles.
- Generate local trajectories toward the destination selected by the Global
  Planner.
- Proactively adjust trajectories when observed obstacle evidence changes.
- Try bounded alternatives after Motion Control rejection or execution failure.
- Request event-driven global replanning when authorized local alternatives
  are exhausted.

The Local Planner does not implement Mapping/Perception, Localization, Graph
Generation, Weighted Graph maintenance, V5 pricing, global exploration or
destination selection, robot dynamics, motor control, or physical execution.
It consumes information and constraints from the responsible components.

## Environment and capability scope

Test indoor rooms, corridors, clutter, narrow passages, moving obstacles,
uneven terrain, stairs, gaps, barriers, and multiple elevations. Support
crawling, explicitly authorized flight, and directed takeoff/landing edges.
Do not assume hardware, sensor specifications, GPS, battery limits, or movement
capabilities. Rotation remains optional.

## Strict two-case flight policy

Flight is permitted only:

1. When crawling is infeasible.
2. When crawling is feasible but an authorized flight route has lower total V5
   cost than the crawling alternative, including takeoff and landing.

The Global Planner/authorization path owns route choice and authorization. The
Local Planner may only execute or locally maneuver within the authorized first
movement ticket; it cannot authorize flight or convert a WALK ticket into FLY.
Both positive cases and negative controls are required in standalone and
integrated validation. See `FLIGHT_POLICY.md`.

## Validation boundaries

Use simulated providers for unfinished interfaces and independent hidden-truth
oracles for feasibility, swept-volume safety, and completion. Keep standalone
ticket performance separate from full integrated exploration results. Do not
introduce outdoor navigation or hardware-control responsibilities, and do not
claim physical safety or robot readiness from software simulation.
