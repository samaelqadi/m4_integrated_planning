# Profile I integration recovery and fixed-heading qualification

## Scope

This development-only follow-up uses the actual final-graph source at
`b3bbca0a60b63ae4ad99be7549bc63ef89587c34`, Profile I and the unchanged V5/native
weighted routing stack. The planner still receives directed movement tickets.
The supplied drawing dimensions are 468 x 390 x 334 mm for rolling and
468 x 537 x 282 mm for flight. The simulation uses rolling support-plane and
flight midpoint references, with explicit synthetic transition envelopes.
Complete transformation clearance and Motion Controller approval remain external.

The user confirmed that disabled rotation means straight crawling without steering.
The Local Planner and simulated controller now independently reject a heading change
or sideways/backward displacement during that configuration. Direct safe prefixes,
waiting and Global Planner fallback remain available. The search skips spatial
maneuvers that cannot satisfy the supplied capability. The stored locked data,
Graph Generation source, Profile I settings and V5 coefficients are unchanged.

## Integrated mission evidence

All listed missions used incremental observations, no mission decision cap, the
actual Profile I graph, V5 routing, and an independent swept-volume oracle.
The development fixture allows ground exploration and supplies aerial permissions
only for a demonstrated unsupported crossing with a complete validated landing
route. It remains a synthetic upstream provider.

| Case | Dispatches/moves | Relevant observed cells | Outcome | Unsafe approvals / collisions / unverified |
| --- | ---: | ---: | --- | --- |
| Fixed-heading mixed clutter, equivalent raster refinement | 76 | 602/2227 | NO_REACHABLE_TARGET | 0/0/0 |
| Bottleneck maze, original-resolution edge observation and alternate graph recovery | 386 | 1774/2075 | NO_REACHABLE_TARGET | 0/0/0 |
| Bottleneck maze, equivalent raster refinement | 366 | 1770/2075 | NO_REACHABLE_TARGET | 0/0/0 |
| Obstructed flight crossing, revised authorization retry | 609 | 10559/10559 | COMPLETE | 0/0/0 |

The first relevant-coverage crossing reached the far bank but observed 10558/10559
cells. A terminal diagnostic found potential views of the missing cell above the
beam. The subsequent fix tracks attempted directed scout edges, allows a fresh
authorization review after a genuinely new viewpoint, and excludes certified
irrelevant cells and synthetic origin padding from scout targets. The next full
incremental run completed with 609 movements, including four takeoffs, 19 flight
segments and four landings. Mission V5 was 230.561606 versus 269.541717 in the
prior unresolved test. Six ground support cells beneath fully certified solid air
columns were independently excluded. Raw coverage was 10559/10565; relevant
coverage was 10559/10559 and `mission_completion_verified` was true. There were
zero unsafe approvals, collisions or unverified executions. This validates the
simulated crossing and its return-landings; physical transformation evidence is
still an external input.

The fixed-heading audit used the supplied rolling rectangle and ignored dynamic
obstacles and localization uncertainty to overestimate reachable observations.
Of 1625 unobserved cells, 1605 cannot be seen from any pose on the entire possible
straight forward ray in this sensor model. The remaining 20 potential views include
range-boundary views and poses before or beyond the confirmed last pose. The
unmodified provider supplied no authorized forward continuation. Turning is
unavailable and the fixture supplies no flight authorization. Full building
coverage is consequently impossible under these capabilities. The more conservative
supplied graph limits and uncertainty also constrain the remaining ray.

For the maze, an independent 0.0625 m support and swept-motion lattice found only
2 of 301 missing free cells observable from reachable sampled centres. Sampling
is not a continuous reachability proof. The Global Planner helper now looks for
interior viewpoints along existing directed graph edges and prices them using V5.
The native Global Planner remains responsible for choosing a route. Reconstructing
an alternate roadmap is an explicit simulation recovery, not a source change to
Graph Generation. Equivalent raster refinement does not reveal any additional
map area: each known or unknown cell is replicated into smaller equal children.
The refinement sensitivity did not outperform the original-resolution recovery.
A fine terminal audit checked 162763 edge sample positions across the rebuilt
graph and found no observed-only reachable interior viewpoints. Three of eight
additional independently seeded terminal graph builds exposed 5, 1 and 1
missing free cells respectively in the oracle, but a complete safe route to them
has not been validated. The last fully executed maze run stopped after a rotation
ticket was deferred because its full body sweep lacked clear evidence. No
existing deferred motion was cleared to force a new route. The source for the
unqualified extended recovery trial is kept outside the release commit.

## Laptop cycles

Microsoft QueryProcessCycleTime, 64 matched planning decisions in interleaved
ABBA runs. Raw counter values include process user and kernel cycles. No elapsed
computational timers or Jetson estimates are used. The 16 fixed-heading WALK
outputs intentionally differ because the former paths assumed steering.

| Group | Previous median | Updated median | Previous p95 | Updated p95 | Previous maximum | Updated maximum |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Fixed-heading WALK (16) | 184995095 | 5365997 | 355664664 | 6324886 | 393275347 | 6506351 |
| All other movement cases (48) | 298643696 | 344950699 | 1183837313 | 798684274 | 1743957654 | 1598587632 |
| All decisions (64) | 265529829 | 169346450 | 1014194651 | 710790965 | 1743957654 | 1598587632 |

The fixed-heading median fell 97.1%. All 48 other decisions, trajectories and
V5 quotes matched. Their aggregate median rose 15.5%, while the median paired
cycle ratio was 0.982, and the sampled p95 and maximum declined. These figures
are workload-specific and do not establish uniform improvement. The A* search
complexity is unchanged for feasible maneuvering, while fixed-heading processing
skips the impossible detour search. Independent trajectory checks and pricing
still scale with the segments and obstacle evidence examined.

## Reproduction and evidence

Use the archived comparison fixture in `benchmark/development_fixture` as the
scenario source; it supplies the original named randomized development fixtures
and independent streams with master seed 433455. Run from the integrated root
with the locked dependencies and native bridge built. For example:

```bash
PYTHONPATH=.:M4_Local_Planner python -m pytest -q M4_Local_Planner/tests integration/test_edge_observation.py
PYTHONPATH=.:M4_Local_Planner python benchmark/maze_roadmap_recovery.py benchmark/development_fixture benchmark/reproduction_maze.json
PYTHONPATH=.:M4_Local_Planner python benchmark/equivalent_refinement_missions.py benchmark/development_fixture benchmark/reproduction_refinement.jsonl
PYTHONPATH=.:M4_Local_Planner python benchmark/reconnaissance_obstructed_flight_relevance.py benchmark/development_fixture benchmark/reproduction_flight.json
```

The raw dispatches, incremental publications, operation counts by component,
V5 movement costs, memory figures and failures are in the corresponding JSON
files. `fixed_heading_visibility_oracle.py`, `maze_residual_reachability.py`,
`flight_unknown_components.py`, and `flight_terminal_view_oracle.py` provide
independent residual diagnostics. Laptop cycle details are in
`benchmark/strict_heading_cycle_summary.json` and the four raw ABBA records.

Software qualification: the integrated Local Planner suite and edge-view test
passed all 194 tests, including three new reconnaissance-fixture regressions.
The standalone Local Planner passed 192 tests against the original V5 provider.
The standalone Global Planner passed the existing strict and sanitizer campaign
(2500 directed and 400 heading cases) and its new edge-view unit test.

The exact obstructed-flight coverage gate passed. The maze coverage gate is still open. The
optimized package remains Motion Primitives A* with Global Planner fallback;
these development experiments do not imply physical readiness or final release
qualification.
