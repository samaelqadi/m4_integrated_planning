# Integrated mission termination and rescue-relevance policy

## Mission stopping condition

The full mission simulator has no decision-count limit by default. `None` means
continue through the actual Stack/Global Planner terminal event. A caller can
explicitly set a diagnostic count limit for historical prefix experiments;
exhausting that limit remains `UNRESOLVED`. The Local Planner's bounded
per-ticket maneuver search and its recovery policy are unchanged. When the
Global Planner cannot supply an authorized target, the result is recorded as
its actual terminal status, with remaining coverage. A lack of a graph route
alone is insufficient to certify that a potentially human-containing space
has been explored.

The only intentional exception to full free-space observation is a current
Mapping certificate of insufficient containment space, checked against the
independent simulated reference. Exclusions affect observation targets and
coverage denominators. The occupancy used for visibility, Graph Generation,
V5, movement and swept-volume safety is unchanged. Uncertain and uncertified
regions remain required. Raw free-space counts remain in mission results.

## Simulation geometry specification

`RescueTargetModel` supplies a deliberately small synthetic disk (2D) or
sphere (3D) of **0.20 m minimum diameter** and **0.02 m geometric uncertainty**.
These parameters define the simulation proxy. They are not an anthropometric
or physical rescue qualification. A deployment specification requires a
validated human-target model, including the intended victim population,
posture and certified geometry uncertainty. It can replace these fixture
parameters without altering the Local Planner.

The exclusion generator consumes a Boolean grid of **certified completely
solid** cells from Mapping. An ordinary occupied cell can be only partly
occupied or unsupported; it is not automatically such a certificate. Missing
and uncertified geometry, including outside the current observed extent, is
optimistically open. Fine subcell distance calculations use an upper bound
on possible centre clearance, including geometric and numerical uncertainty.
A second conservative dilation bounds all possible disk/sphere placements.
Only cells outside that union can be excluded. Actual obstacle and unknown
geometry remain in all movement safety and observation ray checks.

The simulated Mapping provider passes the exclusion masks for each current
observation. The mission oracle independently verifies that each certificate
is a subset of its reference mask. A mismatched mask fails validation. This
permits small pockets to be excluded in a declared synthetic target model,
without assuming hidden space or changing the physical map.

## Validation using final-graph and Profile I

The three previously capped complex runs used the same index-13 maps, start
poses, simulated capabilities, observations and unchanged Global Planner.
No rescue exclusions were applied, because those environments did not supply
a certified-solid Mapping feed. All remained subject to the conservative
ordinary coverage certificate.

| Mission | Terminal result | Moves | Observed required free cells |
|---|---|---:|---:|
| Room loop | COMPLETE | 378 | 2,207/2,207 |
| Mixed clutter, rotation enabled | COMPLETE | 257 | 2,176/2,176 |
| Bottleneck maze | NO_REACHABLE_TARGET | 315 | 1,763/2,075 |

The maze finished the actual reachable-target search. A separate oracle replay
reconstructed the same accumulated observed map and generated a fresh
Profile I graph anchored at the confirmed pose. Of 9,720 nodes, 9,719 were
checked for a safely reachable missing observation. No observation witness
was found on that graph. The remaining 312 free cells are still unqualified.
A graph with no witness does not prove that every missing cell is too small
to contain the rescue proxy or physically unreachable. A separate simulated
observation-along-executed-path sensitivity retained the same terminal state
after 315 moves, observing 1,768/2,075 free cells. The 451 extra confirmed
interior observation poses improved coverage by five cells.

A separate whole-cell-solid synthetic pocket control supplied the declared
minimum target proxy and masked only independently certified non-target
space. It completed at 52 moves and 53 map publications. One enclosed
0.125 m by 0.125 m free cell was excluded, and 759/759 required free cells were
observed. The original free-cell count was 760. All original complex runs
and the pocket control had zero unsafe approvals, collisions, and
unverified execution. The Local Planner suite passed 188 tests, including
four new rescue-relevance tests covering the geometry, unknowns, and invalid
exclusion certificates. Locked sets were untouched.

The earlier fixed-heading clutter and obstructed-flight failures still have
no authorized outgoing maneuver or landing route, respectively. These
remain provider/observation qualification gaps. The current Graph Generation,
V5 and Global Planner inputs do not authorize an alternative. No graph
runtime source, motion capability, pricing, or Local Planner safety margin was
changed to force success.

## Reproduction

Use the same integrated root, `final-graph` commit
`b3bbca0a60b63ae4ad99be7549bc63ef89587c34`, and tuned Profile I. Run
`benchmark/full_mission_no_limit.py <comparison-fixtures> <output.jsonl>` for
the complex replays, `benchmark/full_mission_maze_witness.py` for the graph
witness and `benchmark/rescue_relevance_incremental_control.py <output.json>`
for the certified pocket control. Retained evidence records real terminal
outcomes, map publications and independently checked executed trajectories.
