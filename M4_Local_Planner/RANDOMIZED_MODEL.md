# Randomized simulation model

This file records the implemented standalone simulator inputs. It distinguishes
implemented randomization from physical or provider evidence.

## Seeds and pairing

- Master seed: `433455`.
- A stream seed is the first eight SHA-256 bytes, interpreted big-endian, of
  `master|split|case_index|family|stream_name`.
- Environment geometry, sensor configuration, capabilities and faults use
  separate streams. Each observation tick has separate static detection,
  static object order, static measurement, dynamic detection, dynamic object
  order, dynamic measurement, false-positive, evidence order and localization
  streams.
  Per-environment candidate order has its own stream.
- All seven methods and both rotation settings reuse the same environment and
  fault schedule. The provider fixture is the only provider arm in this
  campaign; provider count is one and repetitions per arm are one.

## Implemented random variables

| Variable | Distribution or rule | Unit / scope |
|---|---|---|
| Primary obstacle x center | Uniform `[3.65, 4.35]` | metres; non-open-room families |
| Primary obstacle x half extent | Uniform `[0.18, 0.32]` | metres |
| Primary obstacle y half extent | Uniform `[0.42, 0.72]`; corridor `[0.75, 1.00]`; cluttered walk `[0.30, 0.55]` | metres |
| Extra clutter count | Exactly two in branch loop, cluttered walk, flight crossing, occluded rooms, uneven terrain and room loop | boxes |
| Extra clutter x center | Uniform `[1.7, 6.3]` | metres |
| Extra clutter y center | Equal choice of Uniform `[0.65,1.55]` or `[4.45,5.35]` | metres |
| Extra clutter half extents | x Uniform `[0.18,0.38]`; y Uniform `[0.20,0.45]` | metres |
| Open-room off-route clutter | Bernoulli `0.30`; x Uniform `[3.5,4.0]`, fixed y `[0.8,1.5]` | probability and metres |
| Dynamic obstacle presence | Forced for flight crossing, cluttered walk and occluded rooms; otherwise Bernoulli `0.18` | one track maximum |
| Dynamic initial y | Uniform `[2.2,3.8]`; x fixed `4.0` | metres |
| Dynamic lateral velocity | Random sign × Uniform `[0.12,0.45]` | m/s; linear, fixed velocity |
| Dynamic radius | Uniform `[0.12,0.24]` | metres |
| Walk terrain slope | Uniform `[-0.08,0.08]` only for uneven terrain and restricted transition; otherwise zero | radians as rise/run input |
| Provider speed | Uniform `[0.65,1.15]` for the family's primary mode; `0.8` for the other mode in transition fixtures | m/s |
| Provider acceleration | Uniform `[0.35,0.9]` | m/s² per supported mode |
| Provider yaw rate | Uniform `[0.45,1.25]` | rad/s per supported mode |
| Stop capability | Bernoulli `0.80` | capability snapshot |
| Hover capability | Bernoulli `0.65` for flight mode; false otherwise | capability snapshot |
| Reverse capability | Bernoulli `0.50` | capability snapshot; reverse graph edges are not inferred |
| Transition authorization | Bernoulli `0.78` for transition environments; otherwise not applicable | directed edge IDs 11 and 13 |
| Sensor range | Uniform `[3.8,7.5]` | metres |
| Sensor field of view | Uniform `[3.0, 2π]` | radians |
| Sensor resolution | Uniform `[0.08,0.35]` | metres |
| Sensor near range | Uniform `[0.05,0.15]` | metres |
| Obstacle detection probability | Uniform `[0.72,0.98]` | per observed object and tick |
| Obstacle measurement noise | Gaussian mean zero, sigma Uniform `[0.01,0.10]` | metres per axis |
| False positive probability | `0.025` per observation; placement uniform in FOV and sensor range | synthetic obstacle |
| Localization uncertainty | Independent Uniform `[0.005,0.12]` on x, y and z | one sigma in metres per observation |
| Dynamic velocity measurement error | Uniform `[-0.12,0.12]` per component | m/s per track observation |
| Dynamic prediction bounds | Velocity uncertainty `0.12`, acceleration uncertainty `0.08` | m/s and m/s² |
| Maximum dynamic track age | Integer Uniform `[18,30]` | simulator ticks |

The transition family has a fixed directed route: WALK start, WALK edge, TAKEOFF,
FLY edge, and LAND. Only edge IDs 11 and 13 may be authorized. Transition
authorization is not inferred from mode availability.

## Observation and execution model

Observations are generated at the confirmed start and after executed poses. A
ray/line-of-sight check uses finite samples at half the sensor resolution,
with at least two checks. Detected boxes receive per-axis Gaussian position
noise and are shuffled with false positives before they receive opaque sensor
IDs. Detected tracks also receive generic IDs after independent random
ordering. No hidden obstacle or track IDs pass into planner evidence. Missed
or occluded returns create narrow unknown beam strips beyond the near-field,
body and localization margins. Each at-most-0.5 m radial shell is represented
by the axis-aligned bounding box of the full projected sector, expanded by one
maximum-range sensor beam. This avoids a single long diagonal box hiding large
free areas while keeping evidence-region counts bounded. The elevation spans
the workspace because the fixture has no vertical beam-field contract. This is
a conservative synthetic model, not a calibrated sensor model.

The fault stream draws one outcome for attempts 1 through 4: rejection below
`0.06`, partial execution `[0.06,0.10)`, cancellation `[0.10,0.13)`, ambiguous
outcome `[0.13,0.16)`, provider outage `[0.16,0.18)`, and success otherwise.
Independent per-environment Bernoulli schedules inject reconciliation outage
`0.08`, stale feedback `0.05`, duplicate feedback `0.04`, capability revision
change `0.06`, and stale evidence on decision 2 `0.04`. Partial and cancelled
trajectories are independently audited at the exact simulated progress fraction,
and the next sensor tick advances by the executed duration prefix.

## Known limits

- Start and route targets are fixed by family. The geometry randomizes a bounded
  subset of obstacle positions, but not floorplan topology from a general
  generator.
- The primary 120/40 campaign generates at most one moving obstacle. The
  supplemental floorplans generate zero to two. Every true trajectory is
  linear with constant velocity; uncertainty is injected into the observed
  prediction. Moving-obstacle acceleration, reversal and interaction are not
  covered.
- A missed dynamic return creates `untracked_dynamic` unknown strips. The
  planner and simulated Motion Control expand these strips over the open-loop
  interval using the fixture's sampled speed and acceleration bounds. The
  independent floorplan-016 replay that previously exposed a future-motion
  gap now has zero unsafe approvals and zero executed collisions. This is
  conservative only within the stated simulated bounds; the model does not
  validate unknown movers beyond them or a physical sensor.
- One simulated capability provider and one sensor/evidence provider are used.
  Provider rejection, outage and authorization changes are fault-injected, but
  provider latency and asynchronous delivery timing are not simulated.
- The current 120-development/40-validation workload is a screening allocation.
  Validation has only 20 environments per family; it cannot establish a low
  rare-event collision rate. Standard and OOD holdouts were kept unread until
  the no-winner candidate freeze. Their guarded runs completed with all paired
  keys and disjoint families verified; neither split had a full mission.
- Evidence-sector geometry is an explicit simulation assumption. It has no
  calibration against a physical sensor and cannot support a physical safety
  or robot-readiness claim.

## Supplemental workloads

The independent-floorplan stream uses master seed `433455`, split name
`independent_floorplans`, and a separate `floorplan_geometry` stream for each
case. Forty layouts span rooms, loop corridors, branches, dead ends, clutter
and multilevel flight. Layouts contain independently placed partitions and
clutter, 2.5D WALK or 3D FLY starts and targets, randomized sensor/capability
fixtures, and zero to two linearly moving obstacles. These 40 environments
are separate from the main 120/40 split.

The tiny directed-graph stream uses split name `tiny_directed_graphs` and a
separate `directed_topology` stream per graph. It creates 120 directed graphs
with 3 to 8 nodes for single-mode graphs, plus 40 explicit five-node WALK →
WALK → FLY → FLY → WALK transition graphs. Each graph has a selected route
whose directed edges are verified by a graph-specific oracle before tickets
are passed to the Local Planner. Thirty-two of the forty transition fixtures
authorize edge IDs 11 and 13; eight withhold that authorization. The graph is
not provided to the Local Planner. This suite tests ticket direction and local
trajectory handling; the actual Stack matrix remains the evidence for upstream
Global Planner behavior.

The static-only supplemental stream uses split name `static_supplemental`.
It has 12 environments across open rooms, corridors, branches, cluttered walk,
flight corridors, a flight crossing and an authorized transition. Any generated
mover is removed before the paired candidate runs; observation, localization,
capability and execution-fault streams remain active. This adds a 12 × 7 × 2
static arm block without changing the primary development, validation or locked
families.
