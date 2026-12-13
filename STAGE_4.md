# Stage 4 deterministic multimodal graph

**GO for Stage 5 under the existing synthetic geometry and sampled terrain assumptions.** The deterministic baseline produced a WALK-to-FLY-to-WALK route across a blocked ground partition. Independent checks found zero false accepts in the seven demonstrations.

## Builder

`build_multimodal_graph(world, config)` uses the existing `WorldModel`, four-dictionary `DirectedGraph` and `GraphSnapshot` format.

1. Build WALK nodes and undirected connections with the existing WALK builder. Keep converter IDs, original coordinates and metric features. The legacy builder checks forward traversal, and the multimodal builder explicitly checks every reverse WALK edge before keeping it.
2. When the frame-matched map reports FLY clearance capability, sample a metric XYZ lattice with its first coordinate half a spacing from each voxel-grid origin axis. Validate each candidate with the existing FLY sphere check.
3. For each accepted WALK node, propose a FLY staging position at the same XY and the configured height above its measured surface. Validate the FLY stage and check TAKEOFF and LAND separately. Keep the staging position when at least one direction passes. Staging points that coincide to floating-point precision with a lattice point share a node, using the validated staging coordinates.
4. Consider all radius neighbours in the combined FLY set, including staging nodes. A spatial hash with bins two radii wide searches adjacent bins, then applies the configured Euclidean-radius cutoff. Each direction passes the existing continuous swept-sphere check before insertion. Both valid transition directions use the existing Stage 3B contact and flight models.
5. Index nodes and edges once and validate the graph. FLY node IDs follow the largest WALK ID in ZYX coordinate order. FLY edges follow WALK edge IDs, then transition edges follow in WALK node order. Lengths are in metres and elevation changes follow source-to-target direction. A Stage 4 transition has a monotone vertical centreline, so its length is the absolute height change.

A ground-only or all-unknown airspace map produces the WALK graph and reports unavailable FLY capability. Sampling, FLY connectivity, and staging checks have distinct entry points so later samplers can use the same validators and staging policy. The neighbour search uses the existing Python runtime and adds no dependency. [Builder and settings](m4_planning_core/multimodal.py)

## Synthetic settings and results

The flight radius is **0.15 m**, FLY lattice spacing is **0.80 m**, the neighbour radius is **1.10 m**, and staging is **0.90 m above the WALK surface**. Those are synthetic test settings. Voxel resolution describes the map, while lattice spacing controls the candidate locations.

WALK stride is 4 cells in the empty, solid-wall and unknown-airspace rooms, 20 in the overhead and asymmetric rooms, and 8 in the ground-only doorway. Each preserves its fixture ground resolution and WALK validation limits. The usual transition pad radius is **0.20 m**. The asymmetric rooms use **0.30 m** for LAND and **0.20 m** for TAKEOFF. Remaining contact and staging limits are the existing Stage 3B test settings. The snapshot records the full settings, frame, ground and air grids, map revision and graph revision. [Fixture definitions](m4_planning_core/stage4_fixtures.py) · [Transition assumptions](STAGE_3B.md)

| Environment | Air voxels | WALK nodes | FLY nodes | WALK edges | FLY edges | TAKEOFF | LAND | False accepts | False rejects |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Empty | 0.10 m | 9 | 109 | 40 | 684 | 9 | 9 | 0 | 0 |
| Solid wall | 0.10 m | 16 | 101 | 64 | 558 | 6 | 6 | 0 | 0 |
| Overhead | 0.05 m | 6 | 81 | 22 | 394 | 6 | 6 | 0 | 0 |
| Unknown airspace | 0.05 m | 9 | 108 | 40 | 602 | 9 | 9 | 0 | 0 |
| Ground only | — | 31 | 0 | 150 | 0 | 0 | 0 | 0 | 0 |
| Asymmetric pad, fine | 0.05 m | 9 | 103 | 32 | 594 | 8 | 7 | 0 | 0 |
| Asymmetric pad, coarse | 0.50 m | 9 | 88 | 32 | 438 | 4 | 4 | 0 | 21 |

- **Empty room.** WALK and FLY each form one weak component.
- **Solid wall.** The 0.50 m high extension of the existing full-width ground partition splits WALK into two components. A diagnostic unweighted traversal found WALK node `68` at `(1.125, 1.125, 0)` cannot reach node `76` at `(3.125, 1.125, 0)` using WALK alone. With flight enabled, edge IDs `622, 216, 322, 227, 625` form the witness **TAKEOFF → FLY → FLY → FLY → LAND**.
- **Overhead.** A small hanging box added between two clear lattice states rejected both directions of their FLY connection. The inherited unknown volume rejected four other FLY directions.
- **Unknown airspace.** A full-height unknown slab rejected 72 directed motions, and a separate unknown pocket rejected a lattice position. The FLY graph has two weak components.
- **Ground only.** The existing doorway fixture produced 31 WALK nodes and 150 WALK edges.
- **Asymmetric pad.** At 0.05 m the pad's WALK node `1620` reaches staging node `4883` by TAKEOFF alone, and that stage connects to the FLY graph. At 0.50 m the coarse contact voxel blocks the pad's TAKEOFF, so the stage is absent. Both resolutions retain one weak FLY component, but coarse occupancy reduces available FLY links and removes transition access at that pad. Across the audited trials the 21 conservative false rejects are 11 FLY samples, 3 staging-position checks, 4 TAKEOFF checks and 3 LAND checks. The counts describe individual trials, so a rejected staging point can also cause a rejected transition.

Every admitted staging node in the seven cases had a FLY neighbour. The builder only links validated neighbours within the configured radius. A future map can have a valid transition with no nearby eligible FLY link.

## Independent checks and preservation

The audit checks actual accepted WALK and FLY records against the original room boxes using the independent analytic checker. It uses the Stage 3B analytic model for actual vertical transitions. It separately scores rejected lattice candidates and eligible movements, and compares the spatial hash against brute-force radius enumeration. It checks distances, signed features, directions and adjacency. A regression adds a structurally valid but geometrically unsafe FLY edge to a test graph and confirms the oracle catches it.

All **394 tests passed**, including **361 previous tests and 33 new ones**, with zero failures or skips and three existing Matplotlib warnings. Repeated builds for all seven cases produced identical graph records, IDs and serialized snapshots. The saved wall snapshot round-tripped, and the regenerated audit, snapshot and both PNGs matched byte for byte. The six historical golden checksums passed. Historical outputs, graph contracts, and WALK, FLY and transition validators are unchanged.

Ground support and step heights retain the existing sampled terrain rules. Actual M4 dimensions, morphing and flight dynamics remain open. The diagnostic traversal establishes synthetic reachability and does not evaluate cost or physical optimality.

## Files and reproduction

Added `multimodal.py`, `stage4_fixtures.py`, the audit script, the test file, this report and the four Stage 4 artifacts. Updated `README.md` with the report link.

From `/home/amr/projects/m4_graph_generation` in WSL:

```bash
env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -ra test/ --basetemp=.pytest_cache/stage4-final
env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python -m pip check

env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/stage4-matplotlib \
  .venv/bin/python -m scripts.audit_stage4_multimodal

regen=$(mktemp -d .pytest_cache/stage4-regen.XXXXXX)
env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/stage4-matplotlib \
  .venv/bin/python -m scripts.audit_stage4_multimodal --output-dir "$regen"
diff -qr artifacts/stage_4 "$regen"
git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
```

[Audit JSON and exact fixture settings](artifacts/stage_4/multimodal_audit.json) · [Complete wall graph](artifacts/stage_4/solid_wall_graph.json) · [Plan view](artifacts/stage_4/solid_wall_plan.png) · [3D view](artifacts/stage_4/solid_wall_3d.png)
