# Stage 9.1 — Heading-aware WALK primitives

Added a standalone heading-aware state and validator. Graph builders, graph and snapshot schemas, position-only behavior, and historical experiment outputs were preserved.

## Implementation

[HeadingGroundState and HeadingGroundValidator](m4_planning_core/heading_validation.py) represent metric XYZ, yaw in radians, and WALK locomotion mode. Yaw increases from +X toward +Y and is normalized to the half-open interval [-pi, pi). State validation checks the existing circular WALK footprint and verifies that the supplied Z matches the terrain under its centre.

- **Forward translation** requires nonzero displacement, travel aligned with the source yaw, and unchanged heading. It delegates continuous swept-footprint clearance, simultaneous ground support, and centreline step checks to the existing WALK validator after checking both endpoint heights.
- **Rotation in place** requires identical XYZ and a nonzero shortest wrapped yaw change. For a circular footprint, the swept region at a fixed centre is exactly the stationary disk. The existing stationary check therefore covers occupancy, map bounds, known elevation, and support throughout the rotation.
- Angular and terrain-height comparisons use absolute tolerances of 1e-9 rad and 1e-9 m respectively. Rotation is a provisional simulation capability under the circular footprint model. A future oriented footprint or measured turning constraint will require a different rotational sweep.

## Verification

[Focused validation tests](test/test_heading_validation.py) use independent analytic point and swept-segment geometry for free, occupied, unknown and boundary cases. An analytic corner-distance case exercises a short lateral support violation between valid endpoints. Other cases cover backward and sideways travel, heading drift, yaw wrapping, wrong endpoint elevation, zero motion, and rotation without stable support.

The focused heading tests and small legacy WALK/support regression suite reported **101 passed in 8.40 s**. All six historical golden JSON checksums passed. No benchmark was rerun.

```bash
cd /home/amr/projects/m4_graph_generation
timeout 35s env MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv/bin/python -m pytest -q -p no:cacheprovider \
  test/test_heading_validation.py test/test_walk_graph.py test/test_stage6_support_gate.py
(cd golden && sha256sum -c SHA256SUMS)
```

## Remaining roadmap work

Integrate heading discretization and the validated primitives into a ground lattice in a separate milestone. Extend sampled roadmaps and compare the connection policies only after agreeing on heading representation, motion semantics, and query attachments. Reverse translation, oriented footprints and measured turning limits remain outside this stage.
