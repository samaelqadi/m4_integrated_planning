# Stage 3B TAKEOFF and LAND validity

Stage 3B adds two reusable geometric validators for proposed directed transitions. They return the first failed phase, the reason and, when applicable, the blocking ZYX voxel and airborne segment index. The existing WALK and FLY checks supply the endpoint and airborne validity rules.

## Synthetic test model

All numerical settings below are **synthetic test parameters**. The actual M4 transition envelope and hardware limits remain unconfirmed.

| Assumption | Standard fixture |
| --- | ---: |
| WALK footprint radius | 0.10 m |
| Required support disk radius | 0.20 m |
| Maximum height variation across support cells | 0.30 m |
| Maximum adjacent-cell height change | 0.05 m |
| Maximum combined ground slope | 0.10 rad |
| Minimum FLY staging height above support | 0.55 m |
| Airborne sphere radius from Stage 3A | 0.15 m |
| Contact-phase cylinder radius and body height | 0.18 m and 0.30 m |
| Gap between the support plane and the sphere bottom at the join | 0.02 m |

The contact cylinder must cover the WALK footprint and the airborne sphere at the join. Its radius must fit inside the required support disk. Its bottom moves vertically from the measured contact plane to the configured lift gap, so its whole swept height is the body height plus the lift gap. The ground supports the contact plane. An occupied or unknown voxel entirely at or below that plane can touch it. A voxel that extends above the plane blocks the transition if it intersects the cylinder, even if the cause is coarse rasterization. Side and top map contact also block the cylinder.

Above the join, the existing FLY validator checks the full swept sphere along each straight leg. The airborne leg can be slanted or use a sequence of waypoints in travel order. The initial contact movement is vertical in this synthetic model.

## Direction-specific checks

- `check_takeoff(world, walk_xyz, fly_xyz, walk_config=..., limits=...)` checks the WALK state and that its Z matches the observed support height. It checks all ground cells under the required support disk for known-free occupancy and finite height, then checks height range, adjacent steps and slope in both axes. It validates the FLY staging point, the low contact sweep and the outbound airborne path.
- `check_land(world, fly_xyz, walk_xyz, walk_config=..., limits=...)` validates the starting FLY state, checks the destination surface under its own LAND limits, then validates the inbound airborne path and the contact sweep into touchdown. Both functions accept optional `airborne_waypoints`.

For example, the same endpoints on the 0.50 m wide fixture pad accept TAKEOFF with a 0.20 m support radius and reject LAND with a 0.30 m support radius. The small-envelope case also changes the synthetic flight radius to 0.10 m to verify that the configured geometry affects decisions.

## Independent audit

The fixture oracle uses the original analytic 2D and 3D geometry. It checks required ground area against analytic rectangles, computes height variation and slope for planar ramps or steps, checks the projected contact disk against boxes that overlap the contact altitude interval, and uses the unchanged analytic swept-sphere checker for every airborne leg. Production reads ground cells and voxels independently.

| Airspace voxel size | Directed cases | Accepted | False accepts | Conservative false rejects | Fixture mismatches |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0.05 m | 18 | 4 | 0 | 0 | 0 |
| 0.50 m | 18 | 1 | 0 | 3 | 0 |

At 0.50 m, conservative voxelization blocks the clear TAKEOFF and LAND through the rim opening, and it also blocks the clear smaller-envelope case near a low corner obstacle. None of those cases is blocked in the original analytic geometry or at 0.05 m. The coarse grid also changes the first failure phase in two already-invalid cases. The unknown-airspace case fails at the staging point because the larger unknown voxels reach it, and the unknown-contact-envelope case fails on the airborne leg before touchdown. The audit records every case, phase, reason and blocking voxel for both resolutions.

Ground limits apply to the observed grid at cell scale. The model needs separate hardware evidence for the actual support and clearance dimensions, contact geometry, morphing envelope and rotor clearance, as well as dynamic feasibility and stability. The geometric tests establish results only for the defined synthetic model.

## Reproduce

From the standalone project root:

```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin MPLBACKEND=Agg \
  MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -q test/ --basetemp=.pytest_cache/stage3b-final
.venv/bin/python -m pip check

env -i HOME="$HOME" PATH=/usr/bin:/bin MPLBACKEND=Agg \
  MPLCONFIGDIR=.pytest_cache/stage3b-matplotlib \
  .venv/bin/python -m scripts.audit_stage3b_transitions

git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
```

The standalone suite passed **273 tests**, including all **220** previous tests and **53** new tests. The three warnings came from the existing Matplotlib world plot. The audit and both diagrams reproduced byte for byte. The audit command returns a failure status for any false accept or oracle mismatch. Use `--output-dir` to write a second set for comparison. The diagrams show actual fine-grid decisions on top of plan and elevation projections of the fixtures. The JSON records full XYZ geometry.

[Transition audit JSON](artifacts/stage_3b/transition_audit.json) · [TAKEOFF examples](artifacts/stage_3b/takeoff_examples.png) · [LAND examples](artifacts/stage_3b/landing_examples.png)
