# Stage 3A FLY clearance

Stage 3A adds explicit 3D occupancy and geometric checks for stationary and straight-line FLY motion. The audit uses a **0.15 m synthetic test sphere**. The actual M4 flight envelope remains unspecified.

## World coordinates and evidence

`WorldModel(geometry, elevation_m, occupancy)` still creates the existing ground-only model. A model with airspace supplies the optional keyword arguments `frame_id` and `airspace`. Both layers must name the same axis-aligned metric world frame. They can have different origins, resolutions and extents. A producer with external coordinates must align them before constructing the model.

`Airspace` owns a read-only NumPy `int8` snapshot. Its geometry records the `[z, y, x]` shape, cubic voxel size in metres, XYZ lower-corner origin and frame ID. XYZ lookup uses lower-inclusive, upper-exclusive faces. A voxel at index `[k, j, i]` has its XYZ centre at the midpoint of the faces at steps `(i, j, k)` and `(i+1, j+1, k+1)` from the origin. The upper XYZ map limit is the origin plus the XYZ voxel counts times the resolution.

| State | Value | Flight meaning |
| --- | ---: | --- |
| UNKNOWN | −1 | Missing free-space evidence. Reject on contact. |
| FREE | 0 | The data producer established known-free volume. |
| OCCUPIED | 1 | Reject on contact. |

The synthetic adapter starts from the rooms' explicitly known volume. It marks every voxel with positive-volume overlap with an unknown region or obstacle as unavailable. Occupied takes precedence where both overlap. Floating-point face rounding can conservatively include an additional cell. The new layer never derives free airspace from ground elevation or ground occupancy. Any future mapping adapter must establish free-space evidence before producing FREE codes.

`fly_clearance` is available when a validated, frame-matched layer contains known-free voxels. Each position and motion still requires local clearance.

## Production check and independent oracle

`check_fly_position(world, xyz, clearance_m)` checks a stationary sphere. `check_fly_motion(world, start_xyz, end_xyz, clearance_m)` checks the whole straight sweep. Both require an explicit radius and return a decision with a reason and the blocking voxel's ZYX index when applicable.

The production check scans the radius-expanded segment bounds for occupied and unknown voxels. For each such voxel, it checks the centreline against the exact decomposition of its sphere-expanded box into face slabs, edge cylinders and corner balls. Slab clipping and point-to-segment projections cover the continuous path. A small outward numerical allowance makes contact conservative. The inset map is convex, so both endpoint spheres must fit strictly inside it to keep the entire sweep inside. The production boundary rule rejects contact with the map exterior, including tangency.

The independent oracle still runs on the original analytic room boxes and uses its piecewise-quadratic closest-distance calculation. It shares no collision implementation with production. Its existing convention allows exact outer-room tangency, so production rejects that case deliberately. The reported room probes do not fall on outer-boundary tangency. The unit tests cover that boundary rule separately.

## Results

Each resolution checks 18 distinct stationary positions and all 10 existing motion probes in both directions. The audit compares validity with the analytic oracle and retains the reasons, blocking voxels, exact inputs and fixture metadata. The 0.05 m grid is the primary fixture. The 0.50 m grid demonstrates resolution loss. Neither is a selected production resolution.

| Voxel size | Positions | Directed motions | False accepts | Conservative false rejects |
| --- | ---: | ---: | ---: | --- |
| 0.05 m | 18 | 20 | 0 | 0 |
| 0.50 m | 18 | 20 | 0 | 5 positions, 8 directed motions |

At 0.50 m, full voxels extend the overhead wall and unknown region into some otherwise clear positions. The expanded wall also blocks the two clear overhead-room paths in both directions. In the landing room, coarse voxels cover part of the rim opening, blocking one clear position and four directed vertical-probe checks. The vertical probes are geometry checks only.

The standalone suite passed **220 tests**, including all **183** existing tests and **37** new ones. The three warnings are from the existing Matplotlib world plot. The new checks cover metadata, immutable occupancy, frame matching, known-free gating, voxel and map contact, intermediate collisions between clear endpoints, and comparison with the independent analytic checker.

## Reproduce

Run from the standalone project root.

```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin MPLBACKEND=Agg \
  MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -q test/ --basetemp=.pytest_cache/stage3a-tests
.venv/bin/python -m pip check

env -i HOME="$HOME" PATH=/usr/bin:/bin .venv/bin/python -m scripts.audit_stage3a_fly
git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
```

The audit command exits with a failure status if any false accept or fixture expectation mismatch is found. Use `--output` to write a second report for comparison. The reference JSON reproduced byte for byte. [FLY audit JSON](artifacts/stage_3a/fly_clearance_audit.json)
