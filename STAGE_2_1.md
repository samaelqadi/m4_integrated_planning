# Stage 2.1 continuous WALK clearance

The WALK motion check now rejects the two unsafe edges reported at Stage 2. The historical results remain in [Stage 2](STAGE_2.md) and [its saved audit](artifacts/stage_2/geometry_audit.json).

## Reproduced cause

The old builder checked the circular footprint at evenly spaced poses. Each failing diagonal was 1.4142 m long and sampled over 23 intervals. The true closest approach was between poses.

| Edge | Start XYZ [m] | End XYZ [m] | Continuous distance | Closest sampled distance |
| --- | --- | --- | ---: | ---: |
| 68 → 136 | (1.125, 1.125, 0) | (2.125, 2.125, 0) | 0.1767766953 m | 0.1774437795 m |
| 72 → 132 | (2.125, 1.125, 0) | (1.125, 2.125, 0) | 0.1767766953 m | 0.1774437795 m |

The synthetic clearance was 0.177 m. The grazing block occupies exactly grid cell `[row=8, col=6]`, bounded by x = 1.50–1.75 m and y = 2.00–2.25 m. That cell was correctly marked occupied. The distance shortfall was about 0.22 mm, far larger than the numerical tolerances. Discrete sampling caused the misses.

## Production correction

The builder retains its sampled state, support and step-height checks. An edge must additionally pass a continuous disk sweep against the occupancy and elevation grid.

1. Find grid cells in the motion's bounding rectangle expanded by the configured radius. Round the search outward and include neighbouring cells at either end of the index range.
2. Treat occupied, unknown-occupancy and missing-elevation cells as unavailable, using their full closed rectangles.
3. Expanding one cell by a disk produces two rectangular strips and four corner disks. Clip the entire centreline against the strips, then project each corner onto the finite segment and compare its distance to the radius. Any intersection rejects the edge, including tangency and zero-radius corner contact.

This decomposition covers the circular footprint without replacing it with a square clearance envelope. The collision radius is rounded outward by the larger of 1 nm and eight floating-point spacings at the coordinate scale. Map bounds still use the existing endpoint rules. A disk contained at both endpoints stays inside the rectangular map during a straight sweep.

The production check reads grid cells and uses clipping and projection. The independent audit is unchanged in how it works and checks the original analytic room geometry by minimizing piecewise quadratic distance. Continuous clearance therefore applies to what the grid represents. Terrain support and step-height checks remain sampled. The tested footprint is synthetic.

## Independent results

| Ground room | Stage 2 nodes / edges | Corrected nodes / edges | Corrected false accepts | Corrected false rejects |
| --- | ---: | ---: | ---: | ---: |
| Empty | 196 / 702 | 196 / 702 | 0 | 0 |
| Doorway | 536 / 1,942 | 536 / 1,942 | 0 | 0 |
| Solid wall | 240 / 823 | 240 / 823 | 0 | 0 |
| Narrow corridor | 14 / 13 | 14 / 13 | 0 | 0 |
| Disconnected | 8 / 8 | 8 / 6 | 0 | 0 |
| Thin wall | 16 / 32 | 16 / 32 | 0 | 0 |
| Clearance gap | 0 / 0 | 0 / 0 | 0 | 28 nodes |
| Unknown ground | 224 / 764 | 224 / 764 | 0 | 0 |
| Raised platform | 256 / 884 | 256 / 884 | 0 in XY | — |
| Ramp | 256 / 930 | 256 / 930 | 0 in XY | — |
| **Total** | **1,746 / 6,098** | **1,746 / 6,096** | **0** | **28 nodes** |

The two unsafe edges were the only record changes across the ten ground rooms. No valid node or other edge changed, and all corrected edge lengths matched. The 28 false rejects are still in the 0.50 m analytic gap. Its walls cut through grid cells, so the conservative raster provides only 0.375 m of known-free width. That is too narrow for the 0.48 m test footprint diameter. The grid therefore produces no graph or connection through that opening. False rejects for the raised platform and ramp were not scored because the independent checker does not evaluate terrain feasibility.

The historical Stage 2 regression previously asserted that the two unsafe edges were reported. It now verifies that the same endpoints and independent distances reproduce the hazard and that the corrected graph omits both edges. The original Stage 0 golden-record assertions are unchanged. The corrected builder still matches all six historical graphs exactly. New tests cover tangency, radii on both sides of the clearance threshold, direction reversal, translated map boundaries, and diagonal contact with occupied, unknown, and missing-elevation cells.

## Reproduce and inspect

Run from the standalone project root.

```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin MPLBACKEND=Agg \
  MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -q test/ --basetemp=.pytest_cache/stage21-tests
.venv/bin/python -m pip check

env -i HOME="$HOME" PATH=/usr/bin:/bin MPLBACKEND=Agg \
  MPLCONFIGDIR=.pytest_cache/stage21-matplotlib \
  .venv/bin/python -m scripts.generate_stage2_artifacts --graph-room disconnected

git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
```

The suite passed 183 tests with three existing Matplotlib warnings. The audit exits successfully and saves the current room results to `artifacts/stage_2_1/` by default. Use `--room disconnected` with a separate `--output-dir` to regenerate only that case. [Corrected audit](artifacts/stage_2_1/geometry_audit.json) · [Corrected graph records](artifacts/stage_2_1/disconnected_walk_graph.json) · [Corrected disconnected-room plot](artifacts/stage_2_1/disconnected.png)
