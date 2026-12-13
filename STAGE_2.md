# Stage 2 synthetic rooms and geometric audit

This page records the audit at commit `faefca1444c6b14702adc5e338dcf52c8c49e1ca`. Use that revision to reproduce the historical findings. The [Stage 2.1 audit](STAGE_2_1.md) reports the clearance correction and current results.

Stage 2 adds synthetic fixtures and an independent checker alongside the existing WALK builder. **All dimensions, gradients, radii and terrain limits below are test parameters.** Final M4 dimensions and the mapper's output are still unknown.

## Rooms and WALK results

The ground tests use axis-aligned XY coordinates in metres with lower-left origin (0, 0), x along grid columns and y along rows. The doorway comes from the existing 5 × 5 m YAML room and its original map generator. The other ground rooms are 4 × 4 m. Their exact geometry, ground surfaces, clearance settings, and expected and observed probe results are saved in [the audit JSON](artifacts/stage_2/geometry_audit.json).

| Ground room | Grid cell | Geometry tested | Candidates | Nodes | Edges | False accepts | False rejects |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| Empty | 0.25 m | Flat open room with footprint checks at the map boundary | 256 | 196 | 702 | 0 | 0 |
| Doorway | 0.10 m | Original wall and 1 m opening | 625 | 536 | 1,942 | 0 | 0 |
| Solid wall | 0.25 m | Full partition | 256 | 240 | 823 | 0 | 0 |
| Narrow corridor | 0.25 m | 0.75 m aisle between two rectangles | 256 | 14 | 13 | 0 | 0 |
| Disconnected | 0.25 m | Partition and two blocks, including a grazing corner | 16 | 8 | 8 | **2 edges** | 0 |
| Thin wall | 0.25 m | 0.03 m wall between valid lattice positions | 16 | 16 | 32 | 0 | 0 |
| Clearance gap | 0.125 m | 0.50 m gap and 0.24 m test radius | 1,024 | 0 | 0 | 0 | **28 nodes** |
| Unknown ground | 0.25 m | Unobserved rectangle with unknown occupancy and NaN elevations | 256 | 224 | 764 | 0 | 0 |
| Raised platform | 0.25 m | 0.20 m step | 256 | 256 | 884 | 0 in XY | — |
| Ramp | 0.25 m | 0.10 m elevation rise per metre along x | 256 | 256 | 930 | 0 in XY | — |

The audit screened 1,746 nodes and 6,098 edges. No accepted node failed the oracle. All reported horizontal and 3D edge lengths matched endpoint distances within the audit tolerance. Tests also cover an orthogonal-cell corner cut, a thin-wall crossing between valid nodes, unknown space, and the unchanged builder's step and ramp behavior.

On flat fixtures, a geometric false reject is a geometrically clear lattice node that the builder rejected, or a missing edge whose endpoints and diagonal support states satisfy the legacy candidate policy and whose sweep is geometrically clear. The clearance gap's 28 false rejects are nodes. Its walls cut through cells, so conservative rasterization consumes part of the analytic gap. No edge rejection rate is inferred from nodes that the builder never accepted. For the two terrain fixtures, false rejects were not scored because the oracle does not model step height, support or slope feasibility. Their accepted records were still screened for XY obstacles, unknown space and room bounds.

## Two open WALK safety blockers

The disconnected fixture uses a synthetic **0.177 m** footprint radius, a 0.25 m grid and a four-cell lattice stride. Its grazing block spans x = 1.50–1.75 m and y = 2.00–2.25 m. These two undirected WALK edges were emitted. Indices are zero-based positions in the legacy edge tuple.

| Index | Node IDs | Start XYZ [m] | End XYZ [m] | Minimum clearance |
| ---: | --- | --- | --- | ---: |
| 2 | 68 → 136 | (1.125, 1.125, 0) | (2.125, 2.125, 0) | 0.1767766953 m |
| 4 | 72 → 132 | (2.125, 1.125, 0) | (1.125, 2.125, 0) | 0.1767766953 m |

Both closest approaches occur between the legacy motion samples. The nearest sampled centre was 0.1774437795 m from the block for each edge, above the test radius. The two paths pass within the configured footprint radius by about 0.22 mm. This exceeds the oracle's numerical tolerance, and the block aligns with the grid faces, so neither finding relies on the rasterization of a partial cell. The original builder was preserved. [Failing room plot](artifacts/stage_2/disconnected.png) · [Reproduction record](artifacts/stage_2/geometry_audit.json)

## How the independent checker works

The oracle reads exact closed rectangles and boxes. Known-free space is explicitly defined as the room interior outside obstacle and unknown regions. For a straight centreline, it computes the minimum Euclidean distance to each box. For each coordinate, the distance contribution is the amount by which the coordinate falls below the lower face or above the upper face. Between successive crossings of box face planes, the squared distance is quadratic. The checker evaluates the minimum of each interval and takes the smallest. A stationary segment gives the point test. This implementation uses a direct geometric derivation and contains no grid or calls to legacy validators.

A disk in XY or a sphere in XYZ represents the configured test clearance. Contact with an obstacle or unknown region fails, including a gap within `1e-9` m of tangency. Room bounds contain the centre on lower faces and exclude it on upper faces. A positive-radius footprint can touch the outer room boundary within the same tolerance, but it cannot extend beyond it. The eroded room is convex, so both endpoints suffice for the room-boundary check. The oracle reports outside bounds before obstacles, and obstacles before unknown regions if multiple rules apply.

For the new ground grids, cells with positive-area overlap above tolerance on both axes are marked occupied or unknown, with occupied taking precedence. Flat terrain, platform heights and ramp heights are sampled at cell centres. The existing doorway uses its original adapter and rasterizer. The production WALK validator checks the grid with sampled footprints, support-height variation and height steps. The independent checker covers continuous geometric clearance. Results are limited to the shapes, motions and data represented in these fixtures and do not establish full physical safety.

## Stage 3 geometric fixtures

Both air rooms are 4 × 4 × 3 m in an axis-aligned metric XYZ frame. The fixture geometry explicitly establishes free and unknown volumes. There is no voxel rasterization or change to production flight capabilities.

- **Overhead obstacle** has a hanging box, vertical wall and unknown volume. Six probes cover clear air, passing below the hanging box, crossing the box or wall, insufficient ceiling clearance, and crossing unknown space. [Overhead diagram](artifacts/stage_2/overhead_obstacle.png)
- **Landing zone** has a 0.50 × 0.50 m clear opening, low perimeter blocks and a shelf over a second column. Four probes cover a clear ascent, a clear descent, a blocked column and insufficient rim clearance. They test swept-sphere geometry. Touchdown and morphing are outside these fixtures. [Landing-zone diagram](artifacts/stage_2/landing_zone.png)

All ten 3D probes matched their expected decisions. Geometry does not establish robot fit beyond the synthetic radius or certify slope, support, traction, dynamics, morphing, takeoff or landing feasibility.

## Reproduce

From the standalone project root, run all tests in the existing virtual environment.

```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin MPLBACKEND=Agg \
  MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -q test/ --basetemp=.pytest_cache/stage2-tests
.venv/bin/python -m pip check
```

Verified result is **174 passed**, including all 129 pre-existing tests, with the same three Matplotlib warnings from the original world visualization. The pytest suite asserts that the two known false accepts remain visible in the audit. The audit command returns status 1 for a safety failure, even after it successfully writes all artifacts.

```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin MPLBACKEND=Agg \
  MPLCONFIGDIR=.pytest_cache/stage2-matplotlib \
  .venv/bin/python -m scripts.generate_stage2_artifacts
```

This writes thirteen files in `artifacts/stage_2/`, including ten ground PNGs, two air PNGs and the audit JSON. To reproduce only the failing room, add `--room disconnected --output-dir .pytest_cache/stage2-disconnected`. To verify the original golden files, run the following from the project root.

```bash
git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
```

The plots use Matplotlib's line collections for graph segments and cuboids for the 3D room geometry. The distance calculation uses Python's standard math library. The room dimensions, clearance conventions, sampling comparison and decision tolerances are engineering choices for these fixtures. [Matplotlib collections](https://matplotlib.org/stable/api/collections_api.html) · [Matplotlib cuboids](https://matplotlib.org/stable/api/_as_gen/mpl_toolkits.mplot3d.axes3d.Axes3D.bar3d.html) · [Python math functions](https://docs.python.org/3.12/library/math.html)
