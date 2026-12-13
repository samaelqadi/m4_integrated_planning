# Pre-Stage-4 WALK blocker fixes

**GO for Stage 4 under the existing synthetic geometry and sampled terrain rules.** Both WALK blockers from the verification audit are resolved. No remaining correctness blocker was found in the tested environments. This is a readiness result for the software and fixtures. Real M4 geometry, terrain support, and flight and transition limits still require hardware evidence.

**Fix commit** `1df37345bc0e70c87e6145d3be11db8950dabf7c`. This report is committed separately so it can cite the exact fix revision.

## Findings and corrections

| Blocker | Exact original reproduction | Verified after the fix |
| --- | --- | --- |
| Stationary disk skips a lower-index cell at contact | On a 3 × 3 grid with 1 m cells, the disk at (1.5, 1.5) with radius 0.5 m touches cell (row 1, column 0). The former `check_state()` returned valid and `build()` emitted node 4 for both OCCUPIED and UNKNOWN. The independent distance was exactly 0.5 m. | Both states return `footprint_not_free`. Neither graph emits node 4. A free cell with missing elevation is also rejected on contact. |
| Translated upper boundary returns an array index outside the map | On a 2 × 2 grid with 1 m cells and origin (−1, 0), point `(nextafter(1.0, -inf), 0.5)` is inside the map. The old lookup returned (0, 2), and `check_state()` raised `IndexError`. | The inside point resolves to (0, 1) and returns a valid zero-radius WALK state on the clear fixture. The exact outer face returns `outside_map` without an exception, and points beyond it are rejected. |

**Stationary footprint.** Flooring the disk's lower search bound started the scan on the higher-index side of an exact face. That skipped the closed cell on the other side before the distance test could see it. The scan now considers a conservative band on both sides of the padded bounding box. For each candidate cell, it clamps the centre to the cell's closed rectangle. The Euclidean distance to that clamped point is the exact circle-to-rectangle test. Distances at or below the radius are contact. The radius used for blocked-cell tests includes the larger of 1 nm or eight floating-point spacings at the relevant coordinate scale, to absorb rounding at tangency. Cell faces are calculated from their grid indices so neighbours share the same computed face. Support height and step limits retain their existing rules. [Stationary WALK check](m4_planning_core/walk_graph.py#L151)

**Coordinate lookup.** The old quotient could round to the cell count after the world-coordinate bounds check. The same rounding could also put a point just below an internal face into the higher-index cell. The lookup now checks the half-open map domain first, then binary searches the computed faces for the last face at or below that point. Exact internal faces belong to the higher index. The outer lower face is included and the outer upper face is excluded. Outside centres still produce the public lookup's out-of-grid error, which WALK converts to an invalid decision. WALK compares the configured radius against each map-face distance directly, so adding the radius cannot round a slightly out-of-bounds footprint onto the boundary. The footprint itself can touch the outer map face when its centre is in bounds. [Grid lookup](m4_planning_core/world.py#L56)

The previous tests covered sampled motion, ordinary state checks and map bounds, but they did not place a stationary disk exactly against a preceding cell or probe a translated upper face by one representable step. The new file covers both original examples, all sides and corners, occupied, unknown and missing-elevation cells, both sides of the clearance threshold, and outer and internal face lookup on both axes. It checks complete graph generation and shifts maps and queries together over multiple resolutions and origins. Before the implementation, the first 87 regression cases yielded **25 failed and 62 passed**. The final suite also adds a same-frame WALK, FLY, TAKEOFF and LAND case with translated origins and different ground and airspace resolutions. [Boundary regressions](test/test_walk_boundaries.py)

## Verification

The standalone suite passed **361 tests** in 14.14 s, with **0 failures and 0 skips**, including all **273** previous cases and **88** new cases. The three existing Matplotlib deprecation warnings came from the raw world plot. The graph, snapshot and WALK conversion subset passed all **49** tests. `pip check` found no broken requirements.

| Audit | Coverage | False accepts | Conservative false rejects | Other checks |
| --- | --- | ---: | --- | --- |
| Historical Stage 2 WALK | 10 rooms, 1,746 nodes, 6,098 edges | 2 historical edges | 28 nodes | Expected failure status reproduced from the historical revision. |
| Stage 2.1 WALK with the correction | 10 rooms, 1,746 nodes, 6,096 edges | 0 | 28 nodes | Both old unsafe edges remain absent. Zero metric and reverse-motion failures. |
| New stationary tangencies | 48 graphs, 120 accepted nodes, 96 accepted edges | 0 | 0 | Zero metric and reverse-motion failures. |
| New map-face probes | 60 points | 0 | 0 | Zero lookup or validity mismatches. |
| Stage 3A FLY, 0.05 m / 0.50 m | 18 states and 20 directed motions per size | 0 / 0 | 0 / 5 states and 8 motions | Saved audit matched. |
| Stage 3B TAKEOFF and LAND, 0.05 m / 0.50 m | 18 directed cases per size | 0 / 0 | 0 / 3 transitions | Saved audit and diagrams matched. |

The 28 WALK false rejects remain confined to the coarse representation of the clearance gap. Reverse checks validate the emitted edge in the opposite direction; geometric false rejects remain scoped to comparable candidates. The corrections remove node 4 from the new tangency examples. For the original ten rooms and the six golden fixtures, the regenerated outputs matched byte for byte. The six SHA-256 checks passed, and Git comparisons confirmed the historic files and artifacts unchanged. [Extended independent audit](artifacts/pre_stage4_walk/geometry_audit.json) · [Golden checksums](golden/SHA256SUMS)

WALK, FLY, TAKEOFF and LAND passed the test in a shared translated metric frame. Boundary handling reflects each phase's existing contract. WALK uses a half-open centre lookup and permits outer footprint tangency. FLY keeps the whole sphere strictly inside the airspace. Transitions use the supported contact plane and check the airborne phase with FLY rules. WALK support and step heights still use sampled terrain. The sampled-terrain warning in the prior audit still applies to arbitrary off-centre connections.

## Files

- Changed `m4_planning_core/world.py` and `m4_planning_core/walk_graph.py`.
- Added `test/test_walk_boundaries.py`, `scripts/audit_pre_stage4_walk.py`, and `artifacts/pre_stage4_walk/geometry_audit.json`.
- Added this report. The earlier verification report and pre-existing editor changes stayed outside both commits.

## Reproduce

From `/home/amr/projects/m4_graph_generation` in WSL:

```bash
env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -ra test/ --basetemp=.pytest_cache/pre_stage4_fix/full-tests
env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python -m pytest -q \
  test/test_graph.py test/test_graph_snapshot.py test/test_walk_graph_conversion.py \
  --basetemp=.pytest_cache/pre_stage4_fix/graph-tests
env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python -m pip check

env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python -m scripts.audit_pre_stage4_walk \
  --output .pytest_cache/pre_stage4_fix/geometry_audit.json
cmp artifacts/pre_stage4_walk/geometry_audit.json .pytest_cache/pre_stage4_fix/geometry_audit.json
git diff --exit-code stage-0-baseline HEAD -- golden/
(cd golden && sha256sum -c SHA256SUMS)
```

<details>
<summary>Exact blocker checks on the corrected source</summary>

```bash
env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python - <<'PY'
import math
from m4_planning_core.analytic_geometry import AnalyticSpace, Box, Region, check_point
from m4_planning_core.walk_graph import DeterministicWalkBuilder, WalkBuildConfig
from m4_planning_core.world import GridGeometry, WorldModel

builder = DeterministicWalkBuilder(WalkBuildConfig(0.5, 0, 0, 1))
box = Region("west cell", Box((0, 1), (1, 2)))
for code, field in ((1, "obstacles"), (-1, "unknown")):
    world = WorldModel(GridGeometry(3, 3, 1), [[0]*3]*3,
                       [[0, 0, 0], [code, 0, 0], [0, 0, 0]])
    space = AnalyticSpace(Box((0, 0), (3, 3)), **{field: (box,)})
    state = builder.check_state(world, 1.5, 1.5)
    emitted = any(node.id == 4 for node in builder.build(world).nodes)
    oracle = check_point(space, (1.5, 1.5), 0.5)
    assert not state.valid and not oracle.valid and not emitted
    print(code, state.reason, "node 4 emitted:", emitted)

grid = GridGeometry(2, 2, 1, -1, 0)
world = WorldModel(grid, [[0, 0], [0, 0]], [[0, 0], [0, 0]])
builder = DeterministicWalkBuilder(WalkBuildConfig(0, 0, 0, 1))
inside = math.nextafter(1.0, -math.inf)
cell = grid.xy_to_cell(inside, 0.5)
assert cell == (0, 1) and builder.check_state(world, inside, 0.5).valid
face = builder.check_state(world, 1.0, 0.5)
assert not face.valid and face.reason == "outside_map"
assert not builder.check_state(world, math.nextafter(1.0, math.inf), 0.5).valid
print("just inside:", cell, "exact upper face:", face.reason)
PY
```

</details>

<details>
<summary>Regenerate the golden and Stage 2 through Stage 3B artifacts in scratch space</summary>

```bash
project=$PWD
audit="$project/.pytest_cache/pre_stage4_fix"
source="$audit/historic-stage2"
mkdir -p "$source" "$audit/mpl-stage2" "$audit/mpl-current"
git archive faefca1 | tar -xf - -C "$source"
(
    cd "$source"
    code=0
    env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR="$audit/mpl-stage2" \
      "$project/.venv/bin/python" -m scripts.generate_stage2_artifacts --output-dir "$audit/stage2-old" || code=$?
    test "$code" -eq 1
)
diff -qr "$source/artifacts/stage_2" "$audit/stage2-old"

run() {
    env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR="$audit/mpl-current" \
      .venv/bin/python "$@"
}
run -m scripts.generate_walk_golden --output-dir "$audit/golden"
diff -qr golden "$audit/golden"
run -m scripts.generate_stage2_artifacts --graph-room disconnected --output-dir "$audit/walk"
diff -qr artifacts/stage_2_1 "$audit/walk"
run -m scripts.audit_stage3a_fly --output "$audit/fly.json"
cmp artifacts/stage_3a/fly_clearance_audit.json "$audit/fly.json"
run -m scripts.audit_stage3b_transitions --output-dir "$audit/transitions"
diff -qr artifacts/stage_3b "$audit/transitions"
```

</details>
