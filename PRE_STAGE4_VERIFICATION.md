# Pre-Stage-4 verification

**Recommendation — NO-GO.** The historical results reproduced, but two new WALK boundary cases block Stage 4. One emits an unsafe WALK node. The other crashes WALK state validation for a finite point just inside the map. Fix both and add regressions before connecting the existing validators to a graph generator.

## BLOCKERS

| Finding | Reproduced result | Proposed correction |
| --- | --- | --- |
| **B1 — WALK state accepts lower-face contact** | On a 1 m grid, WALK accepts the centre (1.5, 1.5) with a 0.5 m radius and emits node 4. The independent checker rejects it at exactly 0.5 m from the west cell, whether that cell is occupied or unknown. | Include the preceding row or column in the stationary footprint search at the lower candidate bound. Keep the closed-cell Euclidean distance test and outward tolerance. Test both axes, both sides, and occupied and unknown cells. |
| **B2 — ground lookup rounds past an upper face** | With x origin −1 m, two 1 m columns and `x = nextafter(1.0, -inf)`, the point is inside the map but lookup returns column 2. WALK raises `IndexError` instead of returning a decision. | Preserve the half-open domain check, then bound the computed index and reconcile it with the computed cell faces, as voxel lookup already does. Test both axes with translated origins and values just inside, on, and outside the upper boundary. |

B1 arises because the stationary broad phase floors the lower footprint bound and starts there. At exact tangency, that skips the preceding cell before the distance check can see it. The Stage 2.1 swept check already over-covers the search bounds. B2 arises because subtraction and division can round up to the cell count after the domain check. [WALK footprint and state](m4_planning_core/walk_graph.py#L151) · [Ground lookup](m4_planning_core/world.py#L56) · [Voxel lookup](m4_planning_core/airspace.py#L66)

## PASS — repository, environment and tests

Verified `/home/amr/projects/m4_graph_generation` on WSL and `main` at `52b05a2b4c42d2011f963ace8084e2bd0043f5c4`. The `stage-0-baseline` tag resolves to `80ca84048c1140ef3fe1415ef4380bc6882fee0d`. The prior commits are on the active history. The pre-existing `.vscode/settings.json` change and untracked editor files were preserved. The only new deliverable is this report.

| Revision | Passed | Failed | Skipped |
| --- | ---: | ---: | ---: |
| Stage 0 · `80ca840` | 75 | 0 | 0 |
| Stage 1 · `2029873` | 129 | 0 | 0 |
| Stage 2 · `faefca1` | 174 | 0 | 0 |
| Stage 2.1 · `f9b1477` | 183 | 0 | 0 |
| Stage 3A · `580ef3f` | 220 | 0 | 0 |
| Stage 3B · `52b05a2` | 273 | 0 | 0 |

Each suite emitted three existing Matplotlib `PendingDeprecationWarning` messages from `Colormap.set_bad` in the raw world plot. The current suite took 8.97 s and matched the reported 273. The earlier suites ran from archives of their commits, with imports confirmed inside each archive. The clean Python environment had system site packages disabled, and `pip check` passed. The standalone dependency test passed and probes found no `rclpy`, `rospy`, `ament_copyright` or `rosidl_runtime_py` imports available. The editor's existing ROS-related settings were outside the test environment. [Packaging](pyproject.toml) · [Dependency check](test/test_standalone.py)

Actual CPython was **3.12.16**. Installed versions were m4-planning-core **0.0.0**, NumPy **2.5.5**, Matplotlib **3.11.2**, PyYAML **6.0.4**, pytest **9.2.0**, pip **26.3**, contourpy **1.4.0**, cycler **0.12.1**, fonttools **4.68.0**, iniconfig **2.3.1**, kiwisolver **1.5.1**, packaging **26.3**, Pillow **13.0.0**, pluggy **1.7.0**, Pygments **2.21.0**, pyparsing **3.3.3**, python-dateutil **4.0.0** and tzdata **2026.6**. Setuptools **80.9.0** is pinned for isolated builds. [Dependency lock](requirements-lock.txt)

## PASS — historical outputs and analytic audits

All six golden JSON SHA-256 checks passed. The complete golden directory, including PNGs and manifest, is byte-identical to the Stage 0 tag and to an independent regeneration. The original Stage 2 audit reproduced from its archived source with its expected failure exit status. Current WALK, FLY and transition audits matched the saved outputs byte for byte. All 32 regenerated PNGs decoded. The plotters use actual emitted graphs or computed probe outcomes for overlays and status labels. [Golden manifest](golden/SHA256SUMS) · [Room plots](scripts/generate_stage2_artifacts.py) · [Transition plots](scripts/audit_stage3b_transitions.py)

| Audit | Reproduced results | False accepts | False rejects |
| --- | --- | ---: | --- |
| Historical Stage 2 WALK | 10 rooms, 1,746 nodes, 6,098 edges | 2 edges | 28 nodes |
| Current WALK | 10 rooms, 1,746 nodes, 6,096 edges | 0 | 28 nodes |
| FLY, 0.05 m voxels | 18 positions, 20 directed motions | 0 | 0 |
| FLY, 0.50 m voxels | 18 positions, 20 directed motions | 0 | 5 positions, 8 motions |
| TAKEOFF/LAND, 0.05 m voxels | 18 directed cases, 4 accepted | 0 | 0 |
| TAKEOFF/LAND, 0.50 m voxels | 18 directed cases, 1 accepted | 0 | 3 transitions |

- **WALK.** Historical edges 68 → 136 and 72 → 132 grazed a block at **0.1767766953 m** with a **0.177 m** test radius. Both are absent now. The production sweep uses closed cell rectangles expanded by a disk, tested as strips and corner disks. The independent oracle uses piecewise quadratic distance to the original room shapes. This covers the full XY sweep for occupied, unknown and missing-elevation cells. The endpoints check map bounds, which suffice for a straight sweep in the inset rectangular map. Thin-wall and diagonal-motion regressions passed. All recorded chord lengths matched. The 28 false rejects are in the clearance gap, where 0.375 m of known-free grid width cannot fit the 0.48 m test disk. B1 remains a separate stationary-state failure outside the saved rooms. [Production sweep](m4_planning_core/walk_graph.py#L214) · [Independent WALK audit](m4_planning_core/walk_geometry_audit.py#L41) · [Saved results](artifacts/stage_2_1/geometry_audit.json)
- **FLY.** The optional read-only `int8` array is indexed `[z, y, x]`, with a metric lower-corner origin, scalar resolution and frame ID. Lookup includes the lower face and excludes the upper face. Geometry matches the frame explicitly declared for the ground data. UNKNOWN, FREE and OCCUPIED are distinct. Elevation alone leaves FLY disabled. A stationary or swept sphere tests all candidate unavailable voxels through face slabs, edge cylinders and corner balls. Outward tolerance is the larger of 1 nm and eight floating-point spacings at the coordinate scale. Production rejects outer-boundary contact. The analytic oracle permits exact outer-room tangency, which is outside these audited probes and covered separately in production tests. Coarse voxel overlap caused the reported false rejects. [Airspace](m4_planning_core/airspace.py) · [Capability](m4_planning_core/capabilities.py) · [Production FLY](m4_planning_core/fly_validation.py#L93) · [Analytic checker](m4_planning_core/analytic_geometry.py#L112) · [Saved results](artifacts/stage_3a/fly_clearance_audit.json)
- **TAKEOFF and LAND.** Both validate their WALK and FLY endpoints, ground area and height, step and slope limits, the low swept cylinder, and every airborne swept-sphere leg in travel order. Only the supported base plane permits contact with voxels entirely at or below it. An obstruction that straddles the plane still blocks. Missing 3D evidence and map violations are rejected. The same pad passed TAKEOFF at 0.20 m support radius and failed LAND at 0.30 m. Coarse voxels blocked three clear transitions and moved the first failure earlier in two already-invalid cases. The separate oracle projects original boxes for the contact cylinder and calls the analytic checker for airborne legs. It does not call the production transition validator. [Production transitions](m4_planning_core/transition_validation.py#L182) · [Transition oracle](m4_planning_core/transition_fixtures.py#L145) · [Saved results](artifacts/stage_3b/transition_audit.json)

## PASS — graph structure and same-world integration

`DirectedGraph` verifies unique integer IDs, record and key consistency, existing endpoints, legal WALK/FLY/TAKEOFF/LAND direction and mode combinations, and exact incoming and outgoing edge-ID sets. Existing malformed-graph and malformed-snapshot tests passed. I also checked all **6,096** WALK connections in both directions and compared all **12,192** converted records against endpoint distances, signed height changes and slope signs. Reverse edges preserved lengths and reversed signed features.

I saved ten WALK snapshots plus one hand-assembled four-node graph containing a validated edge of each movement type in a single fixture WorldModel. I parsed the saved JSON directly, reconstructed both adjacency dictionaries independently from the endpoint IDs, and compared records, modes and indexes with `GraphSnapshot.load().to_graph()`. All eleven matched. The temporary JSON files are in `.pytest_cache/pre_stage4/` as `walk-*.json` and `mixed-smoke.json`. This was an assembly check using existing APIs. [Four dictionaries and validation](m4_planning_core/graph.py#L42) · [WALK conversion](m4_planning_core/walk_graph_conversion.py) · [Snapshot](m4_planning_core/graph_snapshot.py)

## WARNING — limits to respect in Stage 4

- **Collision and terrain have different coverage.** WALK free-space clearance is continuous for the represented grid. Support and height steps are sampled. An extra probe across a short corner of a FREE cell with a 0.20 m height rise was accepted with a 0.05 m step limit because no pose sample entered the cell. The existing documentation describes the sampled policy. A generator that emits arbitrary off-centre WALK connections cannot treat the step limit as continuous. Test raised-cell grazes and under-resolved support disks before relying on stronger terrain guarantees. [WALK motion](m4_planning_core/walk_graph.py#L263) · [Existing scope](STAGE_2_1.md)
- **The graph validates structure.** A deliberately wrong 7 m WALK length and +2 m rise between points 1 m apart at equal height passed structural validation. Stage 4 should compute geometry for every emitted edge. Snapshot v1 stores a full graph with caller-supplied revisions, and has no dedicated frame ID, trajectory or incremental-update scheme. Carry frame and map identity in settings and use a single frozen map revision. For nonvertical or waypoint transitions, keep the validated path and use its length, or limit the initial generator to reconstructible vertical geometry. Add a snapshot test for whichever policy is selected. [Metric checks](m4_planning_core/graph.py#L109) · [Snapshot wire format](m4_planning_core/graph_snapshot.py#L64)
- **Normalize records and keep envelopes consistent.** A point with NumPy scalar coordinates passed FLY validation but `Node` indexing rejected it with the misleading finite-coordinates message. Normalize record IDs to Python `int` and metrics to `float`. Use one metric frame and map snapshot, WALK Z at the measured ground surface, FLY Z at the sphere centre, and the configured cylinder-to-sphere join. Keep FLY and transition airborne clearance consistent unless an explicit model justifies a difference. Validate TAKEOFF and LAND independently. Distinguish invalid geometry and absent evidence from input errors. Test differing layer resolutions and translated origins in one mixed case. [Record types](m4_planning_core/graph.py#L75) · [WorldModel](m4_planning_core/world.py#L71) · [Transition inputs](m4_planning_core/transition_validation.py#L175)
- **Independence and hardware coverage have limits.** The analytic collision checks use different algorithms from production, and their shape-based answers are independent of voxel and cell scanning. They share the chosen synthetic shapes, bounds and envelope assumptions. WALK edge-rejection counts use the legacy neighbor policy and exclude terrain-only comparisons. WALK tests that re-call the production motion check and snapshot tests that save and reload through the same API primarily test consistency. Add the two boundary regressions above, a permanent mixed-graph test, and cases for under-resolved or rough support and unknown voxels that straddle a translated touchdown plane. The existing suite already covers an occupied voxel straddling the support plane on an aligned grid. The 0.15 m test sphere, transition cylinder, support limits and staging heights need hardware evidence before physical use. Real map provenance, morphing geometry, rotor clearance, dynamics and stability remain open. [WALK tests](test/test_walk_graph.py) · [FLY tests](test/test_fly_validation.py) · [Transition tests](test/test_transition_validation.py)

## Reproduction commands

Run the following from WSL. Generated outputs go into the repository's ignored pytest cache.

```bash
cd /home/amr/projects/m4_graph_generation
git rev-parse --show-toplevel HEAD 'stage-0-baseline^{}'
git log -6 --format='%H %s'
GIT_OPTIONAL_LOCKS=0 git status --short --branch
git diff --exit-code stage-0-baseline HEAD -- golden/
(cd golden && sha256sum -c SHA256SUMS)
git diff -- .vscode/settings.json

env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python --version
env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python -m pip list --format=freeze
env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python -m pip check
cat .venv/pyvenv.cfg

env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -ra test/ --basetemp=.pytest_cache/pre_stage4/current-tests
```

<details>
<summary>Historical suites and artifact comparisons</summary>

```bash
project=$PWD
audit="$project/.pytest_cache/pre_stage4"
mkdir -p "$audit/mpl" "$audit/historic"
for entry in stage0:80ca840 stage1:2029873 stage2:faefca1 stage21:f9b1477 stage3a:580ef3f; do
    IFS=: read -r label revision <<< "$entry"
    snapshot="$audit/historic/$label"
    mkdir -p "$snapshot"
    git archive "$revision" | tar -xf - -C "$snapshot"
    (
        cd "$snapshot"
        env -i HOME=/home/amr PATH=/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1 \
          "$project/.venv/bin/python" -c 'import m4_planning_core; print(m4_planning_core.__file__)'
        env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR="$audit/mpl" \
          "$project/.venv/bin/python" -m pytest -q test/ --basetemp="$audit/$label-tests"
    )
done

source="$audit/historic-stage2-render"
mkdir -p "$source" "$audit/mpl-stage2"
git archive faefca1 | tar -xf - -C "$source"
(
    cd "$source"
    code=0
    env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR="$audit/mpl-stage2" \
      "$project/.venv/bin/python" -m scripts.generate_stage2_artifacts --output-dir "$audit/stage2-old" || code=$?
    test "$code" -eq 1
)
diff -qr "$source/artifacts/stage_2" "$audit/stage2-old"

mkdir -p "$audit/mpl-current"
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

### Exact WALK blocker reproduction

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
    point = (1.5, 1.5)
    state = builder.check_state(world, *point)
    oracle = check_point(space, point, 0.5)
    graph = builder.build(world)
    print(code, "WALK:", state, "oracle:", oracle, "node 4 emitted:", any(n.id == 4 for n in graph.nodes))
    assert state.valid and not oracle.valid and any(n.id == 4 for n in graph.nodes)

geometry = GridGeometry(2, 2, 1, -1, 0)
world = WorldModel(geometry, [[0, 0], [0, 0]], [[0, 0], [0, 0]])
x = math.nextafter(1.0, -math.inf)
assert x < 1.0
print("translated point:", (x, 0.5), "looked up cell:", geometry.xy_to_cell(x, 0.5))
assert geometry.xy_to_cell(x, 0.5) == (0, 2)
try:
    DeterministicWalkBuilder(WalkBuildConfig(0, 0, 0, 1)).check_state(world, x, 0.5)
except IndexError as exc:
    print("WALK validation raised:", repr(exc))
else:
    raise AssertionError("expected upper-face rounding failure")
PY
```

Both assertions in the first loop demonstrate false accepts in the current code. The second example prints `IndexError('index 2 is out of bounds for axis 1 with size 2')`. After correction, replace these checks with regressions requiring rejection at stationary obstacle or unknown contact and a valid last-column lookup for the interior point.
