# Stage 6 safety gate and comparison status

**NO-GO for Stage 7.** The prerequisite independent audit found a new WALK support false accept. The three-method benchmark stopped before the pilot, and no algorithm was selected. The production graph builders, validators and schemas remain at Stage 5 commit `ccaca18b2fb6e29e7e8504d07960dc6969c1e3e6`.

## Independent WALK checks

The audit uses a synthetic 3 × 3 ground map with 1 m cells. The default footprint radius is 0.01 m, the step and within-footprint support variation limits are 0.05 m, and the test patch is the centre cell. The raised variant of the patch is 0.20 m above the rest of the ground. These are test assumptions. Eight geometries or configurations were checked in both directions, at origins (0, 0) and (−4, 3), for 32 directed checks. The oracle uses independent analytic segment-to-box distance, endpoint distances to the map boundary, and the stated fixture limits.

| Case | Independent expectation | Production outcome | Checks |
|---|---|---|---:|
| Short centreline crossing of a 0.20 m step under the 0.05 m limit | Reject | Reject | 4 |
| Same crossing with a 0.25 m step limit and permissive footprint support | Accept | Accept | 4 |
| Short lateral overlap with unknown ground | Reject | Reject | 4 |
| Short lateral overlap with missing elevation | Reject | Reject | 4 |
| Short lateral overlap with the raised cell | Reject | **Accept** | 4 |
| Same lateral pass with a 0.005 m footprint | Accept | Accept | 4 |
| Footprint 10 nm inside the map boundary | Accept | Accept | 4 |
| Footprint 10 nm outside the map boundary | Reject | Reject | 4 |

**Four false accepts, zero false rejects.** The four failures reproduce one geometric counterexample under reversal and translation. The Stage 5 centreline step correction passed its adversarial checks. The unknown and missing-elevation variants confirm that continuous unavailable-cell clearance covers those hazards in this fixture.

## Reproduction and cause

At origin (0, 0), keep all cells free and at zero height except the centre cell, whose height is 0.20 m. Check the WALK motion from **(0.40, 1.59, 0)** to **(1.59, 0.40, 0)**, with a **0.01 m** footprint radius and **0.05 m** limits for step and simultaneous footprint support variation.

The line has `x + y = 1.99` and passes the centre cell's corner at **0.0070710678 m**. The footprint overlaps the raised patch for approximately **0.014142 m** of the movement, while it also overlaps the flat terrain. Within-footprint elevation variation there is **0.20 m**. Both endpoint states are valid. The production motion checks eight stationary poses at a spacing of about **0.2404 m**, and the closest checked pose is **0.09 m** from the patch. The swept-clearance check skips known-free cells with finite elevation. The centreline step check sees only flat terrain. This leaves the lateral support violation between pose checks.

The counterexample is within the existing raster model, with a clearance gap of about 0.00293 m between the footprint radius and the closest centreline distance. It requires neither sub-cell terrain geometry nor rounding at a contact threshold. Any of the three generators using this validator can inherit the failure if it proposes a motion of this kind. The gate does not establish how often any generator proposes one.

Before reopening the comparison, verify the support variation of all cells touched simultaneously by the moving footprint. A continuous approach can compute contact intervals between the moving disk and the relevant cell boxes, then evaluate the active height range at interval events, including contacts. The existing continuous unavailable-cell and centreline step checks should also remain covered. Any grid-based check is limited to the map's represented terrain and the synthetic envelope.

## Experiment and preservation status

The pre-benchmark gate ran independently of the graph generators. No pilot or benchmark builds were launched, so there are no benchmark room, budget or seed results for graph size, coverage, connectivity, routes, timing, memory, stretch or statistical uncertainty. The requested comparison framework, tables and representative graph visualizations are deferred pending a passing gate. The Stage 5 smoke results remain historical.

The full suite collected 461 tests. It reported **457 passed, 4 expected failures and 3 existing Matplotlib warnings in 36.49 seconds**. The 32 new test cases comprise 28 passes and four expected failures that reproduce the open blocker. The standalone audit itself returns failure while the blocker is present.

The checked-in audit JSON reproduced byte for byte on rerun. The six Stage 0 golden checksums passed, and the historical artifacts and production sources have no changes from Stage 5. Existing editor changes and the untracked pre-Stage-4 report remain outside the Stage 6 commit.

From `/home/amr/projects/m4_graph_generation` in the existing standalone Python environment:

```bash
# Exit status 1 is expected while the blocker is open.
.venv/bin/python -m scripts.audit_stage6_support
env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -ra test/ --basetemp=.pytest_cache/stage6-final
git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
```

[Machine-readable gate results](artifacts/stage_6/walk_support_gate.json) · [Automated test log](artifacts/stage_6/pytest.txt)
