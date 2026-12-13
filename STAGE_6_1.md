# Stage 6.1 continuous WALK ground support

**GO to resume Stage 6 experiments.** The updated independent support gate found zero false accepts and zero false rejects in 64 directed checks. The three existing builders still share the WALK validator. This stage ends at correctness verification.

## Reproduction and root cause

Before editing production code, the Stage 6 audit reproduced **32 checks, 4 false accepts and 0 false rejects**. On a 1 m grid, the movement from (0.40, 1.59, 0) to (1.59, 0.40, 0) stays on flat terrain along its centreline. A 0.01 m footprint comes within 0.0070710678 m of the corner of the free, 0.20 m raised centre cell. For about 0.014142 m of travel, the footprint touches both the raised cell and the flat ground, exceeding the 0.05 m local support limit. The same false accept occurred in reverse and at the translated origin (−4, 3).

`DeterministicWalkBuilder.check_motion` checked support only at stationary poses. Its closest pose was 0.09 m from the raised cell. The Stage 5 centreline check saw only flat ground, and the old swept-clearance check excluded cells marked free with finite elevation, regardless of height.

## Continuous check

`_check_swept_support` considers the cells in the segment's bounding box expanded by the configured footprint radius. The disk contacts a closed cell exactly where its centre lies in the cell expanded by that disk. The expanded cell is convex and can be covered exactly by two rectangular strips and four corner disks. The code clips the path to the strips, solves its intersection with the corner disks, and takes the union as one closed distance interval per contacted cell.

The event sweep maintains the heights of cells in contact at each distance. Entries at a shared distance precede exits, so instant contacts count. Between events the set is constant. The active height range can grow only at an entry. A range above the configured limit rejects the motion. Heights touched at different times never contribute to the same range, so gradual terrain remains traversable when the local support and step rules allow it.

The contact calculation rounds outward by at least 1 nm, scaling the allowance for large coordinates, consistent with stationary cell-contact checks. A true clearance inside that allowance can be rejected conservatively. The endpoint footprint rule still controls the map boundary, and convexity gives the same bound throughout a straight movement. The code rejects occupied, unknown, and missing-elevation cells on swept contact. It retains the prior sampled and centreline step checks and the existing slope calculation.

## Verification

| Independent check | Cases | False accepts | False rejects |
|---|---:|---:|---:|
| Original Stage 6 support gate, after correction | 32 | 0 | 0 |
| Added single-cell and gradual terrain cases | 32 | 0 | 0 |
| Stage 2.1 ground graph audit | 10 builds | 0 | 28 |
| Stage 5 lattice graph audit | 9 builds | 0 | 21 |
| Stage 5 Uniform Random graph audit | 9 builds | 0 | 90 |
| Stage 5 Halton graph audit | 9 builds | 0 | 82 |

The gate uses the independent analytic segment-to-box distance for the single-cell cases and a band-width calculation for the staircase. The production validator supplies the decision being evaluated. Tests cover corner and face contact, equal and excessive height variation, two grid resolutions, multiple footprint radii, map boundaries, unsupported cells, reversed motions and translated maps. The staircase cases confirm that local height variation is distinct from the total climb. Builder integration covers the lattice and off-grid candidates for both PRMs, verifying that the corresponding directed links are withheld under the restrictive limit and present under the permissive limit.

The full suite reported **499 passed, zero failures, skips or expected failures**, and three existing Matplotlib warnings in 41.65 seconds. The original four regressions now pass normally. The suite includes 38 additional cases compared with Stage 6, comprising 32 added terrain cases and six builder integration cases.

All six historical golden checksums passed, and a fresh golden generation matched the historical directory byte for byte. The Stage 2.1 audit and graphs, pre-Stage-4 WALK safety audit, Stage 3A FLY audit, Stage 3B TAKEOFF/LAND audit and figures, and Stage 4 lattice outputs reproduced byte for byte. Stage 5 snapshots, figures, and independent audit also matched byte for byte. Its per-method conservative false-reject counts are unchanged. The Stage 5 timing file is a fresh measurement and was excluded from the byte comparison. The corrected behavior changes links in the new adversarial tests, while the regenerated historical cases retain their previous outputs.

These results cover the grid's represented elevations, the circular footprint, and the defined synthetic environments. Within-cell terrain, real foot placements and traction are outside the model.

## Files and reproduction

- `m4_planning_core/walk_graph.py` implements the swept support check.
- `scripts/audit_stage6_support.py` extends the independent gate and saves results separately from Stage 6.
- `test/test_stage6_support_gate.py` converts the four expected failures to ordinary regressions and adds focused and builder-level coverage.
- `artifacts/stage_6_1/` contains the reproducible gate JSON and full test log.

Run from `/home/amr/projects/m4_graph_generation` with the standalone project environment.

```bash
export MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/matplotlib
.venv/bin/python -m scripts.audit_stage6_support
.venv/bin/python -m pytest -ra test/ --basetemp=.pytest_cache/stage61-final
out=.pytest_cache/stage61-regen
mkdir -p "$out"
.venv/bin/python -m scripts.audit_stage6_support --output "$out/walk_support_gate.json"
cmp artifacts/stage_6_1/walk_support_gate.json "$out/walk_support_gate.json"
.venv/bin/python -m scripts.generate_stage2_artifacts --output-dir "$out/stage2_1" --graph-room disconnected
.venv/bin/python -m scripts.audit_pre_stage4_walk --output "$out/pre_stage4.json"
.venv/bin/python -m scripts.audit_stage3a_fly --output "$out/fly_clearance_audit.json"
.venv/bin/python -m scripts.audit_stage3b_transitions --output-dir "$out/stage3b"
.venv/bin/python -m scripts.audit_stage4_multimodal --output-dir "$out/stage4"
.venv/bin/python -m scripts.audit_stage5_prm --output-dir "$out/stage5"
.venv/bin/python -m scripts.generate_walk_golden --output-dir "$out/golden"
diff -qr artifacts/stage_2_1 "$out/stage2_1"
cmp artifacts/pre_stage4_walk/geometry_audit.json "$out/pre_stage4.json"
cmp artifacts/stage_3a/fly_clearance_audit.json "$out/fly_clearance_audit.json"
diff -qr artifacts/stage_3b "$out/stage3b"
diff -qr artifacts/stage_4 "$out/stage4"
diff -qr --exclude=smoke_timings.json artifacts/stage_5 "$out/stage5"
diff -qr golden "$out/golden"
git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
git log -1 --format=%H -- STAGE_6_1.md
```

[Independent gate results](artifacts/stage_6_1/walk_support_gate.json) · [Full test log](artifacts/stage_6_1/pytest.txt)
