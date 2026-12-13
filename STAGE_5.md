# Stage 5 multimodal sampling smoke comparison

**GO for Stage 6 under the stated synthetic geometry and sampled ground-support assumptions.** Uniform Random and scrambled Halton now build complete multimodal PRMs. All 27 smoke builds passed independent geometric checks with zero false accepts. This run checks functionality and reproducibility.

## Methods and shared settings

Uniform Random uses NumPy's seeded generator to draw fixed-size sets of 2D WALK and 3D FLY candidates. Halton uses `scipy.stats.qmc.Halton` with scrambling enabled. Both scale their unit-cube points to the metric map bounds, check each candidate, keep the original attempt trace, and deduplicate valid positions. Separate WALK and FLY streams come from children 0 and 1 of `SeedSequence(seed)`. The smoke seed is **7** and the budgets are **80 WALK attempts and 96 FLY attempts**. FLY-capability gating skips flight sampling on ground-only maps, and rejected samples are never replaced. [NumPy seed streams](https://numpy.org/doc/stable/reference/random/parallel.html#seedsequence-spawning) · [SciPy Halton](https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.qmc.Halton.html)

Each PRM uses the shared spatial hash with a **0.80 m WALK radius** and **1.10 m FLY radius**, measured in XYZ. Every proposed direction goes through the same production WALK or FLY motion validator used by the lattice. All three share the FLY roadmap, vertical staging policy, independent TAKEOFF and LAND decisions, directed graph and snapshot export. The synthetic flight radius is **0.15 m** and staging is **0.90 m above the observed WALK surface**. Staging positions join the FLY graph through validated radius neighbours. Staging additions are counted separately from sampled FLY nodes. [PRM implementation](m4_planning_core/prm.py) · [Shared assembly](m4_planning_core/multimodal.py)

Lattice attempts come from the fixture's WALK stride and **0.80 m FLY spacing**. Its WALK neighbour rule still uses adjacent lattice offsets and corner checks. In this smoke run the PRMs have equal requested attempt budgets and shared motion settings. The lattice's attempt counts differ, and rejection and staging produce different final graph sizes. Configurable attempt counts and separate accepted-node statistics support a later comparison at approximately equal accepted sizes.

### Shared WALK correction

The pre-Stage-4 audit's off-centre counterexample was reproduced. A short crossing through a **0.20 m** raised grid cell passed the **0.05 m** step limit because the regular poses missed that cell. This matters once the samplers use arbitrary XY endpoints. The common WALK validator now enumerates centreline cell-face crossings and checks the height in every intervening cell interval, in addition to the existing sampled support and continuous swept-clearance checks. The regression verifies rejection in both directions and acceptance with a **0.25 m** step limit. All historical output comparisons below still pass. [WALK motion](m4_planning_core/walk_graph.py) · [Regression](test/test_prm.py)

## Measured smoke results

The solid-wall diagnostic finds the nearest accepted WALK node within **0.55 m** of each fixed anchor, without using reachability to choose those nodes. All three graphs had **two weak WALK components and one weak FLY component**. WALK-only reachability failed for each selected pair, and the directed multimodal test found a route using TAKEOFF, FLY and LAND. The chosen PRM endpoints differ from the lattice endpoints. The audit records the exact coordinates and edge IDs.

| Solid-wall method | Attempts WALK / FLY | Valid sampled WALK / FLY | Added staging | Final nodes | Directed edges WALK / FLY / TAKEOFF / LAND | Total edges | Build time |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Lattice | 16 / 100 | 16 / 95 | 6 | 117 | 64 / 558 / 6 / 6 | 634 | 0.052 s |
| Uniform Random | 80 / 96 | 63 / 72 | 50 | 185 | 444 / 1,698 / 50 / 50 | 2,242 | 0.232 s |
| Halton | 80 / 96 | 63 / 67 | 50 | 180 | 384 / 1,644 / 50 / 50 | 2,128 | 0.174 s |

Build times are single local measurements with graph generation only. Audit, rendering and snapshot I/O are excluded. A separate solid-wall check using **8 WALK and 4 FLY attempts** at seed 7 produced 17 nodes and 28 edges for Uniform Random and 13 nodes and 14 edges for Halton. Neither low-budget graph contained a WALK sample in the start region, so the route test was unavailable. [Measured timing data](artifacts/stage_5/smoke_timings.json)

Each entry below shows **WALK/FLY nodes · total directed edges**. The audit JSON gives all four edge counts, separate attempts and rejections, staging counts, weak components, graph size and exact settings for every run.

| Other room | Lattice | Uniform Random | Halton |
| --- | ---: | ---: | ---: |
| Empty | 9/109 · 742 | 70/139 · 3,076 | 68/135 · 2,998 |
| Overhead | 6/81 · 428 | 64/102 · 1,858 | 65/100 · 1,844 |
| Unknown airspace | 9/108 · 660 | 70/121 · 2,344 | 68/115 · 2,172 |
| Ground only | 31/0 · 150 | 66/0 · 314 | 66/0 · 244 |
| Asymmetric pad, 0.05 m voxels | 9/103 · 641 | 67/118 · 2,028 | 65/116 · 2,094 |
| Asymmetric pad, 0.50 m voxels | 9/88 · 478 | 67/105 · 1,652 | 65/97 · 1,526 |
| Narrow corridor | 14/94 · 724 | 8/66 · 494 | 8/62 · 430 |
| Disconnected ground | 8/103 · 616 | 51/119 · 1,908 | 52/118 · 2,040 |

Both PRMs connected the two solid-wall sides through flight, rejected FLY movements through the unknown slab, and emitted one-way transitions in the asymmetric fixture. The narrow corridor had three weak WALK components for Uniform Random and two for Halton at these budgets. Both PRMs had one weak FLY component there. Coarser voxels reduced usable staging positions and FLY links in the asymmetric fixture.

## Independent audit and preservation

The oracle checks actual graph nodes and edges against the original analytic shapes, using the separate Stage 3B analytic transition model for the vertical transitions. It also checks directed modes, lengths, signed height changes and adjacency, and compares the spatial hash to brute-force radius neighbours. The geometric oracle does not call production validators. The flat synthetic rooms exercise collision clearance and topology. Real ground support remains sampled, and actual M4 dimensions and dynamics remain unconfirmed.

There were **zero false accepts** across all 27 builds. Conservative false rejects counted **21 lattice**, **90 Uniform Random** and **82 Halton** candidate or direction checks. Most occurred in the coarse-pad map. Sample, staging-position and transition trials are counted separately, so a rejected staging point can also cause a rejected direction. These totals use different candidate populations. [Independent audit and exact test settings](artifacts/stage_5/multimodal_audit.json)

All **429 tests passed**, including **394 previous tests and 35 new tests**, with zero failures or skips and three existing Matplotlib warnings. The tests cover distinct seeds and budgets, zero attempts and zero accepted nodes, duplicate sampling, no FLY evidence, the off-centre step, and reproducible snapshot round trips. Rebuilding with identical inputs gives byte-identical graph snapshots, audit JSON and figures. The timing JSON records observations from a single run. The Stage 4 outputs, the earlier audit outputs and all six golden checksums were preserved. Tests ran with CPython **3.12.16**, NumPy **2.5.5** and SciPy **1.18.0**.

## Files and reproduction

Added `m4_planning_core/prm.py`, `m4_planning_core/stage5_fixtures.py`, `scripts/audit_stage5_prm.py`, `test/test_prm.py`, this report and `artifacts/stage_5/`. Edited the shared multimodal assembly and snapshot code, the WALK motion validator, the Stage 4 audit's candidate-policy hook, `README.md`, and the project and lock dependency files.

From `/home/amr/projects/m4_graph_generation` in WSL:

```bash
.venv/bin/python -m pip install -r requirements-lock.txt
.venv/bin/python -m pip install --no-deps -e .
env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/matplotlib \
  .venv/bin/python -m pytest -ra test/ --basetemp=.pytest_cache/stage5-final
env -i HOME=/home/amr PATH=/usr/bin:/bin .venv/bin/python -m pip check

env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/stage5-matplotlib \
  .venv/bin/python -m scripts.audit_stage5_prm
regen=$(mktemp -d .pytest_cache/stage5-regen.XXXXXX)
env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/stage5-matplotlib \
  .venv/bin/python -m scripts.audit_stage5_prm --output-dir "$regen"
diff -qr --exclude=smoke_timings.json artifacts/stage_5 "$regen"

env -i HOME=/home/amr PATH=/usr/bin:/bin MPLBACKEND=Agg MPLCONFIGDIR=.pytest_cache/stage4-matplotlib \
  .venv/bin/python -m scripts.audit_stage4_multimodal --output-dir .pytest_cache/stage5/stage4
diff -qr artifacts/stage_4 .pytest_cache/stage5/stage4
git diff --exit-code stage-0-baseline -- golden/
(cd golden && sha256sum -c SHA256SUMS)
```

The CLI accepts `--seed`, `--walk-attempts`, `--fly-attempts` and `--output-dir`. Use a different output directory when exploring budgets. The diagnostic traversal is confined to the audit script.

[Uniform graph](artifacts/stage_5/uniform_random_graph.json) · [Halton graph](artifacts/stage_5/halton_graph.json) · [Node distribution](artifacts/stage_5/node_distribution.png) · [Uniform plan](artifacts/stage_5/uniform_random_plan.png) · [Uniform 3D](artifacts/stage_5/uniform_random_3d.png) · [Halton plan](artifacts/stage_5/halton_plan.png) · [Halton 3D](artifacts/stage_5/halton_3d.png)
