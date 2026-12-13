# Stage 9.2 — Heading-aware WALK state lattice

The new directed lattice builds on the existing deterministic cell-centre sampler and the Stage 9.1 validators. It supports four cardinal headings or eight headings with diagonals. The position-only lattice uses the same sampler and retains its original edge construction.

## State and motion rules

Every valid physical position gets one WALK state per heading. Yaw increases from +X toward +Y. Node IDs are the original position ID multiplied by H plus the heading index. The next position in a forward action is one configured stride along the current heading's grid offset. The destination uses the same heading, and the existing conservative diagonal corner rule applies. Each forward action passes the Stage 9.1 alignment, height, and continuous swept-footprint checks.

Rotation edges connect adjacent heading bins at the same XYZ, in each validated direction, including wraparound. Each records its signed turn angle separately from translation distance. Rotation uses the existing circular footprint and remains a provisional simulation capability.

Start links lead from the supplied pose into the graph, while goal links lead from the graph to the supplied pose. An off-grid link must pass forward validation at unchanged yaw within the attachment distance. At an identical pose the endpoint aliases the existing state. At identical XYZ with a yaw between bins, an explicit validated rotation within one bin step can attach the endpoint. Unattachable poses produce empty link sets. The smoke route witness counts each lattice action, including a turn, as a step. It uses no distance-only shortcut or physical cost model.

[Builder and attachments](m4_planning_core/heading_lattice.py) · [Shared sampler](m4_planning_core/walk_graph.py) · [Independent tests](test/test_heading_lattice.py)

## Six-build smoke test

The legacy flat open, doorway, and narrow-corridor fixtures supplied map geometry and provisional WALK limits. The smoke test used strides of **2, 5, and 1** cells, respectively. Within each room, H=4 and H=8 used the same grid positions, pose queries and 0.55 m attachment cap. The open-room query requires a heading change. Its H=4 witness made ten lattice translations and one turn, while H=8 made five diagonal translations and two turns. Each witness also uses its validated endpoint links. The corridor supports only axial translation at this stride, so adding diagonal headings did not increase the forward edge count.

| Room | H | Physical positions | Heading states | Forward edges | Rotation edges | Reachable | Build (ms) | Violations |
| --- | ---: | ---: | ---: | ---: | ---: | --- | ---: | ---: |
| Open | 4 | 49 | 196 | 168 | 392 | Yes | 84.0 | 0 |
| Open | 8 | 49 | 392 | 312 | 784 | Yes | 172.3 | 0 |
| Doorway | 4 | 73 | 292 | 240 | 584 | Yes | 285.1 | 0 |
| Doorway | 8 | 73 | 584 | 432 | 1,168 | Yes | 587.6 | 0 |
| Narrow corridor | 4 | 14 | 56 | 26 | 112 | Yes | 13.0 | 0 |
| Narrow corridor | 8 | 14 | 112 | 26 | 224 | Yes | 16.5 | 0 |

Build times exclude audit, attachment search, route search and plotting. They are single WSL smoke measurements. The independent audit used analytic fixture geometry and dot/cross products to check 1,632 states, 1,204 translations, 3,264 rotations, and the emitted query links. It checked signed turn angles and translation distance features. This verifies the emitted actions in these flat fixtures and does not establish comparative performance or a measured turning capability.

[Smoke runner](scripts/smoke_stage9_2.py) · [Summary CSV](artifacts/stage_9_2_heading_lattice/summary.csv) · [Six route visualizations](artifacts/stage_9_2_heading_lattice/heading_routes.png)

## Regression and reproduction

The new tests checked exact cardinal and diagonal edge counts on a hand-built grid, corner-cut prevention, independent rejection of a deliberately wrong heading, directional attachments, and explicit turns. The new and focused legacy suites reported **109 passed in 8.22 s**. Freshly regenerated historical WALK golden files, including images, matched byte for byte. The six historical checksums also passed.

```bash
cd /home/amr/projects/m4_graph_generation
export MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
timeout 35s .venv/bin/python -m pytest -q -p no:cacheprovider \
  test/test_heading_lattice.py test/test_heading_validation.py \
  test/test_walk_graph.py test/test_stage6_support_gate.py
timeout 30s .venv/bin/python -m scripts.smoke_stage9_2 --output-dir "$out/smoke"
timeout 35s .venv/bin/python -m scripts.generate_walk_golden --output-dir "$out/golden"
diff -qr golden "$out/golden"
(cd golden && sha256sum -c SHA256SUMS)
```

## Remaining roadmap work

Heading-aware sampled roadmaps and matched lattice-versus-PRM comparisons belong to later stages. The current lattice still uses a circular footprint and provisional rotation. Backward motion, additional heading counts, incremental generation, and broader benchmarks were outside this milestone.
