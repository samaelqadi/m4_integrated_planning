# Final algorithm decision

The project owner has closed algorithm selection. **F is the default**, **I is the resource-efficient alternative**, and **A is the validation baseline**. Choose one profile explicitly for an instance. The closure specifies the default for integration and adds no runtime switching or simultaneous execution.

| Role | Ground | Flight |
|---|---|---|
| F, default | Adaptive heading-aware Halton Radius. Spacing 0.35 m, target degree 12, radius cap 1.30 m, attempt ceiling 384, no K or B. | Adaptive Halton Backfill. Spacing 0.65 m, target degree 8, radius cap 1.35 m, attempt ceiling 384, K=6, B=12, shape model. |
| I, resource-efficient alternative | Adaptive heading-aware Halton Backfill. Spacing 0.35 m, target degree 12, radius cap 1.30 m, attempt ceiling 384, K=9 and B=18. | Same approved flight profile as F. |
| A, validation baseline | Fixed H4 with one-cell stride and four cardinal yaw states. | Adaptive 3D lattice with 0.50 m spacing cap, 1.25 usable-height multiplier, and radius-to-spacing ratio 1.75. |

All use 0.55 m transition tiles, 0.625 m vertical staging height above ground support, 0.75 m staging attachment radius and at most four staging candidates per pad, checked in each direction. The reviewed profile manifest retains those values and the existing physical constraints. [Machine-readable profiles](final_profiles.json) · [Physical constraints](evidence/physical_constraints.json)

All three reached 28/28 ground, 8/8 flight and 6/6 required-transition paired slots. On matched ground queries I added a median 0.036 m, 0.738 radians of total rotation and four actions relative to F's distance-first path. The six matched multimodal distance-first comparisons had zero median paired difference. F and I use identical flight profiles. Their static single-mode flight evidence shares the same native components. [Paired paths](evidence/selected_paired_routes.csv)

| Replay profile | Changed-frame wall median / p95 / worst | Retained memory median |
|---|---:|---:|
| F | 202 / 717 / 801 ms | 16.49 MiB |
| I | 191 / 796 / 893 ms | 13.34 MiB |
| A | 564 / 727 / 727 ms | 27.75 MiB |

Each replay distribution has four changed frames. I retained about 19% less memory than F. The measured tail values are descriptive of this replay. A preserves a deterministic ground construction and the approved air lattice for validation. [Replay evidence](evidence/selected_replay_comparison.csv)
