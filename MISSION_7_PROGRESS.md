# Mission 7 completion report

The amendment requires nine combinations using Fixed H4, adaptive ground Halton Radius and adaptive ground Halton Backfill crossed with adaptive flight lattice, Halton Radius and Halton Backfill. The preflight manifest records all nine, the exact approved settings, and the SHA-256 hashes of the Mission 3B, 5 and 6 selections. The transition setting is 0.55 m tile width, 0.625 m above support to flight-center stage, 0.75 m staging attachment radius and four staging candidates. The frozen physical recipes are unchanged. [Preflight manifest](artifacts/mission_7/preflight_manifest.json)

## Development evidence

All three ground candidates were composed with adaptive flight Halton Backfill at seed 43. The existing bridge's initially censored air crossing and revealed snapshot were used. The fresh native flight graph and its independent audit were shared across the three ground candidates on each snapshot. Independent composition and attachment checks recorded zero findings. The initially unobserved crossing stayed closed, and all three combinations reached the revealed feasible query.

All six incremental versus fresh pairs had identical normalized combined graphs, native graph contents, flight valid mask and shape calibration, resolved flight settings and diagnostic query results. Stable pose and incident edge IDs were checked. Each unchanged-map update preserved its graph revision. A rejected frame change left no current publication for that revision. The adaptive flight Backfill target changed from 38 to 46 samples and its resolved radius fell from 1.089825 to 1.005884 m.

The durable ledger records 26 attempted operations. One attempt stopped during invalid-input construction because the test had changed the ground frame while retaining airspace in the old frame. The runner corrected the bad input and reconstructed one maintainer to rerun the publication probe. The 23 completed graph, composition and no-op operations were reused. Both recovery operations are in the same ledger. This was a preflight harness correction. No graph builder, physical assumption or frozen recipe was changed. [Verification](artifacts/mission_7/preflight_verification.json) · [Raw records](artifacts/mission_7/preflight.jsonl) · [Operation ledger](artifacts/mission_7/operations.jsonl)

Reproduce the preflight from the repository using a fresh output directory.

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python -m scripts.preflight_mission7 --output /tmp/m4-mission7-development-preflight
~~~

## Held-out completion

The owner approved the evaluation schedule. A–I completed the shared factorial evaluation on all 39 held-out fixtures. The single adaptive MM-PRM candidate J was frozen from the approved uniform radius recipes and the original M4 formulation before opening the held-out runs. J then ran through the same protocol. [Frozen campaign plan](artifacts/mission_7/frozen_plan.json)

Part A used 360 timed operations plus the 26 preserved preflight attempts. Part B used 105. The two phases recorded zero independent safety findings and matched fresh regeneration on all 60 replay pairs. J reached 7 of 8 feasible flight-only roadmap slots. Its single missed corridor had a verified direct alternative. All nine Part A combinations reached every feasible paired slot. The evaluation keeps misses and Pareto trade-offs available for the owner and external reviewer. The relevant regression passed 270 tests. [Verification transcript](artifacts/mission_7/verification_transcript.txt) · [Consolidated results](MISSION_7_COMPARISON.md)

The held-out work used one fixed-frame six-snapshot replay and selected cold/peak probes. All performance measurements are synthetic WSL results. No final algorithm was selected, and Mission 8 has not begun.
