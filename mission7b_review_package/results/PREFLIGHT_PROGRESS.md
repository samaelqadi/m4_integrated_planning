# Mission 7 development checkpoint

The amendment requires nine combinations using Fixed H4, adaptive ground Halton Radius and adaptive ground Halton Backfill crossed with adaptive flight lattice, Halton Radius and Halton Backfill. The preflight manifest records all nine, the exact approved settings, and the SHA-256 hashes of the Mission 3B, 5 and 6 selections. The transition setting is 0.55 m tile width, 0.625 m above support to flight-center stage, 0.75 m staging attachment radius and four staging candidates. The frozen physical recipes are unchanged. [Preflight manifest](preflight_manifest.json)

## Development evidence

All three ground candidates were composed with adaptive flight Halton Backfill at seed 43. The existing bridge's initially censored air crossing and revealed snapshot were used. The fresh native flight graph and its independent audit were shared across the three ground candidates on each snapshot. Independent composition and attachment checks recorded zero findings. The initially unobserved crossing stayed closed, and all three combinations reached the revealed feasible query.

All six incremental versus fresh pairs had identical normalized combined graphs, native graph contents, flight valid mask and shape calibration, resolved flight settings and diagnostic query results. Stable pose and incident edge IDs were checked. Each unchanged-map update preserved its graph revision. A rejected frame change left no current publication for that revision. The adaptive flight Backfill target changed from 38 to 46 samples and its resolved radius fell from 1.089825 to 1.005884 m.

The durable ledger records 26 attempted operations. One attempt stopped during invalid-input construction because the test had changed the ground frame while retaining airspace in the old frame. The runner corrected the bad input and reconstructed one maintainer to rerun the publication probe. The 23 completed graph, composition and no-op operations were reused. Both recovery operations are in the same ledger. This was a preflight harness correction. No graph builder, physical assumption or frozen recipe was changed. [Verification](preflight_verification.json) · [Raw records](preflight.jsonl) · [Operation ledger](../../artifacts/mission_7/operations.jsonl)

Reproduce the preflight from the repository using a fresh output directory.

~~~bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv/bin/python -m scripts.preflight_mission7 --output /tmp/m4-mission7-development-preflight
~~~

## Proposed evaluation budget awaiting scope confirmation

The published Mission 1 inventory lists 39 held-out snapshots. Its public metadata gives 30 ground-only, six air-only and three cross-mode fixtures. No held-out snapshots or route outcomes were opened. With two paired static seed slots and one seed alias for each deterministic native lattice, the conservative static estimate is 261 operations.

| Provisional phase | Operations | Counting basis |
|---|---:|---|
| Development preflight, actual | 26 | Includes the failed-input attempt and its recovery |
| Ground-only static | 150 | 30 × five unique native ground builds |
| Flight-only static | 30 | Six × five unique native flight builds |
| Cross-mode static | 81 | Three × (ten native builds + 17 unique compositions) |
| Identical six-frame replay, one paired seed | 54 | Nine combinations × six incremental updates |
| Additional replay references | 39 | Two changed snapshots × (six native builds + nine compositions), plus nine recompositions after a single-layer restoration |
| Predetermined independent cold and peak runs | 18 | Three diagonal combinations × two measurement scopes × three build stages |
| **Total** | **398** | Includes preflight, before unexpected retries |

The static estimate assumes mode-specific evaluation on single-mode fixtures. Cross-mode rows retain all nine combinations. Calibration and native graph reuse require identical dependency inputs. Full clearance and invariant validation still apply to each composition and route, with full physical and observed dependencies checked before reuse. Deterministic seed aliases will be reported without independent sample credit. Cold latency and peak traces are separate from shared assembly. The replay estimate assumes the static reference is reusable for the unchanged revealed snapshot, its restoration, and its no-op. Altered snapshots would independently verify adaptation to both revealed ground area and valid flight volume, with new obstacle and elevation changes included.

The original Mission 7 brief referenced by the amendment has not been recovered. The table is a draft, and the held-out evaluation schedule and methodology have not been frozen. Confirm the amendment is the complete specification or provide the original brief before opening the held-out evaluation. No final algorithm recommendation is based on this preflight.
