# Scalability assessment

## What the saved runs demonstrate

In the held-out F native builds, the largest tested valid ground area was 20.1875 m² (target 165) and the largest flight volume was 50.46875 m³ (target 184). No static native PRM fell short of its accepted-position target. F's largest resolved budgets were 314 ground and 303 flight. The largest actual draw counts were 206 and 238, respectively. These are maxima across each mode's own observed test set.

During the F reveal, the ground radius fell from 0.81244 to 0.77243 m and the flight radius from 1.01789 to 0.96671 m as the targets rose. The shelf and floor-change step rechecked 92 ground motions, reused 1,080 air/transition verdicts and made 82 new air/transition verdicts. When only the floor was restored, flight graph and calibration reuse were recorded and 14 new air/transition verdicts sufficed alongside 572 reused verdicts. All six F replay graphs and resolved settings matched fresh normalized regeneration. A and I also matched their six references. Across all ten algorithms 60 pairs matched, with stable IDs and ten revision-preserving no-ops. [Selected progressive measurements](evidence/selected_progressive_expansion.csv) · [Replay and work journal](evidence/selected_replay.jsonl)

## The 384-attempt ceiling

Let S be the valid projected ground area or valid air volume and s the frozen spacing. Requiring N=ceil(S/s^d) means attaining the target is impossible beyond 384×s^d even with 100% distinct acceptance. That is **47.04 m²** for 0.35 m ground spacing and **105.456 m³** for 0.65 m air spacing.

At 60 m² the ground target is 490, so at least 106 positions are missing even at perfect acceptance. At 120 m³ the flight target is 437, so at least 53 are missing. Incomplete observation, obstacles and invalid or duplicate draws can cause earlier shortfalls. Under the existing stressed-binomial model, p is the estimated valid fraction of the sampling box and 0.8p is the planning rate. The largest target at T=384 with a modeled shortfall probability ≤5% is:

| Estimated p | Modeled target ceiling | Equivalent valid ground area | Equivalent valid air volume |
|---:|---:|---:|---:|
| 0.50 | 138 | 16.91 m² | 37.90 m³ |
| 0.75 | 215 | 26.34 m² | 59.04 m³ |
| 1.00 | 294 | 36.01 m² | 80.74 m³ |

These are analytical examples from scipy.stats.binom.cdf. Draws in a scrambled Halton stream are correlated. Radius resolution uses target N before acceptance is complete. A shortfall can therefore reduce realized degree and reachability, and a capped radius cannot create a missing physical connection. The approved density and budget policies remain in force.

## Topology and identity outside the changed region

Dirty-region checks limit **safety revalidation** to affected motion dependencies. Topology can change globally. As the observed mask changes, global N, the boundary-corrected CDF and R can all move. R shrinking can remove a long arc between two previously observed poses, regardless of the distance to the dirty cells. A newly accepted earlier sample in a deterministic prefix can displace an old sample from its target-limited accepted set. A Backfill source can also get different successors when a nearer eligible candidate enters the list. Tile representatives or staging attachments can change and alter directed transitions. The replay records changing radii and entity counts and verifies fresh-build equivalence. It lacks geometric lists of edges that disappeared outside the dirty region.

The publisher preserves IDs for identical full poses and directed arcs that survive. Dropped nodes and edges leave the active snapshot together. Removed IDs are never reused, including when equivalent geometry reappears. Elevation changes affect full pose identity and incident arcs. The next graph revision publishes atomically. A failed newer update leaves the latest map without a current graph publication. The earlier development preflight exercised that guard. Progressive reveal within fixed grid bounds is supported. A frame, origin or grid geometry change requires an explicit new graph instance under the existing contract.

## Work and memory bounds

Let Q be the number of calibration probes, T the number of sampling attempts, N the number of accepted native positions, P the number of pairs visited by the spatial hash, S the number of pose states, and E the number of directed edges. Calibration uses up to O(Q log Q) FFT work and O(Q) working storage in fixed dimension, in addition to footprint validity checks. Ground calibration may still scan all probe sites while reusing cached verdicts. The flight path can update a dirty mask region and reuse shape calibration when the mask is unchanged. The probe guards are 250,000 ground probes and 100,000 flight probes. They are independent of the sampling ceiling.

Sampling validation scales with T and per-state collision cost. Hash enumeration is O(N+P) before stable local sorting, with O(N²) possible P in dense neighborhoods. F ground has no per-source degree cap beyond the radius. Flight Backfill checks at most 12N directed candidates and accepts at most 6N native flight arcs. Those caps act after radius enumeration. Heading states, directed rotations, stage pads, candidate traces, graph indices and validation caches add memory and work. Stage selection bins ground positions, then scans native flight positions per valid pad before ranking candidates. Published graph state is linear in S+E, with additional map, probe and maintenance-cache storage. H4 and the air lattice enumerate grid sites independently of the PRM sampling ceiling. The route evaluator sorts arcs and uses heap-based lexicographic search, with O((S+E) log(S+E)) time as a coarse bound and O(S+E) storage.

The F replay spans one six-frame synthetic WSL sequence. Its four changed-frame updates had 202 ms median wall, 196 ms median CPU and 16.49 MiB median retained state. The same fresh references retained 9.92 MiB median. F was outside the standalone cold/peak subset, so its evidence is separated stage timings and replay retained memory. Large-map throughput, Jetson performance and robot hardware safety still require their own evidence.
