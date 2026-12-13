# Mission 2B progress

All six heading-aware ground PRMs are implemented and benchmarked: uniform random and scrambled Halton, each with radius, ordinary capped KNN, and backfilling capped KNN. Both position-only samplers use the same policies. The H4/H8 lattice and its endpoint rules are preserved.

## Implementation

- Both PRM builders use the production WALK sample stream and footprint checks. `walk_target_positions` sets the accepted-position target N and `walk_attempts` caps sampling. `walk_neighbor_radius_m` sets R, `walk_max_candidate_neighbors` sets K, and `walk_candidate_check_budget` optionally caps checks per physical source. Ordinary KNN checks the nearest K candidates within R. Backfill checks in distance order until K valid directed connections, the radius limit, or the check budget. Distance ties use physical IDs.
- Each valid directed physical connection contributes a forward edge at its geometric bearing. Identical headings at a position share a state. The builder validates in-place rotations between adjacent bearings, omitting a redundant wrap gap where the other side already gives a shortest traversal. Isolated samples retain a neutral heading. The provisional circular footprint also permits distinct bearings separated by very small turns.
- Benchmark queries reuse the Mission 2A rotate–forward–rotate attachment mechanism and the 0.8 m attachment cap. The independent audit checks state and edge records, rotational connectivity, and each motion and attachment against analytic truth and the actual observed raster. A rejected roadmap is excluded from route search.
- The benchmark records physical sample count and attempts, heading states, tested and accepted directed neighbors, forward and rotation edges, time, retained graph memory, and query outcomes including distance, rotations, total rotation, and actions. The CPython memory estimate counts graph positions, states and adjacency. It excludes candidate traces, configuration, and temporary query arcs.

## Development smoke

Seed 7, target N = 24, at most 40 sampling attempts, R = 0.8 m, K = 4 for KNN, and at most 8 candidate checks per source for backfill. All 18 trials had zero independent audit findings. Open-room and solid-wall runs each accepted 24 positions. Partial-room runs accepted 18 positions at the sampling-attempt cap.

| Sampler and policy | Open-room states | Open checks / valid | Wall checks / valid | Partial-room checks / valid | Open-room query |
|---|---:|---:|---:|---:|---|
| Uniform radius | 174 | 86 / 86 | 74 / 66 | 50 / 50 | Missed |
| Uniform KNN | 134 | 66 / 66 | 64 / 59 | 50 / 50 | Missed |
| Uniform backfill | 134 | 66 / 66 | 65 / 60 | 50 / 50 | Missed |
| Halton radius | 156 | 78 / 78 | 72 / 72 | 58 / 58 | Reached |
| Halton KNN | 148 | 74 / 74 | 66 / 66 | 52 / 52 | Reached |
| Halton backfill | 148 | 74 / 74 | 66 / 66 | 52 / 52 | Reached |

Every Halton open-room route measured **3.215 m, 6 turns, 3.444 rad of total rotation and 11 actions**. The uniform open-room runs had local links at both ends but retained five weak components at this seed and budget. Even the radius graph had no route between the attached sides. The open-room misses count as coverage misses. All wall and partial-room queries stayed unreachable despite local endpoint links. In the uniform wall run, backfill recovered one additional valid directed connection with one extra check over ordinary KNN.

Across the 18 runs there were 100–174 heading states, 198–334 rotation edges, 59.1–120.8 ms generation time, and 84,944–145,968 estimated retained graph bytes. These are single-run development measurements. [Smoke records](artifacts/mission_2b_heading_prm/smoke.txt)

**Focused regression** — 127 passed, 3 study tests deselected, 24.58 s. The suite covered all policies, sample reproducibility, directed connectivity, nearby distinct bearings, backfill caps and budgets, occupied and unknown space, malformed records, and existing position-only and H4/H8 behavior. [Test log](artifacts/mission_2b_heading_prm/pytest.txt)

## Changed files

- [prm.py](m4_planning_core/prm.py) and [prm_calibration.py](m4_planning_core/prm_calibration.py) share bounded sampling and directed physical-neighbor selection.
- [heading_prm.py](m4_planning_core/heading_prm.py), [heading_lattice.py](m4_planning_core/heading_lattice.py), and [heading_validation.py](m4_planning_core/heading_validation.py) build the heading roadmap and reuse the existing motion and attachment validators.
- [heading_reference.py](m4_planning_core/heading_reference.py) and [audit_stage5_prm.py](scripts/audit_stage5_prm.py) check the heading records and the position-only neighbor policies.
- [benchmark_mission1.py](scripts/benchmark_mission1.py), [benchmark_stage8_knn.py](scripts/benchmark_stage8_knn.py), [mission1_environments.py](m4_planning_core/mission1_environments.py), and [smoke_mission2b.py](scripts/smoke_mission2b.py) integrate variants, estimate graph memory, and run a development-only slice.
- [test_heading_prm.py](test/test_heading_prm.py) covers the new behavior.

## Remaining limits

The benchmark minimizes the count of primitive actions. Route length and turn magnitude are reported metrics. Connectivity depends on sampling coverage, the connection policy, and the observed free space. The robot's measured turn envelope, parameter optimization, and held-out validation remain future work.
