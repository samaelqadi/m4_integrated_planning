# Mission 2A attachment completion

The original H4 open-room and H8 maze queries now reach their goals with their recorded endpoints and settings. The H8 partial room has valid local attachments on both sides, and the unknown region still prevents a route. All three development trials returned zero independent audit findings.

## Implementation

Endpoint connections use a directed forward segment with a validated in-place turn at either end when needed. The segment uses its geometric bearing within the existing angular tolerance. Endpoint positions and yaws are preserved, and the distance cap remains 0.8 m in the Mission 1 benchmark. Exact pose aliases cost zero actions. Direct forward and rotation attachments remain available.

Rotation uses the provisional circular WALK footprint and the shortest in-place turn, up to a half-turn. The H4/H8 bin widths govern base lattice edges. Temporary links may use bearings between bins. The independent benchmark audit checks the ordering, continuity, endpoints and kinematics of each sequence and checks each constituent motion against analytic truth and the observed raster. Invalid links are recorded and excluded from the route search.

The benchmark uses directed weights equal to the number of constituent actions and reports actual translation distance, rotation count and total absolute turn. Temporary chains leave the base graph intact. Saved query waypoints, build settings, state counts and per-motion edge counts match the earlier Mission 2A records.

## Development replay

| Original query | States | Forward / rotate edges | Start / goal links | Outcome | Distance (m) | Rotations | Absolute turn (rad) | Actions |
|---|---:|---:|---:|---|---:|---:|---:|---:|
| H4 open room | 140 | 116 / 280 | 16 / 16 | Reached | 3.356 | 4 | 3.947 | 10 |
| H8 maze | 192 | 48 / 384 | 24 / 24 | Reached | 5.008 | 8 | 3.647 | 18 |
| H8 partial room | 160 | 84 / 320 | 48 / 48 | Unobserved and unreachable | — | — | — | — |

**Focused regression** — 57 passed in 7.23 s. Coverage includes incoming and outgoing off-row links, the distance cap, direct links and aliases, half-turns, occupied and unknown raster cells, contradictory physical truth, malformed and non-finite records, and benchmark action accounting. [Pytest log](artifacts/mission_2a_attachment_completion/pytest.txt) · [Smoke records](artifacts/mission_2a_attachment_completion/smoke.jsonl)

## Changed files

- [heading_lattice.py](m4_planning_core/heading_lattice.py) and [heading_validation.py](m4_planning_core/heading_validation.py) implement directed endpoint sequences and guard against non-finite poses.
- [heading_reference.py](m4_planning_core/heading_reference.py) validates compound links independently. [benchmark_mission1.py](scripts/benchmark_mission1.py) accounts for their constituent actions and metrics.
- [smoke_mission2a.py](scripts/smoke_mission2a.py) adds the original-query replay option. [smoke_stage9_2.py](scripts/smoke_stage9_2.py) and [mission1_baseline.py](scripts/mission1_baseline.py) update their flat-fixture attachment audits for the expanded link representation.
- [test_heading_lattice.py](test/test_heading_lattice.py) and [test_mission2a_heading_audit.py](test/test_mission2a_heading_audit.py) exercise the expanded attachment behavior.

## Remaining limits

Each link permits one straight forward segment within the cap. A blocked or unknown segment, unsupported endpoint, or disconnected lattice can still prevent a route. The partial-room control demonstrates that valid local links do not bridge unknown space. The benchmark minimizes action count, so equal-action routes may differ in length and total turn. The rotation model remains a simulation assumption. Validation covered the three development cases and the focused suite. Held-out validation, hardware validation and performance comparisons remain outside this checkpoint.
