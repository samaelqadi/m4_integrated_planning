# Final Graph Generation integration

The integrated Stack consumes Graph Generation from `final-graph` at
[`b3bbca0`](https://github.com/Amr-Yasser-RoboHub/M4-Graph-Generation/commit/b3bbca0a60b63ae4ad99be7549bc63ef89587c34).
The import in `e997cdc` preserves the changed graph runtime files and tuned
settings byte-for-byte. The `LANDING_SEARCH.md` document and source regression
are included. Profile **I** is the default, **A** is for validation, and **F** is
available by explicit selection. The tuned Profile I enables landing search.

## Interfaces

Graph Generation still returns heading-aware, directed revisions through
`update_heading(observed_world, map_revision=..., anchor=...)`. The Stack sends
added, changed, and withdrawn edges to Cost V5, then publishes the V5 weights
to the native Weighted Graph and Global Planner. The existing Local Planner
adapter consumes the first live directed movement ticket and returns confirmed
feedback in its existing format. No change to V5 coefficients, Global Planner
routing rules, ticket contracts, or flight policy was needed for this import.

The optional rotation capability is passed through. Walking cannot silently
change heading with rotation disabled. Generating a graph edge does not grant
flight permission. Motion Control keeps authority over physical executability.

## Profile I closed-loop evidence

The complex regression uses the same index-4 development maps, geometry, and
incremental observations. The 768-decision test limit allows progress beyond
the original 96-decision limit. The dynamic grounded fixture permits
observation viewpoints. The obstructed-gap fixture uses bounded downward
range rays and 3D occlusion to model a missing floor return without treating
unsupported floor as an opaque wall. The independent oracle sees the truth.
The controller and planners receive only the corresponding simulated inputs.

| Scenario | Rotation | Result | Moves | Observed free cells |
|---|---|---|---:|---:|
| Room loop | Enabled | Verified complete | 360 | 2,188 / 2,188 |
| Mixed clutter | Disabled | No reachable target | 18 | 595 / 2,227 |
| Mixed clutter | Enabled | Verified complete | 224 | 2,227 / 2,227 |
| Obstructed gap with overhead geometry | Enabled | No reachable target | 309 | 6,194 / 10,565 |

All four runs recorded zero unsafe approvals, collisions, unverified movement,
unauthorized dispatches and duplicate dispatches. At the rotation-disabled
clutter stop the confirmed pose had no outgoing authorized route and no local
exclusions. Rotation-enabled completion is a separate capability result.
In the obstructed gap the observed unsupported strip was detected and a final
map replay generated 379 raw candidate routes to the proposed goals. The
existing full-envelope checks rejected the 29 landing edges considered in those
routes. No crossing was authorized. The added pads alone do not establish
complete transformation clearance. Tuned I's simple rotation-disabled gap also retained the earlier
no-authorized-route outcome after four crawl moves. The straight and denied-flight
controls met their acceptance conditions. Tuned I gap-on and mixed gap-off
also retained the prior no-authorized-route outcomes. Three matched reruns
of the previous graph reproduced the same outcomes, executed poses, coverage,
V5 movement costs, and acceptance flags. The invalid-landing control refused
flight as expected, though it did not exercise a takeoff-only transition.

The cheaper-flight development fixture uses the built-in I configuration.
At map revision 5 both arms saw the same quote, 32.9401 for crawling and 22.6777
for the full air route. The authorized arm took off, landed and reached its
target. The denied arm dispatched no air movement and exhausted its budget.
Both retained full sweep checks. See `benchmark/final_graph_policy_summary.json`.

## Local Planner cycle optimization

The previous 2.471 billion-cycle maximum came from one `mixed_flight-091`
rotation-off run. Search-state expansions, checked edges, dynamic predictions,
trajectory, and V5 cost matched the other repetitions. Across four new baseline
repetitions the unchanged preceding implementation used 1.413â€“1.590 billion
cycles on that case. The previous spike did not repeat. CPU scheduling,
frequency and runtime effects were not isolated, so its physical cause is
unknown.

The new code proves clearance using a conservative axis-separation bound and
runs the exact distance calculation when separation is inconclusive. It also
reuses interpolation inputs and stops the exact minimum calculation at zero.
Worst-case Big-O is unchanged. Laptop process cycles were measured on the
same fixtures in ABBA order, with the previous and new implementations.

| Laptop cycle metric | Previous | New | Reduction |
|---|---:|---:|---:|
| Median planning decision | 305,409,060 | 262,448,188 | 14.1% |
| P95 planning decision | 1,555,792,806 | 1,062,743,317 | 31.7% |
| Highest observed planning decision | 1,589,530,835 | 1,123,827,668 | 29.3% |
| Median full local-ticket mission, completed missions | 478,255,695 | 319,536,921 | 33.2% |

The 64 paired decisions produced identical trajectories, planner search work,
dynamic prediction counts and V5 costs. Of 265,824 timed predictions, 264,104
used the separation certificate. Both versions verified completion in 32 of 48
fresh local-ticket attempts, with zero simulated collisions, unsafe approvals,
or unverified execution. The 16 observation-limited cases remained unresolved
with identical results. Completed local-ticket mission p95 was 8.2% higher in
this sample. The independent comparison matched 2,400 full sweep verdicts and
20,000 exact segment-distance values. The 13,707 randomized separation
certificates had zero false clearances. CPU cycles are Windows laptop
`QueryProcessCycleTime` readings. No conversion to wall time or Jetson claims.
The locked sets were left untouched.

## Reproduction

From the integrated root on Linux or WSL with Python 3.12 and C++17:

```sh
python -m pip install numpy scipy matplotlib PyYAML pytest pybind11==3.1.0
M4_COUNT_OPS=1 bash build.sh
export M4_PROVIDER_ROOT="$PWD"
export PYTHONPATH="$PWD/M4_Local_Planner:$PWD"
export PYTHONHASHSEED=433455 OPENBLAS_NUM_THREADS=1
python -m pytest -q -rs test integration/test_costfunction.py integration/test_real_scale_stack.py integration/test_pipeline_optimization.py
python check_stack.py
bash integration/validation/run_tests.sh
(cd M4_Local_Planner && python -m pytest -q -rs tests)
python M4_Local_Planner/scripts/qualify_autonomous_integrated.py --case gap_off --profile I --profile-file config/profiles/real_scale.yaml --output /tmp/final-graph-gap-off.json
```

`benchmark/final_graph_complex_regression.jsonl` holds the dispatch and oracle
trace. `benchmark/primitive_v3_resolve_missions.py` replays it with the matching
comparison fixture checkout. `benchmark/final_graph_flight_diagnostic.json`
holds the route and landing rejection counts. Raw CPU cycle samples and
`benchmark/primitive_v3_summary.py` enable numerical replay. The upstream-only
archive is produced by `benchmark/export_final_graph_upstream.py` from the
verified import commit. The laptop experiments and initial numerical audit
were run before the graph import and the post-import integration tests use
the final graph. All findings are software simulation results.

## Software checks

- 761 Graph Generation, V5 and Stack regression tests passed. Twelve optional
  comparisons were skipped because their external reference libraries were
  absent. The three direct Stack checks passed.
- 183 Local Planner tests passed against the updated stack.
- Native strict and sanitizer suites passed. Each covered 2,500 randomized
  directed graphs and 400 randomized heading graphs.
- Fresh extraction of the 72-file upstream archive passed checksum verification,
  a clean native build, 57 package tests and the tuned Profile I build example.
  The ZIP contains no Local Planner files. SHA-256:
  `6a82f5f64e65b8174072c44d61c76fab4c2838ddcf66cc9f4a49c4c4ed935936`.
