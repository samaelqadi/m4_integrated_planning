# M4 pipeline optimization and laptop cycle measurements

Base integrated revision `1dac1b51abe74a4efc213dd24b11023800bf3d12`.
Graph Generation uses tuned **Profile I**, source code `2283cbe`; the
fetched `updated` tip is `db1623e`. The graph and V5 pricing equations
remain the existing component implementations.

## Mission termination

- `COMPLETE` requires a trusted, current-revision completion certificate
  with a valid confirmed pose and no pending command. The certificate must
  establish that no reachable observable unexplored space remains.
- An empty current target set or `NO_REACHABLE_TARGET` is an unresolved
  exploration condition. The caller can publish new observations or
  execution evidence and continue. The same applies to a rejected local
  trajectory after the admissible recovery options are exhausted.
- `WAIT_GRAPH` and `WAIT_EXECUTION` suspend new dispatch until the
  required graph or controller state arrives. `CANCEL` requires matching
  execution settlement. `BUDGET` is an experimental count limit.
- The current independent integration fixture is conservative. Its
  completion certificate requires all designated true-free cells to be
  observed and safe execution with confirmed localization. It has no
  general live proof of unreachable regions. A 96-decision experiment
  can end unresolved even when a different route would later discover
  more space. There is no required return or predefined destination.

## Optimizations

1. **Motion-primitive A*.** Reuse exact swept-segment results during one
   immutable search, with a maximum of 4,096 cache entries. Static checks
   use the endpoint poses as the key. Moving-track and untracked-motion
   evidence also include the exact start time and segment duration.
2. **Safety geometry.** Test expanded region faces against the swept
   bounding volume before constructing a temporary expanded box. The
   existing piece subtraction and collision checks decide the result.
3. **Map evidence.** Produce unknown and occupied runs in one pass instead
   of retaining and rescanning a complete state array. The same random
   draws and counters are preserved.
4. **Global Planner.** Fold downstream-score aggregation into the first
   Tarjan traversal. A completed downstream component already has a score,
   so the second adjacency scan is redundant. The original candidate
   counts, downstream scores, path selection and edge IDs are retained.

Worst-case primitive-search work remains O(E(C + log E)), E being the
bounded prospective edges and C the cost of a complete evidence sweep.
The cache adds bounded storage and reduces repeat work. The SCC pass
remains O(V+E) time and O(V) auxiliary memory; it now scans reachable
adjacency once instead of twice and uses one additional integer scratch
array. RLE remains O(number of cells) time, with auxiliary memory
proportional to the emitted runs rather than a separate row-sized array.
Graph Generation and the exact V5 pricing engine were measured through
their existing integration interfaces.

## Actual cycles on the laptop

Native Windows process-cycle measurements on an Intel Core i7-1255U,
x86-64. CPython 3.11.9, NumPy 2.4.6, SciPy 1.17.1; C++17 native bridge
built with MSYS2 UCRT64 GCC 16.2, O2, M4_COUNT_OPS. The API is
[QueryProcessCycleTime](https://learn.microsoft.com/en-us/windows/win32/api/realtimeapiset/nf-realtimeapiset-queryprocesscycletime).
It includes user and kernel execution of all threads of the measured
process. Its units are laptop process-reported cycles. These are no
elapsed CPU-time conversion and no target Jetson PMU measurement.
Allocation tracing is off for the measured full local-route attempts.

The local-decision experiment used eight fresh development layouts in
static/mixed crawling/flight, each with two rotation settings and two
repetitions per arm (32 decisions per method). Each measured `plan` includes
candidate generation, safety, simulated provider authorization and V5 quotes.
Before/after selected decisions, exact trajectory digests and quote values
all match. The results for the three experimental planners use the frozen
standalone comparison implementations.

| Method | Baseline median cycles per plan | Optimized median cycles per plan | Optimized p95 |
| --- | ---: | ---: | ---: |
| Motion-primitive A* | 1,402,176,068 | 970,758,049 | 4,390,577,742 |
| DWA | 8,623,872 | 8,728,182 | 15,289,873 |
| MPPI | 23,722,502 | 23,445,735 | 31,329,272 |
| Standalone timed elastic band | 1,262,097,090 | 1,229,296,397 | 2,055,975,691 |

Selected A* median plan cycles dropped **30.8%**. Its counted swept
geometry checks dropped from 48,366 to 39,998 across the 32 decisions,
with 8,368 primitive-cache hits. General DWA and MPPI planning cycles are
much smaller because those methods often return short control prefixes.

### Measured complete local-ticket attempts

A separate fresh cohort used four static/mixed crawl/flight families and
both rotation settings with a common 12-decision per-ticket budget. Each
method had eight runs.

| Method | Completed | Median attempt cycles | Plan decisions across eight attempts |
| --- | ---: | ---: | ---: |
| A* | 8/8 | 3,350,090,800 | 17 |
| Timed elastic band | 6/8 | 4,562,766,749 | 31 |
| MPPI | 5/8 | 1,626,247,122 | 51 |
| DWA | 2/8 | 1,029,710,525 | 67 |

All four had zero unsafe approvals, executed collisions and unverified
executions in this small local cohort. An early terminal stop reduces the
work counted for an attempt. Joint-completion comparisons are in
`benchmark/laptop_mission_cycle_summary.json`. A* is still the selected
package because it finished all eight while meeting the safety gates.
DWA and MPPI have a cycle advantage on the cases they complete.
The timed-band implementation is the standalone pose/time optimizer from
the comparison study; the ROS 1 distribution was not run.

### Global and upstream component work

For 81 matched directed native Global Planner decisions over 300, 1,000
and 3,000 states, SCC scans fell exactly from 475,524 to 237,762. The
decisions were identical. Median cycles before/after were 185,381/242,301,
649,356/473,374, and 1,275,473/1,235,786 respectively. The cycle changes
are mixed, so the verified advantage is a halving of adjacency scans.
The per-decision summaries record further percentiles.

Six Profile I streams (18 incremental observations per version) use the
real graph and V5. The corrected `component_*.json` records isolate graph
generation and price/delta cycles and also report total observation cycles.
These did not show an overall cycle reduction. The graph generation and
pricing implementations are identical across the two versions; sequential
laptop conditions vary. An isolated interleaved row-encoding control
(12 pairs of 65,536 cells) measured 103,344,163/97,089,121 median cycles,
roughly 6.1% fewer, and verified exact runs, RNG state and counters.

## Functional verification

- 177 Local Planner tests passed.
- 52 focused Python tests passed (V5, real-scale Stack, seven optimization
  regressions). The regression tests compare geometry and map encoding
  verdicts, validate timed cache keys, and require one native SCC edge scan.
- Native strict C++17 and ASan/UBSan suites both passed, including 2,500
  randomized directed graphs and 400 randomized heading graphs per suite.
- Three fresh matched Profile I missions, with room-loop, mixed-clutter
  and obstructed flight geometry, produced identical execution dispatches,
  graph publications, coverage, outcome and V5 cost before and after.
  All six runs reported zero unsafe approvals, collisions and unverified
  executions. None earned full mission completion. The graph-side
  heading-preserving landing gap and joint Motion Control clearance work
  remain open.

The largest cycle-sensitive module observed at the boundary is Graph
Generation and graph publication. A* retains exact behaviors rather than
lowering its search cap or discarding alternatives to reduce work. Full
exploration completion, the two-case flight policy with tuned Profile I,
and target-hardware qualification remain open. Locked mission cohorts were
untouched. No Nav2 or PX4 dependency was used.

## Reproduce

Use the earlier M4 comparison directory or the extracted head-to-head
source bundle as the fixture source. Let `base` designate a clean
`1dac1b5` checkout, `opt` the optimized checkout, and `study` the original
comparison folder containing `local_planner/comparison_candidates.py`.
For the native Windows build, compile both checkouts' `integration/native.cpp`
using MSYS2 g++, pybind11 headers, the Python 3.11 include directory and
`python311.lib`, with `-std=c++17 -O2 -shared -DM4_COUNT_OPS`, producing
`integration/_native.pyd`. Install NumPy, SciPy, PyYAML and pybind11 in
the Windows Python environment.

```powershell
python "$opt/benchmark/laptop_cycles.py" --root "$base" --comparison-source "$study" --runtime baseline --output "$opt/benchmark/laptop_baseline.json"
python "$opt/benchmark/laptop_cycles.py" --root "$opt" --comparison-source "$study" --runtime optimized --output "$opt/benchmark/laptop_optimized.json"
python "$opt/benchmark/laptop_cycles.py" --root "$opt" --comparison-source "$study" --runtime optimized --selected-only --output "$opt/benchmark/laptop_optimized_final_astar.json"
python "$opt/benchmark/laptop_components.py" "$base" "$opt/benchmark/component_baseline.json" --runtime baseline
python "$opt/benchmark/laptop_components.py" "$opt" "$opt/benchmark/component_optimized.json" --runtime optimized
python "$opt/benchmark/summarize_laptop_cycles.py"
python "$opt/benchmark/laptop_mission_cycles.py" "$opt" "$study" "$opt/benchmark/laptop_mission_cycles.jsonl"
python "$opt/benchmark/summarize_laptop_missions.py"
```

Use new output names or an isolated working copy to preserve saved results.

For WSL tests, from the optimized integration root:

```bash
M4_COUNT_OPS=1 bash build.sh
export M4_PROVIDER_ROOT="$PWD"
export PYTHONPATH="$PWD/M4_Local_Planner:$PWD"
python -m pytest -q integration/test_pipeline_optimization.py integration/test_costfunction.py integration/test_real_scale_stack.py
bash integration/validation/run_tests.sh
cd M4_Local_Planner
python -m pytest -q tests
```

Raw measured laptop records and their summaries are under `benchmark/`.
The comparison source and fresh inputs are required for exact replication.
