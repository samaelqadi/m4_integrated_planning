# Upstream source audit

## Selected baseline

The fresh implementation uses `M4_Pre_Local_Planner_Fresh_Start_v2.zip`, SHA-256
`62db7a2c04a52b9fd245fd0ff6f217c45dd4b001851be66d1fea8d22c1ea30a5`. Its
172-entry `BUNDLE_MANIFEST.sha256` verified with zero mismatches. The supplied
archive and the verified extraction are preserved. The archive records Stack
revision `fb016237bf16b287e1c170db4fc896a359c563d5`, but it has no Git metadata;
the recorded commit cannot be independently authenticated from the ZIP.

## v2 and v3 comparison

The fresh-start v2 archive is the isolated baseline. The separately named
`M4_Integrated_Planning_Reaudited_v3.zip` includes a full historical workspace
and a prior Local Planner package. Comparing its integrated source with the
fresh-start v2 source gives 124 shared files, two changed shared files, one
fresh-start-only file, and 758 files that exist only in the larger workspace.
The two shared-file differences are `SOURCE_REVISION.md` and
`integration/stack.py`. The v2 Stack adds the confirmed-anchor conflict repair:
it tracks an anchor conflict during observation, rejects an inconsistent
confirmed pose, and clears the stale anchor when that conflict makes an
observation update fail. The v2 source revision note identifies this as the
confirmed-anchor recovery correction. The rest of the 122 shared files match
byte for byte.

The v2 Stack also contains the `DEFERRED` Global Planner feedback state and
temporary edge exclusion used when Local Planning hands a blocked movement
back for global rerouting. The source checkout at Git commit
`1f50c05b6184541be954836ab224fd5a77d91239` lacks that interface and is not the
fresh-start baseline. Its partial integration outputs are preserved under
`results/integrated_stack_superseded_git_1f50/` and excluded from all findings.

The bundled V5 cost function (`integration/m4_costfunction.py`), integrated
Graph Generation (`m4_planning_core/generation.py`), and Stack exploration
adapter (`integration/exploration.py`) match the earlier checkout byte for
byte. Their v2 SHA-256 values are respectively `2fd6c4302b78942dd4bdf79b7e539ba71b65f2f5ecf4137aaed6ba4f98eea7fd`,
`4b56adae8c79ca22ee8bd6c44c5088c984f625b88b00e7fe925cb46e01b764aa`, and
`f08515a0b57195d24ee6e4f5a09bd2fde51ceaa78cbab0656edeaaef0715d8eb`.

The separate earlier Local Planner `Reviewed_v2` and `Reaudited_v3` archives
change only their historical audit package: v3 adds `V2_REAUDIT.md` and updates
two Local Planner regression files, `FINAL_RECHECK.md`, and SHA manifests. That
historical Local Planner code and its results are not inputs to this fresh
implementation.

The wider v3 workspace test suite has a reproducible unrelated assertion
failure in `test/test_environment_expansion.py::test_development_witnesses_and_held_out_matrix_are_separate`:
the test expects `heading_halton_backfill` to have implementation `planned`,
while the suite's own `planning_rows` returns `implemented` with status
`pending`. This test is absent from the fresh-start v2 bundle and does not
exercise the Local Planner or Stack integration. The upstream files were left
unchanged. The focused v2 Stack, V5, autonomy, observation-target and scan-ID
tests pass; the broader source suite is not reported as fully passing.

## Build and preservation

The supplied Stack source was copied to an isolated work tree and its native
bridge was rebuilt from the bundled `integration/native.cpp` and `build.sh`
with operation counters enabled. The provided ZIP, extracted baseline, and
upstream source files were not edited. Only the Local Planner adapter reports
local refusal as `DEFERRED`; actual execution feedback retains the executor's
reported status.

The first v2 integration replay exposed a second handoff gap: after a deferred
edge, `Stack.observe` can accept a new map revision while Graph Generation
keeps the graph revision unchanged. The Stack then returns before installing a
new graph, so its temporary edge exclusion remains. The reproduction observed
`has_local_exclusions()` as true both before and after that accepted map update.
The Local Planner adapter now calls the v2 Stack's
`refresh_local_exclusions()` after every accepted new observation. A regression
checks the unchanged-graph-revision case and confirms that the deferred edge
can be routed again. Matrix rows produced before this correction are preserved
under `results/integrated_stack_v2_pre_refresh_superseded/`; only the rerun
after this fix is used in the audit.

## Simulator-side corrections after the source audit

The upstream sources remain unchanged. A later simulator audit found that the
standalone mission clock was advanced before coverage observations were stamped.
The observation loop then added movement offsets to the already advanced tick,
so a sensor scan could use future moving-obstacle positions. `run_mission` now
stamps each scan from the pre-execution tick plus the cumulative executed
segment durations and advances the clock after those scans. The permanent
partial-execution regression checks every traced coverage scan stays within
the executed interval.

The actual Stack runner previously treated the Global Planner's `COMPLETE`
status as the completion result. It now independently checks hidden-truth free
cell coverage, zero oracle safety failures and the availability of confirmed
localization. A regression forces an unsupported early `COMPLETE` and requires
the runner to return `UNRESOLVED`. A separate actual-v2-Stack regression forces
one `WAIT_GRAPH`, verifies exact confirmed-pose reanchoring, and confirms the
runner continues into subsequent Stack decisions.

## Integrated provider identity recheck

A later path audit found that the first integrated matrix and qualification
artifacts loaded `/tmp/m4_integrated_exact`, whose Stack and Global Planner
header hashes were `79ea75bf...` and `661c6ded...`. Those are from the older
`1f50c05b...` checkout, while the verified v2 bundle hashes are
`567e3ff1...` and `67f579eb...`. The V5 Cost Function and Graph Generation
files matched byte for byte, but the Stack/Global Planner pair did not. The
affected 55-row partial matrix and earlier qualification are retained under
`results/superseded_integrated_stack_1f50/` and
`results/superseded/qualification_before_v2_stack_revalidation.json`; none of
their results are used as v2 integration evidence.

The v2 integration source was copied to an isolated WSL work directory and
only its native bridge was rebuilt with `M4_COUNT_OPS=1`. The rebuilt library
exposes `metrics()` and `live_sizes()`; the archived v2 binary remains
unchanged at SHA-256
`69b643c9e611cd597af35006598e45e1cbdb255ac8c22728ff3ad25b47a0d9ce`, and the
instrumented copy is `3259e04fbca2dfaa82596371e710414b07732d60270756dcb44d789b6c503660`.
The copied `stack.py`, V5 source, Global Planner header, native source, and
Graph Generation source were checked against the v2 extraction byte for byte.
The integrated runner now records the full imported provider-tree hash and
these key file hashes in every matrix shard manifest.

With the exact v2 source and counter-enabled bridge on `PYTHONPATH`, the Local
Planner regression suite passes 57 tests. The explicit v2 Integrated Planning
core suite passes 41 tests and 36 subtests. Validation used Python 3.12 and
SciPy 1.18.1, satisfying the v2 bundle's declared `scipy>=1.15,<2` dependency.
The six-case actual v2 Stack mission qualification has completed, including an
independently verified mission and actual Global Planner fallback. The 70-arm
no-timer matrix is in progress: four environment families have all 14 method
and rotation arms, while the flight-assisted family has 2 of 14 rows at the
last check. Do not treat the matrix as complete until all 70 unique arms pass
the merge check. The exact manifest and process progress are kept under
`results/integrated_stack_v2_current/`.

