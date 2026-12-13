# Current selection

Retain I. [Corrected results and limitations](planner_correction/RESULTS.md) supersede the historical decision below.

# Planning integration decision

Use **I** as the locked candidate. This selection is sensitive to turn price and does not establish deployment superiority. The integration branch starts at 8a6076e with Graph Generation eec55ae, Global Planner 376ca0f and Cost d9453d1 replaced by the supplied V5 candidate (samaelqadi/m4_costfunction 76d9351). The preceding release and its earlier comparison remain separate. The original Mission 7 closure reports 28/28 ground, 8/8 flight and 6/6 transition slots for each profile. Those results establish feasibility on those fixtures only. See mission7_closure_package for parameters and evidence.

F uses adaptive heading-aware Halton Radius on ground and adaptive Halton Backfill in flight. I uses adaptive Halton Backfill for both, retaining different heading, connection and safety constraints. A uses the fixed H4 ground lattice and adaptive 3D flight lattice. The Stack default selects I. Alternatives remain available for reproduction. No parameters were optimized.

## Paired observation trials

The selection rule in manifest.json first requires the simulated movement checks to pass, then prioritizes mean observed free ground fraction on the optimization subset at k=0.5, then full observation rate, robustness, cost, work, memory and simplicity. The primary k is a V5 example, with no hardware calibration. The selection and core files were hashed before held-out evaluation. No held-out retuning.

|Split and k|F mean %|I mean %|A mean %|All free observed F/I/A|WAIT_GRAPH F/I/A|
|---|---:|---:|---:|---|---|
|Development 0.5|100.00|75.00|100.00|2/1/2|0/1/0|
|Optimization 0.05|59.50|73.45|82.50|0/0/0|1/1/0|
|Optimization 0.5|68.23|88.42|83.33|0/0/2|0/0/0|
|Optimization 5|91.92|89.97|99.97|2/2/2|0/0/0|
|Held-out 0.5|59.36|63.94|74.10|0/0/4|0/0/0|

|Held-out profile|Mean % at 384|Mean total cost|Rotations|Generation checks|Pricing misses|Arcs|Path refs|Max KiB|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|F|42.82|207.07|11595|11808|20894|107073|18541|115180|
|I|47.41|266.54|11097|10463|19575|95569|20331|110500|
|A|71.74|298.83|1285|33222|52|251996|13229|124132|

At primary k, I led A on optimization by 5.09 percentage points (paired 95% interval −30.08 to 47.93). On held-out I led F by 4.58 points (0.74 to 9.58) and trailed A by 10.16 (I−A interval −23.19 to 1.58). A led at both sensitivity endpoints and observed the entire free floor in more cases. Its lattice reused many prices and executed far fewer turns. It also loaded more arcs, used more memory and had higher mean held-out cost. Movement totals compare different amounts of exploration. A cheaper run can cover less. I's many turns materially limit progress. All three are Pareto nondominated in every measured group using higher mean and full coverage and lower waits, mean cost, checks, misses, arcs, path references and peak RSS. Sharing a connection policy did not decide the result.

### Protocol and counters

- The raw development, optimization and held_out CSVs use the family subsets in manifest.json, respectively 2, 3 and 8 paired environments. Existing Mission 1 layout seeds are 1709, 2718 and 3727. Graph seed 433455 is shared across profiles. summary.csv uses unweighted family means, sums for counts and maximum memory. intervals.csv uses 10,000 paired family bootstrap resamples with seed 433455, percentile limits and first profile minus second. These small single-seed intervals are descriptive. They cannot establish statistical or physical superiority.
- Initial and post-movement scans reveal cell centers near the robot (0.43 m) or within a forward hemisphere (1.75 m), with half-cell or finer sampled occlusion rays. The fixture launch is shared across profiles. Approach to a graph pose within 0.75 m uses validated motions counted in cost, scans and actions. No teleportation. Unknown observations remain unavailable. Republish after new observations reach 1/8 of a grid or when movement stalls with unpublished data. Only the evaluator sees truth. Synthetic air permission is limited to the flight-assisted fixture. It does not validate real bypass authorization.
- initial_cells, checkpoint_seen (action 384 or earlier stop), seen_free count distinct observed free floor cells. free includes **all** truth-free floor cells, even unreachable or occluded cells. coverage = 100 × seen_free / free. observed_all indicates equality. air_seen counts observed voxels of any class. These are sensor observations, not a reachable-node metric, human inspection or completion evidence.
- moves includes approach, rotations, forward, flights and transitions. radians sums absolute turns. cost sums normalized reference weights. Acknowledgement follows checked execution. Across 57 runs, 84,686 actions included 56,225 rotations, 736 flight segments and 37 transitions. All simulated movement checks and 122,447 directed route reference checks passed. 54 runs hit the 1,536-action cap including every held-out case. Three stopped at WAIT_GRAPH (development I flight-assisted, optimization F and I clutter at 0.05). No mission was declared COMPLETE. Recovery can require a new graph and confirmed pose.
- publications counts observations submitted. checks sums generator ground_checks + new_safety at publication. priced counts published weights, hits counts V5 cache hits, misses = priced − hits. arcs sums authorized adjacency sizes at observation. path_refs includes every returned reference checked, including advisory suffixes. These are partial work counters, not instructions or cycles. peak_KiB is isolated Linux process high-water RSS including imports, fixture and verifier. Memory readings vary.

## Implementation and regression evidence

- Replaced the obsolete price_edges connection with select_graph and transactional process. Supply the initial snapshot then version-linked node and edge deltas. Reject mismatched or unpriceable results. Withdraw removed weights. Suspend dispatch after failure and resynchronize from a complete graph, including when a downstream failure follows accepted pricing. Same revisions reuse only unchanged source objects. This requires immutable inputs and stable external permissions.
- Use the generated motion's lengths and signed elevation. Only ROTATE receives total_abs_yaw_change_rad = abs(turn_rad). Its weight is k times that angle, including long directed turns. Preserve the signed motion for execution. verify_v5.py checks the archived source hashes and all nine coefficient strings. hidden.reference independently evaluates the straight-segment crawl and air equations with separate takeoff and landing terms. Checks use relative tolerance 1e-12. Full and incremental tuples including bounds matched exactly. Synthetic agreement provides no evidence of physical calibration.
- A resample in the multiroom trial dropped the confirmed heading despite other headings at the same position. Generation can now preserve it via a checked directed turn to the closest retained heading there. No reverse arc or snap is inferred. Missing positions or failed sweeps can still require new localization. The affected F trial at 0.5 progressed from 16 actions to the 1,536-action cap. Command resolution now rejects Boolean IDs, including True matching execution 1. See verify_v5.py and check_stack.py.
- Keep the existing 1.0 hybrid, directed reachability safeguards, event-based feedback and ROS-facing fields. No new messages or transport. Read regression.txt for 15 native groups in strict and ASan/UBSan builds, 2,500 randomized graphs, 500 exact checks and 18,708 decisions per build, 41 Python cost tests (200,000-edge recovery with zero incorrect weights), four generation tests and integration checks. These cover failure, cancellation, deletion, restoration, recovery, stale feedback and external completion evidence. Tests use no timing thresholds.

### Pricing work and space

delta.csv reuses the six Mission 6 replay frames for I. The supported baseline submits a fresh full V5 snapshot on every frame with a fresh cache. The old API cannot run V5. Incremental retains V5's bounded cache, active weights and edge revisions. No second feature cache or heading-free graph projection is needed. The generator and planner retain independent safety checks. V5 retains canonical bytes for replay validation.

|Four changed frames after initial load|Full|Incremental|
|---|---:|---:|
|Published weight rows|18113|461|
|Cache misses|7422|225|
|Canonical batch bytes summed|4621084|108075|
|Largest transient Python allocation peak in bytes|5784023|344755|

The first frame priced 4,454 edges both ways. The final unchanged frame priced 4,566 versus zero. All six frames together submitted 27,133 versus 4,915 rows with maximum transient allocation peaks of 6,111,228 versus 5,615,848 bytes. tracemalloc starts just before each pricing step. It excludes prior retained state, graph generation and native allocations. The changed-frame reduction does not imply the same reduction in process memory.

After generation, let V and E bound adjacent graph sizes, D changed records, C bounded cache size and B canonical batch bytes. Expected changed-publication work is O(V+E+D+C+B) for diff, bounded cache copy, fixed-precision features, replay encoding and native adjacency replacement, plus external authorization. Unchanged pricing and loading are O(1) after generator detection. Recovery uses a full batch. At a lost heading the extra ground scan is O(V) plus one sweep and immutable graph extension O(V+E). Generator work otherwise depends on sampling, map cells and collision checks. Native reachability analysis is linear in V+E when needed. FIFO search retains worst-case O(VE+V) plus O(L) for a returned route of length L. Mission work sums publication and decision costs across revisions. Space outside generation is O(V+E+C+B+H+K), including overlapping graph views, traversal history H and retained identities/failures K. A batch must fit V5's configured size limit (64 MiB by default).

Physical rotation clearance and price, real sensors, hardware, live ROS, external flight approval and mission evidence remain unvalidated. Dafny and compiled cost backend validation were deliberately skipped. No Local Planner was implemented.

## Planner correction — supersedes historical integration selection status

Preserve Hybrid Weighted DFS–NN 1.0, V5 pricing and graph generation. Prioritize unoccupied physical locations while preserving heading states, directed coverage and confirmation. Reject blanket rotation-free route priority after the development pilot increased flight detours. Correct trusted completion gate, never infer completeness from heading counts. Fresh paired results support I as a preferred candidate, but all three profiles fail the unavailable-rotation launch gate. See [correction results](planner_correction/RESULTS.md) and [upstream requirements](planner_correction/GRAPH_GENERATION_REQUEST.md).
