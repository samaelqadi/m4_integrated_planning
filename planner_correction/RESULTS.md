# Corrected V5 results

Select I with rotation disabled by default until independently authorized. Hybrid Weighted DFS–NN 1.0, V5 coefficients, kernel source and profile parameters are preserved. The planner selects unoccupied locations by exact XYZ and mode. Headings can carry a route to a new location. They never trigger a sweep. Component scores count distinct unoccupied places per component and refresh when shared aliases are occupied. Overlap across irreversible branches can still bias this heuristic.

Held-out eight families per row, seed 433455, k=0.5 for simulation only, 1,536 actions maximum. Coverage is mean observed free floor fraction including disconnected cells. COMPLETE requires independent evidence for ground and air. The evaluator alone sees truth.

|Profile|Turn capability|Floor %|Complete|Actions|Turns|Mean cost|Mean FIFO edge checks|
|---|---|---:|---:|---:|---:|---:|---:|
|F|on|87.21|5|2611|1788|101.11|27931|
|I|on|87.21|5|2511|1592|115.47|24829|
|A|on|87.44|6|5699|438|167.66|12506|
|F|off|43.58|0|469|0|131.08|5863|
|I|off|43.58|1|530|0|153.89|5800|
|A|off|43.58|0|803|0|121.62|14481|

I alone finished flight-assisted without turns, observing 17,040/17,040 free voxels. F missed 22 and A missed 23. A completed the enabled maze where I and F saw 98.10%. I and A each completed six of sixteen runs. I required fewer total actions. F had lower enabled cost. These costs span unequal coverage. No universal optimum is established.

The original heading-only fixture dispatched MOVE. It now returns UNRESOLVED. All 24 disabled launches formerly stopped at WAIT_GRAPH and all now moved. The new attachment validates the exact pose and each straight segment, preserving heading. The first no-turn I flight replay lost the pad after action 11. Independent staging rechecks and outbound flight validation preserved the anchor and enabled completion at action 411. A development room previously returned BUDGET on the exact final observation at 85 actions. It now returns COMPLETE with evidence. Without evidence it stopped UNRESOLVED at 315 actions.

48 paired trials yielded 17 COMPLETE, 25 NO_REACHABLE_TARGET and 6 UNRESOLVED. Six development certificate trials all completed. Across those 54 runs, 14,081 actions and 30,893 directed route references passed the simulator checks. See results for raw JSON, CSV, counter summaries and strict, ASan and UBSan logs. No time measurements. No Dafny or hardware validation.

A straight-only ground model cannot negotiate arbitrary corners. No curved steering or backward motion was added. Real sensors, mission proof, flight authorization, in-place rotation and turn pricing require external validation. No heading-specific observation evidence was available. Existing FIFO worst case remains O(VE+V), component analysis expected O(V+E). Straight launch probes at most rows + columns steps. Nearby launch choices can require sorting O(V log V) and separate collision checks. Checks count generator motion and safety checks, attachment_checks records separate probe attempts. RSS includes the evaluator. Historical comparisons used different termination rules.
