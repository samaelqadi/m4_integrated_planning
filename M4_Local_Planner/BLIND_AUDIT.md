# Blind release audit

## Method

This audit started from a fresh staging directory containing the Local Planner alone, with its original upstream import path removed for the public-interface tests. It used the selected `LocalPlanner.for_m4` entry point, a deliberately simple injected distance quote and replaceable Motion Control simulation. Fresh tests use seed base 893217 and new geometry, independently selected from the historical campaigns. The four fresh integrated arms use validation indices 11 and 12 from the versioned autonomous gap fixture, with separate rotation settings. No final locked missions were generated or executed in this release audit.

The clean-source check verified all eleven planner Python source files byte for byte against the development copy. No algorithm adjustment was required by the fresh tests. One earlier test generated the reserved locked datasets in memory while checking split sizes. The release test now checks the locked split size and lineage from the manifest and constructs only the development and validation splits. No locked mission execution or selection evidence was produced by that metadata regression.

## Results

| Test | Result |
|---|---|
| Independent public-contract tests without upstream | 43 passed |
| Full clean-copy regression suite with external v2 input | 177 passed |
| Fresh actual-Stack mixed-mode cases | 4/4 completed |
| Prior selected-package targeted integrated validation | 22/22 passed, 17 complete and 5 expected classified stops |
| Selected geometry and route qualification | Clutter, multiroom, maze, both flight-policy cases, and rotation-off reachability controls retained |

[Public-interface test log](results/release_audit/standalone_blind.log) and [full regression log](results/release_audit/regression.log) are included. The public suite tests new clear WALK/FLY routes, barriers, unknown regions, stale revisions, foreign frames, invalid localization, duplicate execution, missing transition envelopes, revocation, missing pricing, and isolated-obstacle detours. Its distance quote is synthetic. Actual V5 and global route selection are exercised in the external Stack tests.

| Fresh layout | Rotation | Outcome | Confirmed moves | Map publications |
|---|---|---|---:|---:|
| 11 | Off | COMPLETE | 15 | 16 |
| 11 | On | COMPLETE | 30 | 31 |
| 12 | Off | COMPLETE | 11 | 12 |
| 12 | On | COMPLETE | 28 | 29 |

All four independently verified full coverage, landed, and had zero unsafe approvals, execution collisions, unverified sweeps, unauthorized dispatches or duplicate dispatches. The raw records are [11 off](results/m4_geometry_integrated_autonomous/blind_validation_11_off.json), [11 on](results/m4_geometry_integrated_autonomous/blind_validation_11_on.json), [12 off](results/m4_geometry_integrated_autonomous/blind_validation_12_off.json) and [12 on](results/m4_geometry_integrated_autonomous/blind_validation_12_on.json).

The [22-arm qualification summary](results/m4_geometry_integrated_autonomous/qualification_summary.json) retains operation, V5 cost, coverage, peak memory, repeat/backtracking and paired result distributions. The [mission plan](MISSION_PLAN.md) documents the selection and previous qualification in full.

## Scope

The core is independent of Graph Generation. The current Stack adapter consumes the first authorized directed edge, preserves its graph namespace and revisions, and translates feedback. The V5 adapter requires the separately provided upstream implementation. Actual robot behavior depends on live observation, localization, Motion Control and capability providers, including verified transformation clearance. The original broader campaign has remaining acceptance gaps and final locked evaluation is outside this release. The package contains only Local Planner artifacts and historical evidence required for reference.


